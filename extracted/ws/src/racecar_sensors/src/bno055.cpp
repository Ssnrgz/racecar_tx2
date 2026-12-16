#include "racecar_sensors/bno055.hpp"
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <stdexcept>
#include <sys/ioctl.h>
#include <termios.h>
#include <thread>
#include <unistd.h>

namespace racecar_sensors {
namespace {
std::int16_t signed16(const std::uint8_t * bytes) {
  const std::uint16_t value = static_cast<std::uint16_t>(bytes[0]) |
    static_cast<std::uint16_t>(static_cast<std::uint16_t>(bytes[1]) << 8);
  // Avoid implementation-defined unsigned-to-signed conversion for negative samples.
  return static_cast<std::int16_t>(value < 32768 ? value : static_cast<int>(value)-65536);
}
}

bool decode_sample(const std::array<std::uint8_t, sample_size> & data, BnoSample & sample) {
  for (std::size_t axis=0; axis<3; ++axis) {
    sample.acceleration[axis] = signed16(data.data()+axis*2)/100.0;
    sample.angular_velocity[axis] = signed16(data.data()+12+axis*2)/900.0;
  }
  double norm = 0;
  for (std::size_t i=0; i<4; ++i) {
    sample.quaternion[i] = signed16(data.data()+24+i*2)/16384.0;
    norm += sample.quaternion[i]*sample.quaternion[i];
  }
  if (!std::isfinite(norm) || norm < 0.25 || norm > 2.25) return false;
  norm = std::sqrt(norm);
  for (auto & value : sample.quaternion) value /= norm;
  sample.calibration = data[45];
  return true;
}

Uart::Uart(const std::string & port, int baudrate, int timeout_ms) : timeout_ms_(timeout_ms) {
  if (baudrate != 115200 || timeout_ms <= 0 || timeout_ms > 1000) {
    throw std::invalid_argument("BNO055 UART requires 115200 baud and a bounded positive timeout");
  }
  fd_ = ::open(port.c_str(), O_RDWR|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);
  if (fd_ < 0) throw std::runtime_error("Cannot open IMU UART: " + port + ": " + std::strerror(errno));
  termios options{};
  if (::ioctl(fd_, TIOCEXCL) != 0 || ::tcgetattr(fd_, &options) != 0) {
    ::close(fd_); fd_ = -1; throw std::runtime_error("Cannot acquire exclusive IMU UART");
  }
  ::cfmakeraw(&options);
  ::cfsetispeed(&options, B115200); ::cfsetospeed(&options, B115200);
  options.c_cflag |= CLOCAL|CREAD;
  options.c_cflag &= ~(CSTOPB|CRTSCTS);
  options.c_iflag &= ~(IXON|IXOFF|IXANY);
  options.c_cc[VMIN] = 0; options.c_cc[VTIME] = 0;
  if (::tcsetattr(fd_, TCSANOW, &options) != 0) {
    ::close(fd_); fd_ = -1; throw std::runtime_error("Cannot configure IMU UART");
  }
  // Match pySerial's default DTR/RTS state without enabling flow control.
  int modem_bits = TIOCM_DTR | TIOCM_RTS;
  if (::ioctl(fd_, TIOCMBIS, &modem_bits) != 0 && errno != ENOTTY && errno != EINVAL) {
    const std::string detail = std::strerror(errno);
    ::close(fd_); fd_ = -1;
    throw std::runtime_error("Cannot configure IMU DTR/RTS: " + detail);
  }
  ::tcflush(fd_, TCIOFLUSH);
}
Uart::~Uart() { if (fd_ >= 0) ::close(fd_); }

void Uart::set_timeout_ms(int timeout_ms) {
  if (timeout_ms <= 0 || timeout_ms > 1000) {
    throw std::invalid_argument("IMU UART timeout must be between 1 and 1000 ms");
  }
  timeout_ms_ = timeout_ms;
}

bool Uart::transfer(bool writing, std::uint8_t * data, std::size_t count, Deadline end) {
  std::size_t transferred = 0;
  while (transferred < count) {
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
      end-std::chrono::steady_clock::now()).count();
    if (remaining <= 0) { last_error_ = 0xFF; return false; }
    pollfd descriptor{fd_, static_cast<short>(writing ? POLLOUT : POLLIN), 0};
    const int result = ::poll(&descriptor, 1, static_cast<int>(remaining));
    if (result < 0 && errno == EINTR) continue;
    if (result <= 0 || (descriptor.revents & (POLLERR|POLLHUP|POLLNVAL))) {
      last_error_ = 0xFF; return false;
    }
    const ssize_t n = writing ? ::write(fd_, data+transferred, count-transferred) :
                               ::read(fd_, data+transferred, count-transferred);
    if (n < 0 && (errno == EINTR || errno == EAGAIN)) continue;
    if (n <= 0) { last_error_ = 0xFF; return false; }
    if (!writing) {
      for (ssize_t i=0; i<n && rx_size_<rx_prefix_.size(); ++i) {
        rx_prefix_[rx_size_++] = data[transferred+static_cast<std::size_t>(i)];
      }
    }
    transferred += static_cast<std::size_t>(n);
  }
  return true;
}
void Uart::begin_exchange() {
  last_error_ = 0;
  has_response_header_ = false;
  response_header_ = {};
  rx_prefix_ = {}; rx_size_ = 0; discarded_ = 0;
}

bool Uart::receive_header(bool writing, std::size_t count, Deadline end) {
  // A short startup prefix or echoed request is not a sensor reply. Search only
  // within the original transaction deadline and a fixed 64-byte noise budget.
  while (discarded_ < 64) {
    std::uint8_t first = 0;
    if (!transfer(false, &first, 1, end)) {
      if (discarded_) last_error_ = 0xFE;
      return false;
    }
    if (first != 0xBB && first != 0xEE) {
      ++discarded_;
      if (rx_size_ >= 2 && !has_response_header_) {
        response_header_ = {{rx_prefix_[0], rx_prefix_[1]}};
        has_response_header_ = true;
      }
      continue;
    }
    std::uint8_t second = 0;
    if (!transfer(false, &second, 1, end)) return false;
    response_header_ = {{first, second}}; has_response_header_ = true;
    if (first == 0xEE) {
      if (writing && second == 0x01) { last_error_ = 0; return true; }
      last_error_ = second;
      return false;
    }
    if (writing || second != count) { last_error_ = 0xFE; return false; }
    last_error_ = 0;
    return true;
  }
  last_error_ = 0xFE;
  return false;
}

bool Uart::request_header(std::uint8_t * frame, std::size_t size, bool writing,
                          std::size_t count, Deadline end) {
  // Bosch AN012: an explicit EE 07 rejects the request; resend the same frame.
  // Never replay a write after a missing or ambiguous acknowledgement.
  for (int attempt = 1; ; ++attempt) {
    begin_exchange();
    ::tcflush(fd_, TCIFLUSH);
    if (!transfer(true, frame, size, end)) return false;
    if (receive_header(writing, count, end)) return true;
    if (last_error_ != 0x07 || attempt >= 3) return false;
    const auto pause = std::chrono::milliseconds(5 * attempt);
    if (std::chrono::steady_clock::now() + pause >= end) return false;
    std::this_thread::sleep_for(pause);
  }
}
bool Uart::read_registers(std::uint8_t address, std::uint8_t * output, std::size_t count) {
  if (!output || count == 0 || count > 128) { begin_exchange(); return false; }
  const auto end = std::chrono::steady_clock::now()+std::chrono::milliseconds(timeout_ms_);
  std::array<std::uint8_t, 4> request{{0xAA, 0x01, address, static_cast<std::uint8_t>(count)}};
  if (!request_header(request.data(), request.size(), false, count, end)) return false;
  return transfer(false, output, count, end);
}
bool Uart::write_registers(std::uint8_t address, const std::uint8_t * data, std::size_t count) {
  if (!data || count == 0 || count > 128) { begin_exchange(); return false; }
  const auto end = std::chrono::steady_clock::now()+std::chrono::milliseconds(timeout_ms_);
  std::array<std::uint8_t, 132> request{};
  request[0] = 0xAA; request[1] = 0; request[2] = address; request[3] = static_cast<std::uint8_t>(count);
  std::copy(data, data+count, request.begin()+4);
  return request_header(request.data(), count+4, true, count, end);
}
bool configure_bno055(Uart & uart, std::uint8_t axis_map, std::uint8_t axis_sign,
                     std::string * stage) {
  if (stage) *stage = "CHIP_ID";
  std::uint8_t chip_id = 0;
  if (!uart.read_registers(0x00, &chip_id, 1) || chip_id != 0xA0) return false;
  auto write = [&uart, stage](std::uint8_t address, std::uint8_t value, const char * name) {
    if (stage) *stage = name;
    return uart.write_registers(address, &value, 1);
  };
  if (!write(0x3D, 0x00, "OPR_MODE(config)")) return false;
  std::this_thread::sleep_for(std::chrono::milliseconds(25));
  if (!write(0x07, 0x00, "PAGE_ID")) return false;
  // SI acceleration, rad/s, Android quaternion convention; existing offsets retained.
  if (!write(0x3E, 0x00, "PWR_MODE") || !write(0x3B, 0x82, "UNIT_SEL")) return false;
  const std::array<std::uint8_t, 2> axes{{axis_map, axis_sign}};
  if (stage) *stage = "AXIS_MAP";
  if (!uart.write_registers(0x41, axes.data(), axes.size())) return false;
  if (!write(0x3D, 0x0C, "OPR_MODE(NDOF)")) return false;
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  if (stage) *stage = "ready";
  return true;
}
}  // namespace racecar_sensors
