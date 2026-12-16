#pragma once
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstddef>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <mutex>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace vesc_driver {
// Full synchronous writes keep temporary VESC packet buffers alive until sent.
// The RX worker polls with a 5 ms bound, so disconnect never needs a fake FW request.
class SerialPort final {
public:
  explicit SerialPort(const std::string & path) {
    fd_ = ::open(path.c_str(), O_RDWR|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);
    if (fd_ < 0) throw std::runtime_error("Open VESC UART: " + std::string(std::strerror(errno)));
    termios config{};
    if (::ioctl(fd_, TIOCEXCL) != 0 || ::tcgetattr(fd_, &config) != 0) {
      ::close(fd_); fd_ = -1; throw std::runtime_error("Cannot exclusively configure VESC UART");
    }
    ::cfmakeraw(&config); ::cfsetispeed(&config, B115200); ::cfsetospeed(&config, B115200);
    config.c_cflag |= CLOCAL|CREAD; config.c_cflag &= ~(CSTOPB|CRTSCTS);
    config.c_cc[VMIN] = 0; config.c_cc[VTIME] = 0;
    if (::tcsetattr(fd_, TCSANOW, &config) != 0) {
      ::close(fd_); fd_ = -1; throw std::runtime_error("Cannot set VESC UART options");
    }
    ::tcflush(fd_, TCIOFLUSH); connected_ = true;
  }
  ~SerialPort() { if (fd_ >= 0) ::close(fd_); }
  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;
  bool connected() const { return connected_.load(); }
  void send(const std::uint8_t * bytes, std::size_t size) {
    std::lock_guard<std::mutex> lock(writer_);
    const auto deadline = std::chrono::steady_clock::now()+std::chrono::milliseconds(20);
    std::size_t sent = 0;
    while (sent < size) {
      const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline-std::chrono::steady_clock::now()).count();
      if (remaining <= 0) throw std::runtime_error("VESC UART write timeout");
      pollfd p{fd_, POLLOUT, 0}; const int ready = ::poll(&p, 1, static_cast<int>(remaining));
      if (ready < 0 && errno == EINTR) continue;
      if (ready <= 0 || (p.revents & (POLLHUP|POLLERR|POLLNVAL))) {
        connected_ = false; throw std::runtime_error("VESC UART unavailable during write");
      }
      const ssize_t count = ::write(fd_, bytes+sent, size-sent);
      if (count < 0 && (errno == EINTR || errno == EAGAIN)) continue;
      if (count <= 0) { connected_ = false; throw std::runtime_error("VESC UART write failed"); }
      sent += static_cast<std::size_t>(count);
    }
  }
  std::size_t receive(std::uint8_t * bytes, std::size_t capacity) {
    pollfd p{fd_, POLLIN, 0}; const int ready = ::poll(&p, 1, 5);
    if (ready < 0 && errno == EINTR) return 0;
    if (ready == 0) return 0;
    if (ready < 0 || (p.revents & (POLLHUP|POLLERR|POLLNVAL))) {
      connected_ = false; throw std::runtime_error("VESC UART disconnected");
    }
    const ssize_t count = ::read(fd_, bytes, capacity);
    if (count < 0 && (errno == EAGAIN || errno == EINTR)) return 0;
    if (count <= 0) { connected_ = false; throw std::runtime_error("VESC UART read failed"); }
    return static_cast<std::size_t>(count);
  }
private:
  int fd_{-1};
  std::atomic<bool> connected_{false};
  std::mutex writer_;
};
}  // namespace vesc_driver
