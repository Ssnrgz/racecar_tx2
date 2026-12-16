#pragma once
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>

namespace racecar_sensors {
constexpr std::size_t sample_size = 46;
struct BnoSample {
  std::array<double, 3> acceleration{}, angular_velocity{};
  // Quaternion order is w,x,y,z as defined by the BNO055 register map.
  std::array<double, 4> quaternion{};
  std::uint8_t calibration{0};
};
bool decode_sample(const std::array<std::uint8_t, sample_size> &, BnoSample &);

class Uart final {
public:
  explicit Uart(const std::string & port, int baudrate = 115200, int timeout_ms = 35);
  ~Uart();
  Uart(const Uart &) = delete;
  Uart & operator=(const Uart &) = delete;
  bool read_registers(std::uint8_t address, std::uint8_t * output, std::size_t count);
  bool write_registers(std::uint8_t address, const std::uint8_t * data, std::size_t count);
  void set_timeout_ms(int timeout_ms);
  std::uint8_t last_error() const { return last_error_; }
  bool has_response_header() const { return has_response_header_; }
  const std::array<std::uint8_t, 2> & last_response_header() const { return response_header_; }
  const std::array<std::uint8_t, 16> & last_rx_prefix() const { return rx_prefix_; }
  std::size_t last_rx_size() const { return rx_size_; }
  std::size_t discarded_bytes() const { return discarded_; }
private:
  using Deadline = std::chrono::steady_clock::time_point;
  bool transfer(bool writing, std::uint8_t * data, std::size_t count, Deadline deadline);
  bool request_header(std::uint8_t * frame, std::size_t size, bool writing,
                      std::size_t count, Deadline deadline);
  void begin_exchange();
  bool receive_header(bool writing, std::size_t count, Deadline deadline);
  int fd_{-1}, timeout_ms_;
  std::uint8_t last_error_{0};
  std::array<std::uint8_t, 2> response_header_{};
  bool has_response_header_{false};
  std::array<std::uint8_t, 16> rx_prefix_{};
  std::size_t rx_size_{0}, discarded_{0};
};
bool configure_bno055(Uart &, std::uint8_t axis_map = 0x24, std::uint8_t axis_sign = 0x06,
                     std::string * stage = nullptr);
}  // namespace racecar_sensors
