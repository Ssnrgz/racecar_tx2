#include "racecar_sensors/bno055.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <cmath>
#include <memory>
#include <sstream>
#include <iomanip>
#include <thread>

class BnoNode final : public rclcpp::Node {
public:
  BnoNode() : Node("bno055_native") {
    const auto port = declare_parameter<std::string>("port", "/dev/ttyUSB0");
    const int baud = declare_parameter("baudrate", 115200);
    const int timeout = declare_parameter("timeout_ms", 35);
    const int startup_timeout = declare_parameter("startup_timeout_ms", 100);
    const int settle_ms = declare_parameter("startup_settle_ms", 0);
    const int attempts = declare_parameter("startup_attempts", 1);
    const int retry_ms = declare_parameter("startup_retry_delay_ms", 200);
    const bool publish_raw = declare_parameter("publish_raw", false);
    const auto frequency = declare_parameter("frequency", 50.0);
    const int map = declare_parameter("axis_map", 0x24);
    const int sign = declare_parameter("axis_sign", 0x06);
    min_gyro_ = declare_parameter("min_gyro_calibration", 2);
    frame_ = declare_parameter<std::string>("frame_id", "imu_link");
    if (!std::isfinite(frequency) || frequency < 1 || frequency > 100 ||
        min_gyro_ < 0 || min_gyro_ > 3 || map < 0 || map > 63 || sign < 0 || sign > 7 ||
        timeout <= 0 || timeout > 1000 || startup_timeout <= 0 || startup_timeout > 1000 ||
        settle_ms < 0 || settle_ms > 2000 || attempts < 1 || attempts > 10 ||
        retry_ms < 0 || retry_ms > 1000) {
      throw std::invalid_argument("Invalid BNO055 parameters");
    }
    RCLCPP_INFO(get_logger(), "BNO055 build: dual-imu-uart-r3; CHIP_ID attempts=%d, settle=%d ms",
                attempts, settle_ms);
    uart_ = std::make_unique<racecar_sensors::Uart>(port, baud, startup_timeout);
    std::this_thread::sleep_for(std::chrono::milliseconds(settle_ms));
    std::string stage;
    bool configured = false;
    for (int attempt=1; attempt<=attempts && rclcpp::ok(); ++attempt) {
      configured = racecar_sensors::configure_bno055(*uart_, static_cast<std::uint8_t>(map),
                                                   static_cast<std::uint8_t>(sign), &stage);
      if (configured || stage != "CHIP_ID" || attempt == attempts) break;
      RCLCPP_WARN(get_logger(), "CHIP_ID attempt %d/%d failed; retrying after %d ms; rx_prefix=%s",
                  attempt, attempts, retry_ms, rx_prefix().c_str());
      std::this_thread::sleep_for(std::chrono::milliseconds(retry_ms));
    }
    if (!configured) {
      const auto status = uart_->last_error();
      std::ostringstream message;
      message << "BNO055 startup handshake failed on " << port << " at " << baud
              << " baud; stage=" << stage << "; startup_timeout=" << startup_timeout
              << " ms; UART exchange status 0x" << std::hex << static_cast<unsigned>(status);
      if (status == 0xFE) message << " (unexpected reply header or length)";
      else if (status == 0xFF) message << " (UART timeout or disconnected device)";
      else if (status == 0) message << " (device identity/configuration verification failed)";
      else message << " (sensor reported an error)";
      if (uart_->has_response_header()) {
        const auto & reply = uart_->last_response_header();
        message << "; received_header=" << std::setfill('0') << std::setw(2)
                << static_cast<unsigned>(reply[0]) << " " << std::setw(2)
                << static_cast<unsigned>(reply[1]);
      } else message << "; no complete reply header";
      message << "; rx_prefix=" << rx_prefix() << "; discarded_bytes=" << std::dec
              << uart_->discarded_bytes();
      throw std::runtime_error(message.str());
    }
    uart_->set_timeout_ms(timeout);
    imu_ = create_publisher<sensor_msgs::msg::Imu>("imu", rclcpp::SensorDataQoS().keep_last(1));
    if (publish_raw) raw_ = create_publisher<sensor_msgs::msg::Imu>(
        "imu/raw", rclcpp::SensorDataQoS().keep_last(1));
    status_ = create_publisher<std_msgs::msg::String>("racecar/imu_status",
      rclcpp::QoS(1).reliable().transient_local());
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0/frequency), [this]() { sample(); });
    status_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {
      std_msgs::msg::String msg;
      msg.data = "gyro_cal=" + std::to_string(gyro_cal_) + ", published=" + std::to_string(published_) +
        ", valid_samples=" + std::to_string(valid_samples_) +
        ", raw_published=" + std::to_string(raw_published_) +
        ", consecutive_errors=" + std::to_string(errors_);
      status_->publish(msg);
    });
    RCLCPP_INFO(get_logger(), "Native BNO055: %.1f Hz target, one burst/sample, gyro calibration >= %d",
                frequency, min_gyro_);
  }
private:
  std::string rx_prefix() const {
    std::ostringstream result;
    result << std::hex << std::setfill('0');
    for (std::size_t i=0; i<uart_->last_rx_size(); ++i) {
      if (i) result << ' ';
      result << std::setw(2) << static_cast<unsigned>(uart_->last_rx_prefix()[i]);
    }
    return result.str();
  }
  void sample() {
    std::array<std::uint8_t, racecar_sensors::sample_size> data{};
    racecar_sensors::BnoSample value;
    if (!uart_->read_registers(0x08, data.data(), data.size()) ||
        !racecar_sensors::decode_sample(data, value)) {
      ++errors_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "IMU sample invalid; error 0x%02x; control gate will stop on stale data", uart_->last_error());
      return;
    }
    errors_ = 0;
    gyro_cal_ = (value.calibration >> 4) & 3;
    ++valid_samples_;
    sensor_msgs::msg::Imu msg;
    msg.header.stamp = now(); msg.header.frame_id = frame_;
    msg.orientation.w = value.quaternion[0]; msg.orientation.x = value.quaternion[1];
    msg.orientation.y = value.quaternion[2]; msg.orientation.z = value.quaternion[3];
    msg.angular_velocity.x = value.angular_velocity[0];
    msg.angular_velocity.y = value.angular_velocity[1];
    msg.angular_velocity.z = value.angular_velocity[2];
    // ROS accelerometer convention: acceleration includes gravity. EKF uses gyro only.
    msg.linear_acceleration.x = value.acceleration[0];
    msg.linear_acceleration.y = value.acceleration[1];
    msg.linear_acceleration.z = value.acceleration[2];
    for (int i : {0, 4, 8}) {
      msg.orientation_covariance[i] = 0.03;
      msg.angular_velocity_covariance[i] = 0.0025;
      msg.linear_acceleration_covariance[i] = 0.04;
    }
    if (raw_) {
      auto raw_msg = msg;
      // Raw IMU is diagnostic only; do not advertise fused orientation quality.
      raw_msg.orientation_covariance[0] = -1.0;
      raw_->publish(raw_msg); ++raw_published_;
    }
    if (gyro_cal_ < min_gyro_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Valid sensor samples received; gyro calibration %d/%d, /imu waits for calibration",
        gyro_cal_, min_gyro_);
      return;
    }
    imu_->publish(msg); ++published_;
  }
  std::string frame_;
  int min_gyro_{2}, gyro_cal_{0}, errors_{0};
  std::uint64_t published_{0}, valid_samples_{0}, raw_published_{0};
  std::unique_ptr<racecar_sensors::Uart> uart_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr raw_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr timer_, status_timer_;
};
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try { rclcpp::spin(std::make_shared<BnoNode>()); }
  catch (const std::exception & error) {
    // Do not report a sensor failure when launch canceled an in-flight startup.
    if (rclcpp::ok()) {
      RCLCPP_FATAL(rclcpp::get_logger("bno055_native"), "%s", error.what());
      result = 1;
    }
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return result;
}
