#include <cmath>
#include <limits>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace racecar_autonomy
{

/// Fast C++17 LaserScan rear-body filter (/scan -> /scan_filtered).
/// With LiDAR mounted straight (yaw=0), 0 rad is straight ahead; keeping
/// [keep_min_rad, keep_max_rad] (default [-120 deg, +120 deg]) preserves the
/// full 240-deg front/side field of view while masking rear chassis/cable hits.
class ScanFilterNode final : public rclcpp::Node
{
public:
  ScanFilterNode()
  : Node("scan_back_filter")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/scan");
    output_topic_ = declare_parameter<std::string>("output_topic", "/scan_filtered");
    mask_min_rad_ = declare_parameter<double>("mask_min_rad", -M_PI / 3.0);
    mask_max_rad_ = declare_parameter<double>("mask_max_rad", M_PI / 3.0);
    min_valid_range_ = declare_parameter<double>("min_valid_range", 0.15);

    auto qos = rclcpp::SensorDataQoS();
    sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      input_topic_, qos,
      std::bind(&ScanFilterNode::onScan, this, std::placeholders::_1));
    pub_ = create_publisher<sensor_msgs::msg::LaserScan>(output_topic_, 10);

    RCLCPP_INFO(
      get_logger(),
      "scan_back_filter active: %s -> %s (masking [%.1f, %.1f] deg, min_range=%.2f m)",
      input_topic_.c_str(), output_topic_.c_str(),
      mask_min_rad_ * 180.0 / M_PI, mask_max_rad_ * 180.0 / M_PI, min_valid_range_);
  }

private:
  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    if (msg->angle_increment <= 0.0f || msg->ranges.empty()) {
      return;
    }

    auto out = std::make_unique<sensor_msgs::msg::LaserScan>(*msg);
    const std::size_t n = out->ranges.size();
    const double inc = static_cast<double>(out->angle_increment);
    const double a0 = static_cast<double>(out->angle_min);
    const float inf = std::numeric_limits<float>::infinity();

    for (std::size_t i = 0U; i < n; ++i) {
      // Normalize angle into [-pi, pi] so both [-pi, pi] and [0, 2pi] scans work
      double angle = std::atan2(std::sin(a0 + static_cast<double>(i) * inc),
                                std::cos(a0 + static_cast<double>(i) * inc));
      const float r = out->ranges[i];
      if ((angle >= mask_min_rad_ && angle <= mask_max_rad_) ||
          (std::isfinite(r) && r < static_cast<float>(min_valid_range_)))
      {
        out->ranges[i] = inf;
      }
    }

    pub_->publish(std::move(out));
  }

  std::string input_topic_;
  std::string output_topic_;
  double mask_min_rad_{-M_PI / 3.0};
  double mask_max_rad_{M_PI / 3.0};
  double min_valid_range_{0.15};

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
};

}  // namespace racecar_autonomy

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<racecar_autonomy::ScanFilterNode>());
  rclcpp::shutdown();
  return 0;
}
