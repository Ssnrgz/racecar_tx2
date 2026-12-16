#include "vesc_ackermann/ackermann_to_vesc.hpp"

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <std_msgs/msg/float64.hpp>

#include <cmath>
#include <sstream>
#include <string>

namespace vesc_ackermann
{

using ackermann_msgs::msg::AckermannDriveStamped;
using std::placeholders::_1;
using std_msgs::msg::Float64;

AckermannToVesc::AckermannToVesc(const rclcpp::NodeOptions & options)
: Node("ackermann_to_vesc_node", options)
{
  // Parametreleri tanımla
  declare_parameter<double>("speed_to_erpm_gain", 0.0);
  declare_parameter<double>("speed_to_erpm_offset", 0.0);
  declare_parameter<double>("steering_angle_to_servo_gain", 0.0);
  declare_parameter<double>("steering_angle_to_servo_offset", 0.0);

  // Parametreleri al
  get_parameter("speed_to_erpm_gain", speed_to_erpm_gain_);
  get_parameter("speed_to_erpm_offset", speed_to_erpm_offset_);
  get_parameter("steering_angle_to_servo_gain", steering_to_servo_gain_);
  get_parameter("steering_angle_to_servo_offset", steering_to_servo_offset_);

  // create publishers to vesc electric-RPM (speed) and servo commands
  erpm_pub_ = create_publisher<Float64>("commands/motor/speed", 10);
  servo_pub_ = create_publisher<Float64>("commands/servo/position", 10);

  // subscribe to ackermann topic
  ackermann_sub_ = create_subscription<AckermannDriveStamped>(
    "ackermann_cmd", 1, std::bind(&AckermannToVesc::ackermannCmdCallback, this, _1));
}

void AckermannToVesc::ackermannCmdCallback(const AckermannDriveStamped::SharedPtr cmd)
{
  const double age = (now() - rclcpp::Time(cmd->header.stamp)).seconds();
  if ((cmd->header.stamp.sec == 0 && cmd->header.stamp.nanosec == 0) ||
      age < -0.1 || age > 0.3) {
    Float64 stop; stop.data = 0.0; erpm_pub_->publish(stop); return;
  }
  if (!std::isfinite(cmd->drive.speed) || !std::isfinite(cmd->drive.steering_angle)) {
    Float64 stop;
    stop.data = 0.0;
    erpm_pub_->publish(stop);
    return;
  }
  // Preserve an exact stop even when a nonzero calibration offset is configured.
  // calc vesc electric RPM (speed)
  Float64 erpm_msg;
  erpm_msg.data = std::fabs(cmd->drive.speed) < 1e-6 ? 0.0 :
    speed_to_erpm_gain_ * cmd->drive.speed + speed_to_erpm_offset_;

  // calc steering angle (servo)
  Float64 servo_msg;
  servo_msg.data = steering_to_servo_gain_ * cmd->drive.steering_angle + steering_to_servo_offset_;

  // publish
  if (rclcpp::ok()) {
    erpm_pub_->publish(erpm_msg);
    servo_pub_->publish(servo_msg);
  }
}

}  // namespace vesc_ackermann

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(vesc_ackermann::AckermannToVesc)

