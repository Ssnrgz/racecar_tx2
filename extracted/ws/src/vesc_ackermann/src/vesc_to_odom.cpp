#include "vesc_ackermann/vesc_to_odom.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <vesc_msgs/msg/vesc_state_stamped.hpp>
#include <std_msgs/msg/float64.hpp>

#include <cmath>
#include <string>
#include <stdexcept>

namespace vesc_ackermann
{

using geometry_msgs::msg::TransformStamped;
using nav_msgs::msg::Odometry;
using std::placeholders::_1;
using vesc_msgs::msg::VescStateStamped;
using std_msgs::msg::Float64;

VescToOdom::VescToOdom(const rclcpp::NodeOptions & options)
: rclcpp::Node("vesc_to_odom_node", options),
  odom_frame_("odom"),
  base_frame_("base_link"),
  use_servo_cmd_(true),
  publish_tf_(false),
  x_(0.0),
  y_(0.0),
  yaw_(0.0)
{
  // get ROS parameters
  odom_frame_ = this->declare_parameter("odom_frame", odom_frame_);
  base_frame_ = this->declare_parameter("base_frame", base_frame_);
  use_servo_cmd_ = this->declare_parameter("use_servo_cmd_to_calc_angular_velocity", use_servo_cmd_);

  speed_to_erpm_gain_ = this->declare_parameter("speed_to_erpm_gain", 0.0);
  speed_to_erpm_offset_ = this->declare_parameter("speed_to_erpm_offset", 0.0);

  if (use_servo_cmd_) {
    steering_to_servo_gain_ = this->declare_parameter("steering_angle_to_servo_gain", 0.0);
    steering_to_servo_offset_ = this->declare_parameter("steering_angle_to_servo_offset", 0.0);
    wheelbase_ = this->declare_parameter("wheelbase", 0.33);
  }

  publish_tf_ = this->declare_parameter("publish_tf", false);

  // odom publisher
  odom_pub_ = this->create_publisher<Odometry>("odom", 10);

  // tf broadcaster
  if (publish_tf_) {
    tf_pub_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
  }

  // subscriptions
  vesc_state_sub_ = this->create_subscription<VescStateStamped>(
    "sensors/core", 10, std::bind(&VescToOdom::vescStateCallback, this, _1));

  if (use_servo_cmd_) {
    servo_sub_ = this->create_subscription<Float64>(
      "sensors/servo_position_command", 10, std::bind(&VescToOdom::servoCmdCallback, this, _1));
  }
}

void VescToOdom::vescStateCallback(const VescStateStamped::SharedPtr state)
{
  if (use_servo_cmd_ && !last_servo_cmd_) {
    return;
  }

  if (!std::isfinite(state->state.speed) || !std::isfinite(speed_to_erpm_gain_) ||
      std::fabs(speed_to_erpm_gain_) < 1e-9) {
    return;
  }
  double current_speed = (state->state.speed - speed_to_erpm_offset_) / speed_to_erpm_gain_;
  const bool idle_foc_noise =
    std::fabs(state->state.duty_cycle) < 0.005 && std::fabs(state->state.speed) < 450.0;
  if (idle_foc_noise || std::fabs(state->state.speed) < 1e-6 || std::fabs(current_speed) < 0.01) {
    current_speed = 0.0;
  }
  double current_angular_velocity = 0.0;
  if (use_servo_cmd_) {
    if (!std::isfinite(last_servo_cmd_->data) || !std::isfinite(steering_to_servo_gain_) ||
        std::fabs(steering_to_servo_gain_) < 1e-9 ||
        !std::isfinite(wheelbase_) || wheelbase_ <= 0.0) {
      return;
    }
    const double angle = (last_servo_cmd_->data - steering_to_servo_offset_) /
      steering_to_servo_gain_;
    current_angular_velocity = current_speed * std::tan(angle) / wheelbase_;
  }

  if (!last_state_) {
    last_state_ = state;
    return;
  }

  rclcpp::Time current_time = state->header.stamp;
  rclcpp::Time last_time = last_state_->header.stamp;
  double dt = (current_time - last_time).seconds();

  if (!std::isfinite(dt) || dt <= 0.0 || dt > 0.5) {
    last_state_ = state;
    return;
  }

  double x_dot = current_speed * cos(yaw_);
  double y_dot = current_speed * sin(yaw_);
  x_ += x_dot * dt;
  y_ += y_dot * dt;
  if (use_servo_cmd_) {
    yaw_ += current_angular_velocity * dt;
  }

  last_state_ = state;

  Odometry odom;
  odom.header.stamp = state->header.stamp;
  odom.header.frame_id = odom_frame_;
  odom.child_frame_id = base_frame_;
  odom.pose.pose.position.x = x_;
  odom.pose.pose.position.y = y_;
  odom.pose.pose.position.z = 0.0;
  odom.pose.pose.orientation.x = 0.0;
  odom.pose.pose.orientation.y = 0.0;
  odom.pose.pose.orientation.z = sin(yaw_ / 2.0);
  odom.pose.pose.orientation.w = cos(yaw_ / 2.0);

  odom.pose.covariance[0] = 0.2;
  odom.pose.covariance[7] = 0.2;
  odom.pose.covariance[35] = 0.4;

  odom.twist.twist.linear.x = current_speed;
  odom.twist.twist.linear.y = 0.0;
  odom.twist.twist.angular.z = current_angular_velocity;
  // Lowest EKF trust priority: IMUs (0.0025) > LiDAR rf2o (0.05) > Wheel (0.25/0.50)
  odom.twist.covariance[0] = 0.25;
  odom.twist.covariance[7] = 0.50;
  odom.twist.covariance[35] = 1.00;

  odom_pub_->publish(odom);

  if (publish_tf_) {
    TransformStamped tf;
    tf.header.stamp = state->header.stamp;
    tf.header.frame_id = odom_frame_;
    tf.child_frame_id = base_frame_;
    tf.transform.translation.x = x_;
    tf.transform.translation.y = y_;
    tf.transform.translation.z = 0.0;
    tf.transform.rotation = odom.pose.pose.orientation;

    tf_pub_->sendTransform(tf);
  }
}

void VescToOdom::servoCmdCallback(const Float64::SharedPtr servo)
{
  last_servo_cmd_ = servo;
}

}  // namespace vesc_ackermann

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(vesc_ackermann::VescToOdom)

