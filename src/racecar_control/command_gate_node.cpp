#include "racecar_control/control.hpp"
#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <memory>
#include <string>

namespace racecar_control {
using Clock = std::chrono::steady_clock;
double steady_seconds() {
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}

class GateNode final : public rclcpp::Node {
public:
  explicit GateNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions()) : Node("racecar_command_gate", options) {
    Limits limits;
    limits.wheelbase = declare_parameter("wheelbase", limits.wheelbase);
    limits.max_speed = declare_parameter("max_speed", limits.max_speed);
    limits.manual_speed = declare_parameter("manual_speed", limits.manual_speed);
    limits.reverse_speed = declare_parameter("reverse_speed", limits.reverse_speed);
    limits.max_steering = declare_parameter("max_steering", limits.max_steering);
    limits.acceleration = declare_parameter("acceleration", limits.acceleration);
    limits.steering_rate = declare_parameter("steering_rate", limits.steering_rate);
    limits.timeout = declare_parameter("timeout", limits.timeout);
    limits.stop_distance = declare_parameter("stop_distance", limits.stop_distance);
    limits.braking = declare_parameter("braking", limits.braking);
    gate_ = std::make_unique<CommandGate>(limits);
    enabled_ = declare_parameter("enable_motors", false);
    const bool allow_autonomous = declare_parameter("allow_autonomous", false);
    sensor_timeout_ = declare_parameter("sensor_timeout", 0.5);
    half_width_ = declare_parameter("half_width", 0.25);
    front_extent_ = declare_parameter("front_extent", 0.44);
    rear_extent_ = declare_parameter("rear_extent", 0.11);
    for (double value : {sensor_timeout_, half_width_, front_extent_, rear_extent_}) {
      if (!std::isfinite(value) || value <= 0) throw std::invalid_argument("Invalid sensor/geometry limit");
    }
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this, false);
    publisher_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("ackermann_cmd", 1);
    status_ = create_publisher<std_msgs::msg::String>("racecar/control_status",
      rclcpp::QoS(1).reliable().transient_local());
    if (allow_autonomous) {
      nav_ = create_subscription<geometry_msgs::msg::Twist>("cmd_vel", 1,
        [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
          gate_->receive(Source::Navigation, msg->linear.x, msg->angular.z, steady_seconds());
        });
    }
    manual_ = create_subscription<geometry_msgs::msg::Twist>("cmd_vel_manual", 1,
      [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        gate_->receive(Source::Manual, msg->linear.x, msg->angular.z, steady_seconds());
      });
    odometry_ = create_subscription<nav_msgs::msg::Odometry>("odometry/filtered", 1,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        if (fresh(msg->header.stamp) && std::isfinite(msg->twist.twist.linear.x) &&
            std::isfinite(msg->twist.twist.angular.z)) last_odom_ = steady_seconds();
        else last_odom_ = -infinity;
      });
    imu_ = create_subscription<sensor_msgs::msg::Imu>("imu", rclcpp::SensorDataQoS().keep_last(1),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
        last_imu_ = fresh(msg->header.stamp) && std::isfinite(msg->angular_velocity.z) ?
          steady_seconds() : -infinity;
      });
    laser_ = create_subscription<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS().keep_last(1),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) { scan(*msg); });
    stop_ = create_service<std_srvs::srv::SetBool>("racecar/stop",
      [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
             std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
        gate_->set_stop(request->data); publish({}); response->success = true;
        response->message = request->data ? "Stop latched" : "Released; new command required";
      });
    // Graph queries run at 5 Hz, not in every 50 Hz control tick.
    graph_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this]() {
      graph_ready_ = count_publishers("ackermann_cmd") == 1;
    });
    status_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() { report(); });
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() { tick(); });
    RCLCPP_INFO(get_logger(), "Native gate: 50 Hz; wheelbase %.3f m; motors %s",
      limits.wheelbase, enabled_ ? "enabled" : "disabled");
    RCLCPP_INFO(get_logger(), "Drive inputs: %s; no fresh command means zero speed",
      allow_autonomous ? "keyboard and navigation" : "keyboard only (cmd_vel_manual)");
  }
  void publish_stop() { publish({}); }
private:
  bool fresh(const builtin_interfaces::msg::Time & stamp) const {
    const double seconds = static_cast<double>(stamp.sec) + stamp.nanosec*1e-9;
    const double age = now().seconds()-seconds;
    return seconds > 0 && age >= -0.1 && age <= sensor_timeout_;
  }
  void scan(const sensor_msgs::msg::LaserScan & msg) {
    last_scan_ = -infinity;
    if (!fresh(msg.header.stamp)) return;
    geometry_msgs::msg::TransformStamped transform;
    try {
      // TF callbacks share this executor. Read the existing cache directly;
      // the ROS Buffer timeout wrapper requires a dedicated listener thread.
      const auto stamp = tf2::TimePoint(std::chrono::nanoseconds(
        rclcpp::Time(msg.header.stamp).nanoseconds()));
      const auto & cache = static_cast<const tf2::BufferCore &>(*tf_buffer_);
      transform = cache.lookupTransform("base_link", msg.header.frame_id, stamp);
    }
    catch (const tf2::TransformException &) { return; }
    const auto & q = transform.transform.rotation;
    const double norm = q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
    if (!std::isfinite(norm) || std::abs(norm-1.0) > 0.01) return;
    const double yaw = std::atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z));
    const auto & t = transform.transform.translation;
    const auto result = projector_.project(msg.ranges.data(), msg.ranges.size(),
      msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max,
      t.x, t.y, yaw, half_width_, front_extent_, rear_extent_);
    if (result.valid) { front_ = result.front; rear_ = result.rear; last_scan_ = steady_seconds(); }
  }
  bool ready(double time) const {
    return graph_ready_ && time >= last_scan_ && time-last_scan_ <= sensor_timeout_ &&
      time >= last_imu_ && time-last_imu_ <= sensor_timeout_ &&
      time >= last_odom_ && time-last_odom_ <= sensor_timeout_;
  }
  void publish(const Command & command) {
    ackermann_msgs::msg::AckermannDriveStamped msg;
    msg.header.stamp = now(); msg.header.frame_id = "base_link";
    msg.drive.speed = static_cast<float>(command.speed);
    msg.drive.steering_angle = static_cast<float>(command.steering);
    publisher_->publish(msg);
  }
  void tick() {
    const double time = steady_seconds();
    last_output_ = gate_->tick(time, enabled_, ready(time), front_, rear_);
    publish(last_output_);
  }
  void report() {
    std_msgs::msg::String msg;
    if (!enabled_) msg.data = "motors_disabled";
    else if (gate_->stopped()) msg.data = "stop_latched";
    else if (!graph_ready_) msg.data = "command_publisher_conflict_or_discovery";
    else if (!ready(steady_seconds())) msg.data = "sensor_or_tf_timeout";
    else switch (last_output_.source) {
      case Source::Manual: msg.data = "manual"; break;
      case Source::Navigation: msg.data = "navigation"; break;
      case Source::Obstacle: msg.data = "obstacle"; break;
      default: msg.data = "stopped";
    }
    status_->publish(msg);
    if (msg.data != previous_status_) RCLCPP_INFO(get_logger(), "Control: %s", msg.data.c_str());
    previous_status_ = msg.data;
  }
  std::unique_ptr<CommandGate> gate_;
  ScanProjector projector_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  bool enabled_{false}, graph_ready_{false};
  double sensor_timeout_, half_width_, front_extent_, rear_extent_;
  double last_scan_{-infinity}, last_imu_{-infinity}, last_odom_{-infinity};
  double front_{0}, rear_{0};
  Command last_output_;
  std::string previous_status_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_, manual_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr stop_;
  rclcpp::TimerBase::SharedPtr timer_, status_timer_, graph_timer_;
};
}  // namespace racecar_control

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  std::shared_ptr<racecar_control::GateNode> node;
  try {
    node = std::make_shared<racecar_control::GateNode>();
    rclcpp::spin(node);
  } catch (const std::exception & error) {
    // A critical sibling may stop launch while this node is still constructing
    // subscriptions. An invalid context after SIGINT/SIGTERM is cancellation.
    if (rclcpp::ok()) {
      RCLCPP_FATAL(rclcpp::get_logger("racecar_command_gate"), "%s", error.what());
      result = 1;
    }
  }
  if (node && rclcpp::ok()) {
    try { node->publish_stop(); }
    catch (const std::exception & error) {
      if (rclcpp::ok()) {
        RCLCPP_ERROR(rclcpp::get_logger("racecar_command_gate"),
          "Final stop publication failed: %s", error.what());
        result = 1;
      }
    }
  }
  node.reset();
  if (rclcpp::ok()) rclcpp::shutdown();
  return result;
}
