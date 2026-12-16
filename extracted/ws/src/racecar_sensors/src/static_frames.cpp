#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <cmath>
#include <memory>
#include <vector>

class Frames final : public rclcpp::Node {
public:
  Frames() : Node("racecar_static_frames") {
    broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    std::vector<geometry_msgs::msg::TransformStamped> frames;
    frames.push_back(transform("laser", "laser_pose", {0.15, 0, 0.10, 0, 0, 3.141592653589793}));
    frames.push_back(transform("imu_link", "imu_pose", {-0.10, 0.04, 0.10, 0, 0, 0}));
    const bool camera = declare_parameter("enable_zed_frame", false);
    if (camera) frames.push_back(transform("zed_camera_link", "zed_pose", {0.10, 0, 0.19, 0, 0, 0}));
    broadcaster_->sendTransform(frames);
  }
private:
  geometry_msgs::msg::TransformStamped transform(const std::string & child,
      const std::string & parameter, const std::vector<double> & initial) {
    const auto pose = declare_parameter(parameter, initial);
    if (pose.size() != 6) throw std::invalid_argument("Mount pose must contain six values");
    for (double value : pose) if (!std::isfinite(value)) throw std::invalid_argument("Non-finite mount pose");
    geometry_msgs::msg::TransformStamped result;
    result.header.stamp = now(); result.header.frame_id = "base_link"; result.child_frame_id = child;
    result.transform.translation.x = pose[0]; result.transform.translation.y = pose[1];
    result.transform.translation.z = pose[2];
    tf2::Quaternion q; q.setRPY(pose[3], pose[4], pose[5]);
    result.transform.rotation.x = q.x(); result.transform.rotation.y = q.y();
    result.transform.rotation.z = q.z(); result.transform.rotation.w = q.w();
    return result;
  }
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
};
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try { rclcpp::spin(std::make_shared<Frames>()); }
  catch (const std::exception & error) {
    if (rclcpp::ok()) {
      RCLCPP_FATAL(rclcpp::get_logger("racecar_static_frames"), "%s", error.what());
      result = 1;
    }
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return result;
}
