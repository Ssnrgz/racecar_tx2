#include <cmath>
#include <fstream>
#include <functional>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace racecar_control
{

struct Waypoint2D
{
  double x;
  double y;
};

class WaypointNavigator final : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  WaypointNavigator()
  : Node("waypoint_navigator")
  {
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    loop_ = declare_parameter<bool>("loop", false);
    waypoints_file_ = declare_parameter<std::string>("waypoints_file", "/home/jetson/waypoints.txt");
    const bool auto_load = declare_parameter<bool>("auto_load", false);
    const bool auto_start = declare_parameter<bool>("auto_start", false);

    nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

    clicked_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      "/clicked_point", 10,
      std::bind(&WaypointNavigator::onClickedPoint, this, std::placeholders::_1));

    rclcpp::QoS marker_qos(1);
    marker_qos.transient_local().reliable();
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/waypoint_markers", marker_qos);

    start_srv_ = create_service<std_srvs::srv::Trigger>(
      "/waypoints/start",
      std::bind(&WaypointNavigator::onStart, this, std::placeholders::_1, std::placeholders::_2));
    stop_srv_ = create_service<std_srvs::srv::Trigger>(
      "/waypoints/stop",
      std::bind(&WaypointNavigator::onStop, this, std::placeholders::_1, std::placeholders::_2));
    clear_srv_ = create_service<std_srvs::srv::Trigger>(
      "/waypoints/clear",
      std::bind(&WaypointNavigator::onClear, this, std::placeholders::_1, std::placeholders::_2));
    save_srv_ = create_service<std_srvs::srv::Trigger>(
      "/waypoints/save",
      std::bind(&WaypointNavigator::onSave, this, std::placeholders::_1, std::placeholders::_2));
    load_srv_ = create_service<std_srvs::srv::Trigger>(
      "/waypoints/load",
      std::bind(&WaypointNavigator::onLoad, this, std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(
      get_logger(),
      "waypoint_navigator ready. Click points in RViz with 'Publish Point' (/clicked_point), "
      "then call /waypoints/start (loop=%s, file=%s).",
      loop_ ? "true" : "false", waypoints_file_.c_str());

    if (auto_load) {
      std::string msg;
      if (loadFromFile(msg)) {
        RCLCPP_INFO(get_logger(), "%s", msg.c_str());
        if (auto_start && !waypoints_.empty()) {
          start_timer_ = create_wall_timer(
            std::chrono::seconds(2),
            [this]() {
              start_timer_->cancel();
              if (!active_ && !waypoints_.empty()) {
                active_ = true;
                current_index_ = 0;
                sendCurrentWaypoint();
              }
            });
        }
      } else {
        RCLCPP_WARN(get_logger(), "%s", msg.c_str());
      }
    }
  }

private:
  void onClickedPoint(const geometry_msgs::msg::PointStamped::SharedPtr msg)
  {
    if (!std::isfinite(msg->point.x) || !std::isfinite(msg->point.y)) {
      RCLCPP_WARN(get_logger(), "Ignoring non-finite clicked point.");
      return;
    }
    waypoints_.push_back({msg->point.x, msg->point.y});
    RCLCPP_INFO(
      get_logger(), "[#%zu] Added waypoint: x=%.3f, y=%.3f (frame=%s)",
      waypoints_.size(), msg->point.x, msg->point.y, msg->header.frame_id.c_str());
    publishMarkers();
  }

  double computeYaw(std::size_t index) const
  {
    if (waypoints_.size() < 2) {
      return 0.0;
    }
    if (index + 1 < waypoints_.size()) {
      const auto & cur = waypoints_[index];
      const auto & nxt = waypoints_[index + 1];
      return std::atan2(nxt.y - cur.y, nxt.x - cur.x);
    }
    if (loop_) {
      const auto & cur = waypoints_[index];
      const auto & nxt = waypoints_[0];
      return std::atan2(nxt.y - cur.y, nxt.x - cur.x);
    }
    const auto & prev = waypoints_[index - 1];
    const auto & cur = waypoints_[index];
    return std::atan2(cur.y - prev.y, cur.x - prev.x);
  }

  void sendCurrentWaypoint()
  {
    if (!active_ || current_index_ >= waypoints_.size()) {
      active_ = false;
      return;
    }

    if (!nav_client_->wait_for_action_server(std::chrono::seconds(3))) {
      RCLCPP_ERROR(get_logger(), "Nav2 action server 'navigate_to_pose' not available!");
      active_ = false;
      return;
    }

    const auto & wp = waypoints_[current_index_];
    const double yaw = computeYaw(current_index_);

    NavigateToPose::Goal goal_msg;
    goal_msg.pose.header.frame_id = frame_id_;
    goal_msg.pose.header.stamp = now();
    goal_msg.pose.pose.position.x = wp.x;
    goal_msg.pose.pose.position.y = wp.y;
    goal_msg.pose.pose.position.z = 0.0;
    goal_msg.pose.pose.orientation.x = 0.0;
    goal_msg.pose.pose.orientation.y = 0.0;
    goal_msg.pose.pose.orientation.z = std::sin(yaw * 0.5);
    goal_msg.pose.pose.orientation.w = std::cos(yaw * 0.5);

    RCLCPP_INFO(
      get_logger(), "Navigating to waypoint %zu/%zu: x=%.3f, y=%.3f, yaw=%.1f deg",
      current_index_ + 1, waypoints_.size(), wp.x, wp.y, yaw * 180.0 / M_PI);

    auto options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    options.goal_response_callback =
      [this](const GoalHandleNav::SharedPtr & handle) {
        if (!handle) {
          RCLCPP_ERROR(get_logger(), "Waypoint %zu rejected by Nav2.", current_index_ + 1);
          active_ = false;
          return;
        }
        active_goal_ = handle;
      };

    options.result_callback =
      [this](const GoalHandleNav::WrappedResult & result) {
        active_goal_.reset();
        if (!active_) {
          return;
        }
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          RCLCPP_INFO(
            get_logger(), "Reached waypoint %zu/%zu.",
            current_index_ + 1, waypoints_.size());
          ++current_index_;
          if (current_index_ >= waypoints_.size()) {
            if (loop_) {
              RCLCPP_INFO(get_logger(), "Loop enabled: restarting from waypoint 1.");
              current_index_ = 0;
              sendCurrentWaypoint();
            } else {
              RCLCPP_INFO(get_logger(), "All %zu waypoints completed!", waypoints_.size());
              active_ = false;
            }
          } else {
            sendCurrentWaypoint();
          }
        } else if (result.code == rclcpp_action::ResultCode::CANCELED) {
          RCLCPP_WARN(get_logger(), "Navigation canceled at waypoint %zu.", current_index_ + 1);
          active_ = false;
        } else {
          RCLCPP_ERROR(
            get_logger(), "Navigation failed at waypoint %zu (code=%d). Stopping tour.",
            current_index_ + 1, static_cast<int>(result.code));
          active_ = false;
        }
      };

    nav_client_->async_send_goal(goal_msg, options);
  }

  void cancelActiveGoal()
  {
    active_ = false;
    if (active_goal_) {
      nav_client_->async_cancel_goal(active_goal_);
      active_goal_.reset();
    }
  }

  void onStart(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    if (waypoints_.empty()) {
      res->success = false;
      res->message = "No waypoints collected yet. Use RViz 'Publish Point' or /waypoints/load.";
      return;
    }
    if (active_) {
      res->success = false;
      res->message = "Navigation is already running.";
      return;
    }
    active_ = true;
    current_index_ = 0;
    sendCurrentWaypoint();
    res->success = true;
    res->message = "Started autonomous tour with " + std::to_string(waypoints_.size()) + " waypoints.";
  }

  void onStop(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    cancelActiveGoal();
    res->success = true;
    res->message = "Stopped autonomous tour (waypoints kept).";
  }

  void onClear(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    cancelActiveGoal();
    waypoints_.clear();
    current_index_ = 0;
    publishMarkers();
    res->success = true;
    res->message = "Cleared all waypoints.";
  }

  void onSave(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    if (waypoints_.empty()) {
      res->success = false;
      res->message = "No waypoints to save.";
      return;
    }
    std::ofstream out(waypoints_file_);
    if (!out.is_open()) {
      res->success = false;
      res->message = "Failed to open file for writing: " + waypoints_file_;
      return;
    }
    out << "# x y (frame: " << frame_id_ << ")\n";
    for (const auto & wp : waypoints_) {
      out << wp.x << " " << wp.y << "\n";
    }
    res->success = true;
    res->message = "Saved " + std::to_string(waypoints_.size()) + " waypoints to " + waypoints_file_;
    RCLCPP_INFO(get_logger(), "%s", res->message.c_str());
  }

  bool loadFromFile(std::string & message)
  {
    std::ifstream in(waypoints_file_);
    if (!in.is_open()) {
      message = "Cannot open waypoints file: " + waypoints_file_;
      return false;
    }
    std::vector<Waypoint2D> loaded;
    std::string line;
    while (std::getline(in, line)) {
      if (line.empty() || line[0] == '#') {
        continue;
      }
      std::istringstream iss(line);
      double x = 0.0;
      double y = 0.0;
      if (iss >> x >> y && std::isfinite(x) && std::isfinite(y)) {
        loaded.push_back({x, y});
      }
    }
    if (loaded.empty()) {
      message = "No valid waypoints found in: " + waypoints_file_;
      return false;
    }
    waypoints_ = std::move(loaded);
    publishMarkers();
    message = "Loaded " + std::to_string(waypoints_.size()) + " waypoints from " + waypoints_file_;
    return true;
  }

  void onLoad(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    cancelActiveGoal();
    res->success = loadFromFile(res->message);
  }

  void publishMarkers()
  {
    visualization_msgs::msg::MarkerArray array;

    visualization_msgs::msg::Marker del;
    del.header.frame_id = frame_id_;
    del.header.stamp = now();
    del.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(del);

    if (waypoints_.empty()) {
      marker_pub_->publish(array);
      return;
    }

    visualization_msgs::msg::Marker line;
    line.header.frame_id = frame_id_;
    line.header.stamp = now();
    line.ns = "waypoint_path";
    line.id = 0;
    line.type = visualization_msgs::msg::Marker::LINE_STRIP;
    line.action = visualization_msgs::msg::Marker::ADD;
    line.scale.x = 0.05;
    line.color.r = 0.1f;
    line.color.g = 0.6f;
    line.color.b = 1.0f;
    line.color.a = 0.9f;

    for (std::size_t i = 0; i < waypoints_.size(); ++i) {
      geometry_msgs::msg::Point p;
      p.x = waypoints_[i].x;
      p.y = waypoints_[i].y;
      p.z = 0.08;
      line.points.push_back(p);

      visualization_msgs::msg::Marker sphere;
      sphere.header.frame_id = frame_id_;
      sphere.header.stamp = now();
      sphere.ns = "waypoint_spheres";
      sphere.id = static_cast<int>(i + 1);
      sphere.type = visualization_msgs::msg::Marker::SPHERE;
      sphere.action = visualization_msgs::msg::Marker::ADD;
      sphere.pose.position = p;
      sphere.pose.orientation.w = 1.0;
      sphere.scale.x = 0.18;
      sphere.scale.y = 0.18;
      sphere.scale.z = 0.18;
      sphere.color.r = 0.1f;
      sphere.color.g = 0.9f;
      sphere.color.b = 0.2f;
      sphere.color.a = 0.95f;
      array.markers.push_back(sphere);

      visualization_msgs::msg::Marker text;
      text.header.frame_id = frame_id_;
      text.header.stamp = now();
      text.ns = "waypoint_labels";
      text.id = static_cast<int>(i + 1);
      text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      text.action = visualization_msgs::msg::Marker::ADD;
      text.pose.position = p;
      text.pose.position.z = 0.28;
      text.pose.orientation.w = 1.0;
      text.scale.z = 0.22;
      text.color.r = 1.0f;
      text.color.g = 1.0f;
      text.color.b = 1.0f;
      text.color.a = 1.0f;
      text.text = std::to_string(i + 1);
      array.markers.push_back(text);
    }

    if (loop_ && waypoints_.size() >= 2) {
      geometry_msgs::msg::Point p0;
      p0.x = waypoints_[0].x;
      p0.y = waypoints_[0].y;
      p0.z = 0.08;
      line.points.push_back(p0);
    }
    if (line.points.size() >= 2) {
      array.markers.push_back(line);
    }

    marker_pub_->publish(array);
  }

  std::string frame_id_;
  std::string waypoints_file_;
  bool loop_{false};
  bool active_{false};
  std::size_t current_index_{0};
  std::vector<Waypoint2D> waypoints_;

  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  GoalHandleNav::SharedPtr active_goal_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr clicked_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr load_srv_;
  rclcpp::TimerBase::SharedPtr start_timer_;
};

}  // namespace racecar_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<racecar_control::WaypointNavigator>());
  rclcpp::shutdown();
  return 0;
}
