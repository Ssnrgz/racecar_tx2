#ifndef RACECAR_AUTONOMY__CIRCUIT_RUNNER_NODE_HPP_
#define RACECAR_AUTONOMY__CIRCUIT_RUNNER_NODE_HPP_

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "racecar_autonomy/waypoint.hpp"

namespace racecar_autonomy
{

enum class RunnerState
{
  IDLE,
  RUNNING,
  PAUSED,
  COMPLETED,
  ERROR
};

const char * toString(RunnerState state) noexcept;

class CircuitRunnerNode final : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  explicit CircuitRunnerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~CircuitRunnerNode() override;

private:
  // Parameter & route initialization
  void loadInitialRoute();

  // State transitions & navigation dispatch
  void scheduleDispatch();
  void sendCurrentWaypoint();
  void advanceToNextWaypoint(bool preempt_current);
  void scheduleRetry();
  void cancelActiveGoal();
  void setState(RunnerState next_state, const std::string & detail);

  // ROS callbacks
  void onClickedPoint(const geometry_msgs::msg::PointStamped::SharedPtr msg);
  void onGoalResponse(std::uint64_t dispatch_id, const GoalHandleNav::SharedPtr & handle);
  void onFeedback(
    std::uint64_t dispatch_id,
    GoalHandleNav::SharedPtr handle,
    const std::shared_ptr<const NavigateToPose::Feedback> feedback);
  void onResult(std::uint64_t dispatch_id, const GoalHandleNav::WrappedResult & result);

  // Control services
  void onStart(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  void onPause(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  void onResume(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  void onStop(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  void onClear(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  void onSave(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  void onLoad(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);

  // Visualization & telemetry
  void publishMarkers();
  void publishStatus(const std::string & detail);

  // Configuration parameters
  std::string frame_id_;
  std::string waypoints_file_;
  bool loop_{true};
  int max_laps_{0};               // 0 = infinite when loop=true
  double advance_radius_m_{0.65}; // Pre-advance to next waypoint for non-stop cornering
  int max_retries_{2};
  int retry_delay_ms_{500};
  bool skip_unreachable_{true};
  double server_wait_sec_{3.0};

  // Runtime state
  RunnerState state_{RunnerState::IDLE};
  std::vector<Waypoint2D> waypoints_;
  std::size_t current_index_{0U};
  int completed_laps_{0};
  int consecutive_retries_{0};
  std::uint64_t dispatch_id_{0U};
  bool preempt_in_flight_{false};
  std::chrono::steady_clock::time_point lap_start_time_{};
  std::chrono::steady_clock::time_point goal_sent_time_{};

  // ROS interfaces
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  GoalHandleNav::SharedPtr active_goal_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr clicked_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pause_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resume_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr load_srv_;
  rclcpp::TimerBase::SharedPtr dispatch_timer_;
  rclcpp::TimerBase::SharedPtr retry_timer_;
  rclcpp::TimerBase::SharedPtr autostart_timer_;
};

}  // namespace racecar_autonomy

#endif  // RACECAR_AUTONOMY__CIRCUIT_RUNNER_NODE_HPP_
