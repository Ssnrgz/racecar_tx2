#ifndef RACECAR_AUTONOMY__MISSION_RUNNER_NODE_HPP_
#define RACECAR_AUTONOMY__MISSION_RUNNER_NODE_HPP_

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_through_poses.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "racecar_autonomy/waypoint_loader.hpp"

namespace racecar_autonomy
{

enum class MissionState : std::uint8_t
{
  IDLE,
  RUNNING,
  WAITING_AT_STOP,
  PAUSED,
  COMPLETED,
  ERROR
};

enum class MissionStepKind : std::uint8_t
{
  LAP1_TRACK,
  STOP_BAY,
  LAP2_TRACK,
  PARK_BAY
};

struct MissionStep
{
  Waypoint2D wp;
  MissionStepKind kind{MissionStepKind::LAP1_TRACK};
  bool exact_stop{false};
  double wait_sec{0.0};
  std::string label;
};

struct MissionLeg
{
  std::string name;
  std::size_t start_idx{0U};
  std::size_t end_idx{0U};  // exclusive
  double wait_after_sec{0.0};
};

const char * toString(MissionState state) noexcept;

/// Continuous multi-leg 2-lap mission executor using Nav2 NavigateThroughPoses.
/// Sends each leg as ONE continuous curve (no per-waypoint interruptions or skipping)
/// with Catmull-Rom chord-tangent yaws for silky-smooth Ackermann arcs.
class MissionRunnerNode : public rclcpp::Node
{
public:
  using NavigateThroughPoses = nav2_msgs::action::NavigateThroughPoses;
  using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateThroughPoses>;

  explicit MissionRunnerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~MissionRunnerNode() override;

private:
  void loadMissionFromParams();
  double computeTangentYaw(std::size_t idx, std::size_t leg_start, std::size_t leg_end) const noexcept;
  void setState(MissionState next_state, const std::string & detail);
  void publishStatus(const std::string & detail);
  void publishMarkers();

  void scheduleDispatch();
  void sendCurrentLeg();
  void onGoalResponse(std::uint64_t dispatch_id, const GoalHandleNav::SharedPtr & handle);
  void onFeedback(
    std::uint64_t dispatch_id,
    GoalHandleNav::SharedPtr handle,
    const std::shared_ptr<const NavigateThroughPoses::Feedback> feedback);
  void onResult(std::uint64_t dispatch_id, const GoalHandleNav::WrappedResult & result);

  void startDwellWait(double wait_sec);
  void advanceToNextLeg();
  void scheduleRetry();
  void cancelActiveGoal();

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

  std::string frame_id_{"map"};
  double stop_wait_sec_{10.0};
  int max_retries_{10};
  int retry_delay_ms_{800};

  std::vector<MissionStep> steps_;
  std::vector<MissionLeg> legs_;
  std::size_t current_leg_idx_{0U};
  std::size_t current_step_idx_{0U};
  MissionState state_{MissionState::IDLE};
  int consecutive_retries_{0};
  std::uint64_t dispatch_id_{0U};

  rclcpp_action::Client<NavigateThroughPoses>::SharedPtr nav_client_;
  GoalHandleNav::SharedPtr active_goal_;

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pause_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resume_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_srv_;

  rclcpp::TimerBase::SharedPtr dispatch_timer_;
  rclcpp::TimerBase::SharedPtr dwell_timer_;
  rclcpp::TimerBase::SharedPtr retry_timer_;
};

}  // namespace racecar_autonomy

#endif  // RACECAR_AUTONOMY__MISSION_RUNNER_NODE_HPP_
