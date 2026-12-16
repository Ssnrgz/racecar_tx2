#include "racecar_autonomy/mission_runner_node.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

#include "racecar_autonomy/waypoint_loader.hpp"

namespace racecar_autonomy
{

const char * toString(MissionState state) noexcept
{
  switch (state) {
    case MissionState::IDLE: return "IDLE";
    case MissionState::RUNNING: return "RUNNING";
    case MissionState::WAITING_AT_STOP: return "WAITING_AT_STOP";
    case MissionState::PAUSED: return "PAUSED";
    case MissionState::COMPLETED: return "COMPLETED";
    case MissionState::ERROR: return "ERROR";
  }
  return "UNKNOWN";
}

MissionRunnerNode::MissionRunnerNode(const rclcpp::NodeOptions & options)
: Node("mission_runner", options)
{
  frame_id_ = declare_parameter<std::string>("frame_id", "map");
  declare_parameter<double>("advance_radius_m", 0.35);  // kept for YAML compatibility
  stop_wait_sec_ = declare_parameter<double>("stop_wait_sec", 10.0);
  max_retries_ = declare_parameter<int>("max_retries", 10);
  retry_delay_ms_ = declare_parameter<int>("retry_delay_ms", 800);

  declare_parameter<std::vector<double>>("lap1_before_stop_xy", std::vector<double>{});
  declare_parameter<std::vector<double>>("stop_bay_xy", std::vector<double>{});
  declare_parameter<std::vector<double>>("lap1_after_stop_xy", std::vector<double>{});
  declare_parameter<std::vector<double>>("lap2_track_xy", std::vector<double>{});
  declare_parameter<std::vector<double>>("park_bay_xy", std::vector<double>{});

  nav_client_ = rclcpp_action::create_client<NavigateThroughPoses>(
    this, "navigate_through_poses");

  rclcpp::QoS latched_qos(1);
  latched_qos.transient_local().reliable();
  marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
    "/mission/markers", latched_qos);
  status_pub_ = create_publisher<std_msgs::msg::String>(
    "/mission/status", latched_qos);

  using std::placeholders::_1;
  using std::placeholders::_2;
  start_srv_ = create_service<std_srvs::srv::Trigger>(
    "/mission/start", std::bind(&MissionRunnerNode::onStart, this, _1, _2));
  pause_srv_ = create_service<std_srvs::srv::Trigger>(
    "/mission/pause", std::bind(&MissionRunnerNode::onPause, this, _1, _2));
  resume_srv_ = create_service<std_srvs::srv::Trigger>(
    "/mission/resume", std::bind(&MissionRunnerNode::onResume, this, _1, _2));
  stop_srv_ = create_service<std_srvs::srv::Trigger>(
    "/mission/stop", std::bind(&MissionRunnerNode::onStop, this, _1, _2));

  loadMissionFromParams();
  publishMarkers();

  RCLCPP_INFO(
    get_logger(),
    "mission_runner (NavigateThroughPoses) ready: %zu steps in %zu continuous leg(s) (stop_wait=%.1f s).",
    steps_.size(), legs_.size(), stop_wait_sec_);
  publishStatus("Ready (" + std::to_string(steps_.size()) + " steps, " +
                std::to_string(legs_.size()) + " legs)");
}

MissionRunnerNode::~MissionRunnerNode()
{
  cancelActiveGoal();
}

void MissionRunnerNode::loadMissionFromParams()
{
  steps_.clear();
  legs_.clear();

  auto append_section = [this](
    const std::string & param_name,
    MissionStepKind kind,
    const std::string & prefix,
    bool exact_on_last,
    double wait_on_last)
  {
    const auto arr = get_parameter(param_name).as_double_array();
    if (arr.empty()) {
      return;
    }
    const auto parsed = parseFlatWaypointArray(arr);
    if (!parsed.ok) {
      RCLCPP_ERROR(get_logger(), "Invalid %s: %s", param_name.c_str(), parsed.message.c_str());
      return;
    }
    for (std::size_t i = 0U; i < parsed.waypoints.size(); ++i) {
      const bool is_last = (i + 1U == parsed.waypoints.size());
      MissionStep step;
      step.wp = parsed.waypoints[i];
      step.kind = kind;
      step.exact_stop = exact_on_last && is_last;
      step.wait_sec = (exact_on_last && is_last) ? wait_on_last : 0.0;
      step.label = prefix + std::to_string(i + 1U);
      steps_.push_back(step);
    }
  };

  // Leg 1: Start -> Durak (STOP bay)
  const std::size_t leg1_start = steps_.size();
  append_section("lap1_before_stop_xy", MissionStepKind::LAP1_TRACK, "L1-", false, 0.0);
  const std::size_t before_stop_end = steps_.size();
  append_section("stop_bay_xy", MissionStepKind::STOP_BAY, "STOP-", true, stop_wait_sec_);
  const std::size_t leg1_end = steps_.size();
  const bool has_stop_bay = (leg1_end > before_stop_end);

  if (has_stop_bay && leg1_end > leg1_start) {
    legs_.push_back(MissionLeg{"Leg1_ToStop", leg1_start, leg1_end, stop_wait_sec_});
  }

  // Leg 2: Post-stop finish of Lap 1 (kept separate from Lap 2 so no leg ever self-overlaps!)
  const std::size_t leg2_start = has_stop_bay ? leg1_end : leg1_start;
  append_section("lap1_after_stop_xy", MissionStepKind::LAP1_TRACK, "L1B-", false, 0.0);
  const std::size_t leg2_end = steps_.size();

  if (has_stop_bay && leg2_end > leg2_start) {
    legs_.push_back(MissionLeg{"Leg1_Finish", leg2_start, leg2_end, 0.0});
  }

  // Leg 3: Lap 2 -> Park bay (completely non-overlapping path straight into Park!)
  const std::size_t leg3_start = (has_stop_bay && leg2_end > leg2_start) ? leg2_end : leg2_start;
  append_section("lap2_track_xy", MissionStepKind::LAP2_TRACK, "L2-", false, 0.0);
  append_section("park_bay_xy", MissionStepKind::PARK_BAY, "PARK-", true, 0.0);
  const std::size_t leg3_end = steps_.size();

  if (leg3_end > leg3_start) {
    legs_.push_back(MissionLeg{"Leg2_ToPark", leg3_start, leg3_end, 0.0});
  }
}

double MissionRunnerNode::computeTangentYaw(
  std::size_t idx, std::size_t leg_start, std::size_t leg_end) const noexcept
{
  if (steps_.empty() || idx >= steps_.size() || leg_end <= leg_start) {
    return 0.0;
  }
  // Catmull-Rom chord tangent: uses (next - prev) for interior points so SmacPlannerHybrid
  // connects intermediate poses with a smooth circular arc instead of sharp kinks!
  const bool has_prev = (idx > leg_start);
  const bool has_next = (idx + 1U < leg_end);
  if (has_prev && has_next) {
    const auto & prev = steps_[idx - 1U].wp;
    const auto & nxt = steps_[idx + 1U].wp;
    return std::atan2(nxt.y - prev.y, nxt.x - prev.x);
  }
  if (has_prev) {
    const auto & prev = steps_[idx - 1U].wp;
    const auto & cur = steps_[idx].wp;
    return std::atan2(cur.y - prev.y, cur.x - prev.x);
  }
  if (has_next) {
    const auto & cur = steps_[idx].wp;
    const auto & nxt = steps_[idx + 1U].wp;
    return std::atan2(nxt.y - cur.y, nxt.x - cur.x);
  }
  // Single-point leg: use global previous step if available
  if (idx > 0U) {
    const auto & prev = steps_[idx - 1U].wp;
    const auto & cur = steps_[idx].wp;
    return std::atan2(cur.y - prev.y, cur.x - prev.x);
  }
  return 0.0;
}

void MissionRunnerNode::setState(MissionState next_state, const std::string & detail)
{
  state_ = next_state;
  publishStatus(detail);
  publishMarkers();
}

void MissionRunnerNode::publishStatus(const std::string & detail)
{
  std_msgs::msg::String msg;
  std::ostringstream oss;
  const std::string cur_lbl =
    (!steps_.empty() && current_step_idx_ < steps_.size()) ? steps_[current_step_idx_].label : "-";
  oss << '[' << toString(state_) << "] leg="
      << (legs_.empty() ? 0U : (current_leg_idx_ + 1U)) << '/' << legs_.size()
      << " step=" << (steps_.empty() ? 0U : (current_step_idx_ + 1U)) << '/' << steps_.size()
      << " (" << cur_lbl << ") | " << detail;
  msg.data = oss.str();
  status_pub_->publish(msg);
}

void MissionRunnerNode::scheduleDispatch()
{
  if (dispatch_timer_) {
    dispatch_timer_->cancel();
  }
  dispatch_timer_ = create_wall_timer(
    std::chrono::milliseconds(1),
    [this]() {
      dispatch_timer_->cancel();
      if (state_ == MissionState::RUNNING) {
        sendCurrentLeg();
      }
    });
}

void MissionRunnerNode::sendCurrentLeg()
{
  if (state_ != MissionState::RUNNING || current_leg_idx_ >= legs_.size()) {
    return;
  }
  if (!nav_client_->action_server_is_ready()) {
    RCLCPP_ERROR(get_logger(), "Nav2 action server 'navigate_through_poses' not ready.");
    scheduleRetry();
    return;
  }

  const auto & leg = legs_[current_leg_idx_];
  const std::size_t start_from = std::clamp(current_step_idx_, leg.start_idx, leg.end_idx - 1U);

  NavigateThroughPoses::Goal goal;
  const auto stamp = now();
  for (std::size_t i = start_from; i < leg.end_idx; ++i) {
    const auto & step = steps_[i];
    const double yaw = computeTangentYaw(i, leg.start_idx, leg.end_idx);

    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = frame_id_;
    ps.header.stamp = stamp;
    ps.pose.position.x = step.wp.x;
    ps.pose.position.y = step.wp.y;
    ps.pose.position.z = 0.0;
    ps.pose.orientation.x = 0.0;
    ps.pose.orientation.y = 0.0;
    ps.pose.orientation.z = std::sin(yaw * 0.5);
    ps.pose.orientation.w = std::cos(yaw * 0.5);
    goal.poses.push_back(ps);
  }

  const std::uint64_t my_id = ++dispatch_id_;

  RCLCPP_INFO(
    get_logger(),
    "Dispatching %s (%zu poses: step %zu..%zu, wait_after=%.1f s)",
    leg.name.c_str(), goal.poses.size(), start_from + 1U, leg.end_idx, leg.wait_after_sec);
  publishStatus("Running " + leg.name + " (" + std::to_string(goal.poses.size()) + " poses)");
  publishMarkers();

  auto options = rclcpp_action::Client<NavigateThroughPoses>::SendGoalOptions();
  options.goal_response_callback =
    [this, my_id](const GoalHandleNav::SharedPtr & handle) {
      onGoalResponse(my_id, handle);
    };
  options.feedback_callback =
    [this, my_id](
      GoalHandleNav::SharedPtr handle,
      const std::shared_ptr<const NavigateThroughPoses::Feedback> feedback) {
      onFeedback(my_id, handle, feedback);
    };
  options.result_callback =
    [this, my_id](const GoalHandleNav::WrappedResult & result) {
      onResult(my_id, result);
    };

  nav_client_->async_send_goal(goal, options);
}

void MissionRunnerNode::onGoalResponse(
  std::uint64_t dispatch_id,
  const GoalHandleNav::SharedPtr & handle)
{
  if (dispatch_id != dispatch_id_ || state_ != MissionState::RUNNING) {
    return;
  }
  if (!handle) {
    RCLCPP_ERROR(get_logger(), "Leg %zu rejected by Nav2.", current_leg_idx_ + 1U);
    scheduleRetry();
    return;
  }
  active_goal_ = handle;
}

void MissionRunnerNode::onFeedback(
  std::uint64_t dispatch_id,
  GoalHandleNav::SharedPtr /*handle*/,
  const std::shared_ptr<const NavigateThroughPoses::Feedback> feedback)
{
  if (dispatch_id != dispatch_id_ || state_ != MissionState::RUNNING || !feedback) {
    return;
  }
  if (current_leg_idx_ >= legs_.size()) {
    return;
  }
  const auto & leg = legs_[current_leg_idx_];
  const std::size_t remaining = static_cast<std::size_t>(
    std::max<int>(1, feedback->number_of_poses_remaining));
  const std::size_t new_step_idx =
    (remaining <= leg.end_idx) ? std::max(leg.start_idx, leg.end_idx - remaining) : leg.start_idx;

  if (new_step_idx != current_step_idx_) {
    current_step_idx_ = new_step_idx;
    RCLCPP_INFO(
      get_logger(), "Progress: step %zu/%zu [%s] (%zu poses remaining in %s)",
      current_step_idx_ + 1U, steps_.size(), steps_[current_step_idx_].label.c_str(),
      remaining, leg.name.c_str());
    publishStatus("Heading to " + steps_[current_step_idx_].label);
    publishMarkers();
  }
}

void MissionRunnerNode::onResult(
  std::uint64_t dispatch_id,
  const GoalHandleNav::WrappedResult & result)
{
  if (dispatch_id != dispatch_id_) {
    return;
  }
  active_goal_.reset();

  if (state_ != MissionState::RUNNING) {
    return;
  }

  if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
    consecutive_retries_ = 0;
    const auto & leg = legs_[current_leg_idx_];
    RCLCPP_INFO(get_logger(), "=== Completed %s ===", leg.name.c_str());
    if (leg.wait_after_sec > 0.0) {
      startDwellWait(leg.wait_after_sec);
    } else {
      advanceToNextLeg();
    }
    return;
  }

  if (result.code == rclcpp_action::ResultCode::CANCELED) {
    RCLCPP_WARN(get_logger(), "Leg %zu canceled.", current_leg_idx_ + 1U);
    return;
  }

  RCLCPP_WARN(
    get_logger(), "Leg %zu failed at step %zu (code=%d, retry %d/%d).",
    current_leg_idx_ + 1U, current_step_idx_ + 1U, static_cast<int>(result.code),
    consecutive_retries_ + 1, max_retries_);
  scheduleRetry();
}

void MissionRunnerNode::startDwellWait(double wait_sec)
{
  ++dispatch_id_;
  active_goal_.reset();
  setState(MissionState::WAITING_AT_STOP,
           "Stopped at durak for " + std::to_string(static_cast<int>(wait_sec)) + " s");
  RCLCPP_INFO(get_logger(), "=== Waiting %.1f s at STOP bay ===", wait_sec);

  const auto ms = std::chrono::milliseconds(static_cast<int>(wait_sec * 1000.0));
  dwell_timer_ = create_wall_timer(
    ms,
    [this]() {
      dwell_timer_->cancel();
      if (state_ == MissionState::WAITING_AT_STOP) {
        RCLCPP_INFO(get_logger(), "=== STOP wait complete, starting next leg ===");
        state_ = MissionState::RUNNING;
        advanceToNextLeg();
      }
    });
}

void MissionRunnerNode::advanceToNextLeg()
{
  ++dispatch_id_;
  active_goal_.reset();
  consecutive_retries_ = 0;
  ++current_leg_idx_;

  if (current_leg_idx_ >= legs_.size()) {
    RCLCPP_INFO(get_logger(), "=== MISSION COMPLETED (Parked cleanly!) ===");
    current_leg_idx_ = 0U;
    current_step_idx_ = 0U;
    setState(MissionState::COMPLETED, "Mission completed: 2 laps + stop + parked!");
    return;
  }

  current_step_idx_ = legs_[current_leg_idx_].start_idx;
  scheduleDispatch();
}

void MissionRunnerNode::scheduleRetry()
{
  if (consecutive_retries_ < max_retries_) {
    ++consecutive_retries_;
    retry_timer_ = create_wall_timer(
      std::chrono::milliseconds(std::max(100, retry_delay_ms_)),
      [this]() {
        retry_timer_->cancel();
        if (state_ == MissionState::RUNNING) {
          sendCurrentLeg();
        }
      });
    return;
  }
  setState(MissionState::ERROR, "Failed at step " + std::to_string(current_step_idx_ + 1U));
}

void MissionRunnerNode::cancelActiveGoal()
{
  ++dispatch_id_;
  if (dispatch_timer_) {
    dispatch_timer_->cancel();
  }
  if (dwell_timer_) {
    dwell_timer_->cancel();
  }
  if (retry_timer_) {
    retry_timer_->cancel();
  }
  if (active_goal_) {
    nav_client_->async_cancel_goal(active_goal_);
    active_goal_.reset();
  }
}

void MissionRunnerNode::onStart(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  if (legs_.empty()) {
    res->success = false;
    res->message = "No mission legs loaded.";
    return;
  }
  if (state_ == MissionState::RUNNING || state_ == MissionState::WAITING_AT_STOP) {
    res->success = false;
    res->message = "Mission is already active.";
    return;
  }
  current_leg_idx_ = 0U;
  current_step_idx_ = legs_[0U].start_idx;
  consecutive_retries_ = 0;
  setState(MissionState::RUNNING, "Started continuous 2-lap mission");
  scheduleDispatch();
  res->success = true;
  res->message = "Started mission (" + std::to_string(steps_.size()) +
    " steps in " + std::to_string(legs_.size()) + " legs).";
}

void MissionRunnerNode::onPause(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  if (state_ != MissionState::RUNNING && state_ != MissionState::WAITING_AT_STOP) {
    res->success = false;
    res->message = "Mission is not running.";
    return;
  }
  cancelActiveGoal();
  setState(MissionState::PAUSED, "Paused");
  res->success = true;
  res->message = "Paused mission.";
}

void MissionRunnerNode::onResume(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  if (state_ != MissionState::PAUSED) {
    res->success = false;
    res->message = "Mission is not paused.";
    return;
  }
  setState(MissionState::RUNNING, "Resumed");
  scheduleDispatch();
  res->success = true;
  res->message = "Resumed mission.";
}

void MissionRunnerNode::onStop(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  cancelActiveGoal();
  current_leg_idx_ = 0U;
  current_step_idx_ = 0U;
  setState(MissionState::IDLE, "Stopped by operator");
  res->success = true;
  res->message = "Stopped mission.";
}

void MissionRunnerNode::publishMarkers()
{
  visualization_msgs::msg::MarkerArray array;

  visualization_msgs::msg::Marker del;
  del.header.frame_id = frame_id_;
  del.header.stamp = now();
  del.action = visualization_msgs::msg::Marker::DELETEALL;
  array.markers.push_back(del);

  if (steps_.empty()) {
    marker_pub_->publish(array);
    return;
  }

  visualization_msgs::msg::Marker line;
  line.header.frame_id = frame_id_;
  line.header.stamp = now();
  line.ns = "mission_path";
  line.id = 0;
  line.type = visualization_msgs::msg::Marker::LINE_STRIP;
  line.action = visualization_msgs::msg::Marker::ADD;
  line.scale.x = 0.04;
  line.color.r = 0.1f;
  line.color.g = 0.85f;
  line.color.b = 1.0f;
  line.color.a = 0.8f;

  for (std::size_t i = 0U; i < steps_.size(); ++i) {
    const auto & s = steps_[i];
    const bool is_active =
      (state_ == MissionState::RUNNING || state_ == MissionState::WAITING_AT_STOP) &&
      i == current_step_idx_;

    geometry_msgs::msg::Point p;
    p.x = s.wp.x;
    p.y = s.wp.y;
    p.z = 0.08;
    line.points.push_back(p);

    visualization_msgs::msg::Marker sphere;
    sphere.header.frame_id = frame_id_;
    sphere.header.stamp = now();
    sphere.ns = "mission_points";
    sphere.id = static_cast<int>(i + 1U);
    sphere.type = visualization_msgs::msg::Marker::SPHERE;
    sphere.action = visualization_msgs::msg::Marker::ADD;
    sphere.pose.position = p;
    sphere.pose.orientation.w = 1.0;
    const double dia = is_active ? 0.28 : (s.exact_stop ? 0.22 : 0.15);
    sphere.scale.x = dia;
    sphere.scale.y = dia;
    sphere.scale.z = dia;

    if (is_active) {
      sphere.color.r = 1.0f; sphere.color.g = 0.55f; sphere.color.b = 0.0f;
    } else if (s.kind == MissionStepKind::STOP_BAY) {
      sphere.color.r = 1.0f; sphere.color.g = 0.95f; sphere.color.b = 0.1f;  // Yellow = Durak
    } else if (s.kind == MissionStepKind::PARK_BAY) {
      sphere.color.r = 0.95f; sphere.color.g = 0.15f; sphere.color.b = 0.95f;  // Magenta = Park
    } else if (s.kind == MissionStepKind::LAP2_TRACK) {
      sphere.color.r = 0.2f; sphere.color.g = 0.55f; sphere.color.b = 1.0f;  // Blue = Lap 2
    } else {
      sphere.color.r = 0.1f; sphere.color.g = 0.9f; sphere.color.b = 0.25f;  // Green = Lap 1
    }
    sphere.color.a = 0.95f;
    array.markers.push_back(sphere);

    visualization_msgs::msg::Marker txt;
    txt.header.frame_id = frame_id_;
    txt.header.stamp = now();
    txt.ns = "mission_labels";
    txt.id = static_cast<int>(i + 1U);
    txt.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    txt.action = visualization_msgs::msg::Marker::ADD;
    txt.pose.position = p;
    txt.pose.position.z = 0.30;
    txt.pose.orientation.w = 1.0;
    txt.scale.z = 0.18;
    txt.color.r = 1.0f; txt.color.g = 1.0f; txt.color.b = 1.0f; txt.color.a = 1.0f;
    txt.text = s.label;
    array.markers.push_back(txt);
  }

  if (line.points.size() >= 2U) {
    array.markers.push_back(line);
  }
  marker_pub_->publish(array);
}

}  // namespace racecar_autonomy
