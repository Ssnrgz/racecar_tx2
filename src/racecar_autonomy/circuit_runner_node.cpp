#include "racecar_autonomy/circuit_runner_node.hpp"

#include <cmath>
#include <iomanip>
#include <sstream>

#include "racecar_autonomy/waypoint_loader.hpp"

namespace racecar_autonomy
{

const char * toString(RunnerState state) noexcept
{
  switch (state) {
    case RunnerState::IDLE: return "IDLE";
    case RunnerState::RUNNING: return "RUNNING";
    case RunnerState::PAUSED: return "PAUSED";
    case RunnerState::COMPLETED: return "COMPLETED";
    case RunnerState::ERROR: return "ERROR";
  }
  return "UNKNOWN";
}

CircuitRunnerNode::CircuitRunnerNode(const rclcpp::NodeOptions & options)
: Node("circuit_runner", options)
{
  frame_id_ = declare_parameter<std::string>("frame_id", "map");
  waypoints_file_ = declare_parameter<std::string>("waypoints_file", "/home/jetson/waypoints.txt");
  loop_ = declare_parameter<bool>("loop", true);
  max_laps_ = declare_parameter<int>("max_laps", 0);
  advance_radius_m_ = declare_parameter<double>("advance_radius_m", 0.65);
  max_retries_ = declare_parameter<int>("max_retries", 2);
  retry_delay_ms_ = declare_parameter<int>("retry_delay_ms", 500);
  skip_unreachable_ = declare_parameter<bool>("skip_unreachable", true);
  server_wait_sec_ = declare_parameter<double>("server_wait_sec", 3.0);
  const bool auto_start = declare_parameter<bool>("auto_start", false);
  const double auto_start_delay_sec = declare_parameter<double>("auto_start_delay_sec", 2.0);
  declare_parameter<std::vector<double>>("waypoints_xy", std::vector<double>{});

  nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

  clicked_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
    "/clicked_point", 10,
    std::bind(&CircuitRunnerNode::onClickedPoint, this, std::placeholders::_1));

  rclcpp::QoS latched_qos(1);
  latched_qos.transient_local().reliable();
  marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
    "/circuit/markers", latched_qos);
  status_pub_ = create_publisher<std_msgs::msg::String>(
    "/circuit/status", latched_qos);

  using std::placeholders::_1;
  using std::placeholders::_2;
  start_srv_ = create_service<std_srvs::srv::Trigger>(
    "/circuit/start", std::bind(&CircuitRunnerNode::onStart, this, _1, _2));
  pause_srv_ = create_service<std_srvs::srv::Trigger>(
    "/circuit/pause", std::bind(&CircuitRunnerNode::onPause, this, _1, _2));
  resume_srv_ = create_service<std_srvs::srv::Trigger>(
    "/circuit/resume", std::bind(&CircuitRunnerNode::onResume, this, _1, _2));
  stop_srv_ = create_service<std_srvs::srv::Trigger>(
    "/circuit/stop", std::bind(&CircuitRunnerNode::onStop, this, _1, _2));
  clear_srv_ = create_service<std_srvs::srv::Trigger>(
    "/circuit/clear", std::bind(&CircuitRunnerNode::onClear, this, _1, _2));
  save_srv_ = create_service<std_srvs::srv::Trigger>(
    "/circuit/save", std::bind(&CircuitRunnerNode::onSave, this, _1, _2));
  load_srv_ = create_service<std_srvs::srv::Trigger>(
    "/circuit/load", std::bind(&CircuitRunnerNode::onLoad, this, _1, _2));

  loadInitialRoute();
  publishMarkers();

  const double route_len = computeRouteLength(waypoints_, loop_);
  RCLCPP_INFO(
    get_logger(),
    "circuit_runner ready: %zu waypoints (%.2f m/lap), loop=%s, advance_radius=%.2f m.",
    waypoints_.size(), route_len, loop_ ? "true" : "false", advance_radius_m_);
  publishStatus("Ready (" + std::to_string(waypoints_.size()) + " waypoints)");

  if (auto_start && !waypoints_.empty()) {
    const auto delay = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::duration<double>(std::max(0.2, auto_start_delay_sec)));
    autostart_timer_ = create_wall_timer(
      delay,
      [this]() {
        autostart_timer_->cancel();
        if (state_ == RunnerState::IDLE && !waypoints_.empty()) {
          current_index_ = 0U;
          completed_laps_ = 0;
          consecutive_retries_ = 0;
          lap_start_time_ = std::chrono::steady_clock::now();
          setState(RunnerState::RUNNING, "Auto-started circuit tour");
          sendCurrentWaypoint();
        }
      });
  }
}

CircuitRunnerNode::~CircuitRunnerNode()
{
  cancelActiveGoal();
}

void CircuitRunnerNode::loadInitialRoute()
{
  const auto flat_xy = get_parameter("waypoints_xy").as_double_array();
  if (!flat_xy.empty()) {
    const auto res = parseFlatWaypointArray(flat_xy);
    if (res.ok) {
      waypoints_ = res.waypoints;
      RCLCPP_INFO(get_logger(), "%s", res.message.c_str());
      return;
    }
    RCLCPP_WARN(get_logger(), "Parameter waypoints_xy invalid: %s", res.message.c_str());
  }

  if (!waypoints_file_.empty()) {
    const auto res = loadWaypointsFromFile(waypoints_file_);
    if (res.ok) {
      waypoints_ = res.waypoints;
      RCLCPP_INFO(get_logger(), "%s", res.message.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "%s", res.message.c_str());
    }
  }
}

void CircuitRunnerNode::setState(RunnerState next_state, const std::string & detail)
{
  state_ = next_state;
  publishStatus(detail);
  publishMarkers();
}

void CircuitRunnerNode::publishStatus(const std::string & detail)
{
  std_msgs::msg::String msg;
  std::ostringstream oss;
  oss << '[' << toString(state_) << "] lap=" << (completed_laps_ + 1)
      << " wp=" << (waypoints_.empty() ? 0U : (current_index_ + 1U)) << '/' << waypoints_.size()
      << " | " << detail;
  msg.data = oss.str();
  status_pub_->publish(msg);
}

void CircuitRunnerNode::scheduleDispatch()
{
  // Defer async_send_goal outside rclcpp_action callbacks to avoid re-entrant
  // goal_handles_mutex_ deadlock in ROS 2 Humble.
  if (dispatch_timer_) {
    dispatch_timer_->cancel();
  }
  dispatch_timer_ = create_wall_timer(
    std::chrono::milliseconds(1),
    [this]() {
      dispatch_timer_->cancel();
      if (state_ == RunnerState::RUNNING) {
        sendCurrentWaypoint();
      }
    });
}

void CircuitRunnerNode::sendCurrentWaypoint()
{
  if (state_ != RunnerState::RUNNING || current_index_ >= waypoints_.size()) {
    return;
  }

  if (!nav_client_->action_server_is_ready()) {
    RCLCPP_ERROR(get_logger(), "Nav2 action server 'navigate_to_pose' unavailable.");
    scheduleRetry();
    return;
  }

  const auto & wp = waypoints_[current_index_];
  const double yaw = computeWaypointYaw(waypoints_, current_index_, loop_);

  NavigateToPose::Goal goal;
  goal.pose.header.frame_id = frame_id_;
  goal.pose.header.stamp = now();
  goal.pose.pose.position.x = wp.x;
  goal.pose.pose.position.y = wp.y;
  goal.pose.pose.position.z = 0.0;
  goal.pose.pose.orientation.x = 0.0;
  goal.pose.pose.orientation.y = 0.0;
  goal.pose.pose.orientation.z = std::sin(yaw * 0.5);
  goal.pose.pose.orientation.w = std::cos(yaw * 0.5);

  const std::uint64_t my_id = ++dispatch_id_;
  preempt_in_flight_ = false;
  goal_sent_time_ = std::chrono::steady_clock::now();

  RCLCPP_INFO(
    get_logger(), "Lap %d | Target WP %zu/%zu -> (x=%.3f, y=%.3f, yaw=%.1f deg)",
    completed_laps_ + 1, current_index_ + 1U, waypoints_.size(),
    wp.x, wp.y, yaw * 180.0 / M_PI);
  publishStatus("Heading to WP " + std::to_string(current_index_ + 1U));
  publishMarkers();

  auto options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
  options.goal_response_callback =
    [this, my_id](const GoalHandleNav::SharedPtr & handle) {
      onGoalResponse(my_id, handle);
    };
  options.feedback_callback =
    [this, my_id](
      GoalHandleNav::SharedPtr handle,
      const std::shared_ptr<const NavigateToPose::Feedback> feedback) {
      onFeedback(my_id, handle, feedback);
    };
  options.result_callback =
    [this, my_id](const GoalHandleNav::WrappedResult & result) {
      onResult(my_id, result);
    };

  nav_client_->async_send_goal(goal, options);
}

void CircuitRunnerNode::onGoalResponse(
  std::uint64_t dispatch_id,
  const GoalHandleNav::SharedPtr & handle)
{
  if (dispatch_id != dispatch_id_ || state_ != RunnerState::RUNNING) {
    return;
  }
  if (!handle) {
    RCLCPP_ERROR(get_logger(), "WP %zu rejected by Nav2.", current_index_ + 1U);
    scheduleRetry();
    return;
  }
  active_goal_ = handle;
}

void CircuitRunnerNode::onFeedback(
  std::uint64_t dispatch_id,
  GoalHandleNav::SharedPtr /*handle*/,
  const std::shared_ptr<const NavigateToPose::Feedback> feedback)
{
  if (dispatch_id != dispatch_id_ || state_ != RunnerState::RUNNING || preempt_in_flight_) {
    return;
  }
  if (!feedback || advance_radius_m_ <= 0.0) {
    return;
  }

  // Only pre-advance if there is a next waypoint (non-stop cornering for Ackermann cars)
  const bool has_next = (current_index_ + 1U < waypoints_.size()) ||
    (loop_ && (max_laps_ <= 0 || completed_laps_ + 1 < max_laps_));
  if (!has_next) {
    return;
  }

  // Use true Euclidean distance from current_pose to target waypoint (immune to
  // stale Nav2 distance_remaining feedback while a new path is still planning).
  const auto & wp = waypoints_[current_index_];
  const double rx = feedback->current_pose.pose.position.x;
  const double ry = feedback->current_pose.pose.position.y;
  if (!std::isfinite(rx) || !std::isfinite(ry)) {
    return;
  }
  const double dist = std::hypot(wp.x - rx, wp.y - ry);
  if (dist <= advance_radius_m_) {
    preempt_in_flight_ = true;
    RCLCPP_INFO(
      get_logger(), "WP %zu reached within %.2f m (<= %.2f m) -> advancing to next.",
      current_index_ + 1U, dist, advance_radius_m_);
    advanceToNextWaypoint(/*preempt_current=*/true);
  }
}

void CircuitRunnerNode::onResult(
  std::uint64_t dispatch_id,
  const GoalHandleNav::WrappedResult & result)
{
  // Ignore stale callbacks from pre-advanced or canceled goals
  if (dispatch_id != dispatch_id_) {
    return;
  }
  active_goal_.reset();

  if (state_ != RunnerState::RUNNING) {
    return;
  }

  if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
    consecutive_retries_ = 0;
    RCLCPP_INFO(get_logger(), "Reached WP %zu/%zu.", current_index_ + 1U, waypoints_.size());
    advanceToNextWaypoint(/*preempt_current=*/false);
    return;
  }

  if (result.code == rclcpp_action::ResultCode::CANCELED) {
    RCLCPP_WARN(get_logger(), "WP %zu canceled.", current_index_ + 1U);
    return;
  }

  RCLCPP_WARN(
    get_logger(), "WP %zu failed (code=%d, retry %d/%d).",
    current_index_ + 1U, static_cast<int>(result.code),
    consecutive_retries_ + 1, max_retries_);
  scheduleRetry();
}

void CircuitRunnerNode::advanceToNextWaypoint(bool preempt_current)
{
  // Immediately invalidate the previous goal's callbacks so a late SUCCEEDED
  // result during the 1 ms dispatch window can NEVER double-advance (e.g. 2->4->6).
  ++dispatch_id_;
  active_goal_.reset();
  consecutive_retries_ = 0;
  ++current_index_;

  if (current_index_ >= waypoints_.size()) {
    ++completed_laps_;
    const auto now_tp = std::chrono::steady_clock::now();
    const double lap_sec = std::chrono::duration<double>(now_tp - lap_start_time_).count();
    lap_start_time_ = now_tp;

    RCLCPP_INFO(
      get_logger(), "=== Completed lap %d in %.1f s ===", completed_laps_, lap_sec);

    if (loop_ && (max_laps_ <= 0 || completed_laps_ < max_laps_)) {
      current_index_ = 0U;
    } else {
      if (preempt_current) {
        cancelActiveGoal();
      }
      current_index_ = 0U;
      setState(RunnerState::COMPLETED, "Finished " + std::to_string(completed_laps_) + " lap(s)");
      return;
    }
  }

  // Defer dispatch out of rclcpp_action callback; Nav2 preempts previous goal cleanly.
  scheduleDispatch();
}

void CircuitRunnerNode::scheduleRetry()
{
  if (consecutive_retries_ < max_retries_) {
    ++consecutive_retries_;
    retry_timer_ = create_wall_timer(
      std::chrono::milliseconds(std::max(100, retry_delay_ms_)),
      [this]() {
        retry_timer_->cancel();
        if (state_ == RunnerState::RUNNING) {
          sendCurrentWaypoint();
        }
      });
    return;
  }

  if (skip_unreachable_ && waypoints_.size() > 1U) {
    RCLCPP_WARN(
      get_logger(), "Skipping unreachable WP %zu after %d retries.",
      current_index_ + 1U, max_retries_);
    advanceToNextWaypoint(/*preempt_current=*/false);
  } else {
    setState(RunnerState::ERROR, "Failed at WP " + std::to_string(current_index_ + 1U));
  }
}

void CircuitRunnerNode::cancelActiveGoal()
{
  ++dispatch_id_;
  if (dispatch_timer_) {
    dispatch_timer_->cancel();
  }
  if (retry_timer_) {
    retry_timer_->cancel();
  }
  if (active_goal_) {
    nav_client_->async_cancel_goal(active_goal_);
    active_goal_.reset();
  }
}

void CircuitRunnerNode::onClickedPoint(const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  Waypoint2D wp{msg->point.x, msg->point.y, std::nullopt};
  if (!isFiniteWaypoint(wp)) {
    return;
  }
  waypoints_.push_back(wp);
  RCLCPP_INFO(
    get_logger(), "[#%zu] Added waypoint via RViz: (x=%.3f, y=%.3f)",
    waypoints_.size(), wp.x, wp.y);
  publishMarkers();
}

void CircuitRunnerNode::onStart(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  if (waypoints_.empty()) {
    res->success = false;
    res->message = "No waypoints loaded.";
    return;
  }
  if (state_ == RunnerState::RUNNING) {
    res->success = false;
    res->message = "Circuit runner is already RUNNING.";
    return;
  }
  current_index_ = 0U;
  completed_laps_ = 0;
  consecutive_retries_ = 0;
  lap_start_time_ = std::chrono::steady_clock::now();
  setState(RunnerState::RUNNING, "Started circuit tour");
  sendCurrentWaypoint();
  res->success = true;
  res->message = "Started circuit tour (" + std::to_string(waypoints_.size()) + " waypoints).";
}

void CircuitRunnerNode::onPause(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  if (state_ != RunnerState::RUNNING) {
    res->success = false;
    res->message = "Not currently RUNNING.";
    return;
  }
  cancelActiveGoal();
  setState(RunnerState::PAUSED, "Paused at WP " + std::to_string(current_index_ + 1U));
  res->success = true;
  res->message = "Paused circuit tour.";
}

void CircuitRunnerNode::onResume(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  if (state_ != RunnerState::PAUSED) {
    res->success = false;
    res->message = "Not currently PAUSED.";
    return;
  }
  setState(RunnerState::RUNNING, "Resumed at WP " + std::to_string(current_index_ + 1U));
  sendCurrentWaypoint();
  res->success = true;
  res->message = "Resumed circuit tour.";
}

void CircuitRunnerNode::onStop(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  cancelActiveGoal();
  current_index_ = 0U;
  setState(RunnerState::IDLE, "Stopped by operator");
  res->success = true;
  res->message = "Stopped circuit tour (waypoints preserved).";
}

void CircuitRunnerNode::onClear(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  cancelActiveGoal();
  waypoints_.clear();
  current_index_ = 0U;
  completed_laps_ = 0;
  setState(RunnerState::IDLE, "Cleared all waypoints");
  res->success = true;
  res->message = "Cleared all waypoints.";
}

void CircuitRunnerNode::onSave(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  std::string err;
  if (!saveWaypointsToFile(waypoints_file_, waypoints_, frame_id_, err)) {
    res->success = false;
    res->message = err;
    return;
  }
  res->success = true;
  res->message = "Saved " + std::to_string(waypoints_.size()) + " waypoints to " + waypoints_file_;
}

void CircuitRunnerNode::onLoad(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  cancelActiveGoal();
  const auto loaded = loadWaypointsFromFile(waypoints_file_);
  if (!loaded.ok) {
    res->success = false;
    res->message = loaded.message;
    return;
  }
  waypoints_ = loaded.waypoints;
  current_index_ = 0U;
  completed_laps_ = 0;
  setState(RunnerState::IDLE, loaded.message);
  res->success = true;
  res->message = loaded.message;
}

void CircuitRunnerNode::publishMarkers()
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
  line.ns = "circuit_path";
  line.id = 0;
  line.type = visualization_msgs::msg::Marker::LINE_STRIP;
  line.action = visualization_msgs::msg::Marker::ADD;
  line.scale.x = 0.05;
  line.color.r = 0.0f;
  line.color.g = 0.8f;
  line.color.b = 1.0f;
  line.color.a = 0.9f;

  for (std::size_t i = 0U; i < waypoints_.size(); ++i) {
    const bool is_active = (state_ == RunnerState::RUNNING && i == current_index_);

    geometry_msgs::msg::Point p;
    p.x = waypoints_[i].x;
    p.y = waypoints_[i].y;
    p.z = 0.08;
    line.points.push_back(p);

    visualization_msgs::msg::Marker sphere;
    sphere.header.frame_id = frame_id_;
    sphere.header.stamp = now();
    sphere.ns = "circuit_points";
    sphere.id = static_cast<int>(i + 1U);
    sphere.type = visualization_msgs::msg::Marker::SPHERE;
    sphere.action = visualization_msgs::msg::Marker::ADD;
    sphere.pose.position = p;
    sphere.pose.orientation.w = 1.0;
    const double dia = is_active ? 0.26 : 0.16;
    sphere.scale.x = dia;
    sphere.scale.y = dia;
    sphere.scale.z = dia;
    sphere.color.r = is_active ? 1.0f : 0.1f;
    sphere.color.g = is_active ? 0.65f : 0.9f;
    sphere.color.b = is_active ? 0.0f : 0.2f;
    sphere.color.a = 0.95f;
    array.markers.push_back(sphere);

    visualization_msgs::msg::Marker label;
    label.header.frame_id = frame_id_;
    label.header.stamp = now();
    label.ns = "circuit_labels";
    label.id = static_cast<int>(i + 1U);
    label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    label.action = visualization_msgs::msg::Marker::ADD;
    label.pose.position = p;
    label.pose.position.z = 0.30;
    label.pose.orientation.w = 1.0;
    label.scale.z = 0.22;
    label.color.r = 1.0f;
    label.color.g = 1.0f;
    label.color.b = 1.0f;
    label.color.a = 1.0f;
    label.text = std::to_string(i + 1U);
    array.markers.push_back(label);
  }

  if (loop_ && waypoints_.size() >= 2U) {
    geometry_msgs::msg::Point p0;
    p0.x = waypoints_.front().x;
    p0.y = waypoints_.front().y;
    p0.z = 0.08;
    line.points.push_back(p0);
  }
  if (line.points.size() >= 2U) {
    array.markers.push_back(line);
  }

  marker_pub_->publish(array);
}

}  // namespace racecar_autonomy
