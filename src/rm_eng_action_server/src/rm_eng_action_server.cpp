#include "rm_eng_action_server/rm_eng_action_server.hpp"

#include "rclcpp_components/register_node_macro.hpp"

#include <chrono>
#include <iomanip>
#include <sstream>

namespace {
struct ActiveGoalGuard {
  std::atomic<bool>& flag;
  ~ActiveGoalGuard() { flag.store(false); }
};
}  // namespace

rm_eng_action_server::rm_eng_action_server(const rclcpp::NodeOptions& options)
: Node("rm_eng_action_server", options)
{
  canonical_joint_names_.assign(
    action_server_utils::kCanonicalJointNames.begin(),
    action_server_utils::kCanonicalJointNames.end());

  trajectory_time_scale_ = this->declare_parameter<double>("trajectory_time_scale", 0.1);
  publish_simulated_joint_states_ = this->declare_parameter<bool>(
    "publish_simulated_joint_states", true);
  joint_state_publish_rate_hz_ = this->declare_parameter<double>(
    "joint_state_publish_rate_hz", 20.0);
  if (joint_state_publish_rate_hz_ <= 0.0) {
    joint_state_publish_rate_hz_ = 20.0;
  }

  // Canonical order: [yaw_joint_1, pitch_joint_1, pitch_joint_2, roll_joint_1, pitch_joint_3, roll_joint_2]
  const std::vector<double> default_init = {0.0, -0.872, 2.355, 0.0, -1.57, 0.0};
  auto init_positions = this->declare_parameter<std::vector<double>>(
    "initial_joint_positions", default_init);
  if (init_positions.size() != canonical_joint_names_.size()) {
    RCLCPP_WARN(
      this->get_logger(),
      "initial_joint_positions size (%zu) != %zu; falling back to defaults",
      init_positions.size(), canonical_joint_names_.size());
    init_positions = default_init;
  }
  mJointStates_ = init_positions;

  rclcpp::QoS qos(10);
  joint_states_publisher_ = this->create_publisher<JointStateMsg>("joint_states", qos);
  goal_joint_states_publisher_ = this->create_publisher<JointStateMsg>("goal_joint_states", qos);

  action_server_ = rclcpp_action::create_server<FollowJointTrajectory>(
    this,
    "/robotic_arm_controller/follow_joint_trajectory",
    std::bind(&rm_eng_action_server::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&rm_eng_action_server::handle_cancel, this, std::placeholders::_1),
    std::bind(&rm_eng_action_server::handle_accepted, this, std::placeholders::_1));

  if (publish_simulated_joint_states_) {
    joint_state_pub_thread_ = std::thread(&rm_eng_action_server::publish_joint_states, this);
  }
}

rm_eng_action_server::~rm_eng_action_server()
{
  stop_requested_.store(true);
  {
    std::lock_guard<std::mutex> lock(exec_thread_mutex_);
    if (exec_thread_.joinable()) {
      exec_thread_.join();
    }
  }
  if (joint_state_pub_thread_.joinable()) {
    joint_state_pub_thread_.join();
  }
}

rclcpp_action::GoalResponse rm_eng_action_server::handle_goal(
  const rclcpp_action::GoalUUID& /*uuid*/,
  std::shared_ptr<const FollowJointTrajectory::Goal> goal)
{
  RCLCPP_INFO(
    this->get_logger(), "Received goal request (frame_id: %s)",
    goal->trajectory.header.frame_id.c_str());

  if (goal_active_.load()) {
    RCLCPP_WARN(
      this->get_logger(),
      "Rejecting goal: another trajectory is already executing");
    return rclcpp_action::GoalResponse::REJECT;
  }

  std::vector<std::size_t> point_sizes;
  point_sizes.reserve(goal->trajectory.points.size());
  for (const auto& pt : goal->trajectory.points) {
    point_sizes.push_back(pt.positions.size());
  }

  std::vector<std::size_t> joint_map;
  std::string err;
  if (!action_server_utils::validateTrajectory(
        goal->trajectory.joint_names, point_sizes, canonical_joint_names_, joint_map, &err))
  {
    RCLCPP_ERROR(this->get_logger(), "Rejecting invalid trajectory: %s", err.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }

  for (std::size_t i = 0; i < goal->trajectory.points.size(); ++i) {
    const auto& pt = goal->trajectory.points[i];
    std::ostringstream oss;
    oss << "point[" << i << "]:";
    for (std::size_t j = 0; j < goal->trajectory.joint_names.size(); ++j) {
      oss << " " << goal->trajectory.joint_names[j] << "="
          << std::fixed << std::setprecision(4) << pt.positions[j];
    }
    RCLCPP_DEBUG(this->get_logger(), "%s", oss.str().c_str());
  }

  bool expected = false;
  if (!goal_active_.compare_exchange_strong(expected, true)) {
    RCLCPP_WARN(this->get_logger(), "Rejecting concurrent goal");
    return rclcpp_action::GoalResponse::REJECT;
  }

  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse rm_eng_action_server::handle_cancel(
  const std::shared_ptr<GoalHandleFJT> /*goal_handle*/)
{
  RCLCPP_INFO(this->get_logger(), "Received request to cancel goal");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void rm_eng_action_server::handle_accepted(const std::shared_ptr<GoalHandleFJT> goal_handle)
{
  const auto goal = goal_handle->get_goal();
  std::vector<std::size_t> joint_map;
  std::string err;
  if (!action_server_utils::buildJointIndexMap(
        goal->trajectory.joint_names, canonical_joint_names_, joint_map, &err))
  {
    auto result = std::make_shared<FollowJointTrajectory::Result>();
    result->error_code = FollowJointTrajectory::Result::INVALID_JOINTS;
    result->error_string = err;
    goal_active_.store(false);
    goal_handle->abort(result);
    return;
  }

  std::lock_guard<std::mutex> lock(exec_thread_mutex_);
  if (exec_thread_.joinable()) {
    exec_thread_.join();
  }
  exec_thread_ = std::thread(
    &rm_eng_action_server::execute_move, this, goal_handle, std::move(joint_map));
}

void rm_eng_action_server::execute_move(
  const std::shared_ptr<GoalHandleFJT> goal_handle,
  std::vector<std::size_t> joint_map)
{
  ActiveGoalGuard guard{goal_active_};
  const auto goal = goal_handle->get_goal();
  auto result = std::make_shared<FollowJointTrajectory::Result>();

  RCLCPP_INFO(
    this->get_logger(), "Executing trajectory (%zu waypoints, time_scale=%.3f)",
    goal->trajectory.points.size(), trajectory_time_scale_);

  for (std::size_t idx = 0; idx < goal->trajectory.points.size(); ++idx) {
    if (!rclcpp::ok() || stop_requested_.load()) {
      result->error_code = FollowJointTrajectory::Result::GOAL_TOLERANCE_VIOLATED;
      result->error_string = "action server shutting down";
      goal_handle->abort(result);
      return;
    }
    if (goal_handle->is_canceling()) {
      result->error_code = -1;
      result->error_string = "goal canceled";
      goal_handle->canceled(result);
      RCLCPP_INFO(this->get_logger(), "Goal canceled");
      return;
    }

    if (idx > 0) {
      const auto& prev_t = goal->trajectory.points[idx - 1].time_from_start;
      const auto& curr_t = goal->trajectory.points[idx].time_from_start;
      const int64_t sleep_ns = action_server_utils::computeSegmentSleepNs(
        prev_t.sec, prev_t.nanosec, curr_t.sec, curr_t.nanosec, trajectory_time_scale_);
      if (sleep_ns > 0) {
        rclcpp::sleep_for(std::chrono::nanoseconds(sleep_ns));
      }
    }

    if (goal_handle->is_canceling()) {
      result->error_code = -1;
      result->error_string = "goal canceled";
      goal_handle->canceled(result);
      RCLCPP_INFO(this->get_logger(), "Goal canceled");
      return;
    }

    std::vector<double> snapshot;
    std::string err;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!action_server_utils::applyWaypointToJointState(
            goal->trajectory.points[idx].positions, joint_map, mJointStates_, &err))
      {
        result->error_code = FollowJointTrajectory::Result::INVALID_GOAL;
        result->error_string = err;
        goal_handle->abort(result);
        RCLCPP_ERROR(this->get_logger(), "Failed applying waypoint %zu: %s", idx, err.c_str());
        return;
      }
      snapshot = mJointStates_;
    }

    JointStateMsg msg;
    msg.header.frame_id = "base_link";
    msg.header.stamp = this->now();
    msg.name = canonical_joint_names_;
    msg.position = snapshot;
    goal_joint_states_publisher_->publish(msg);

    auto feedback = std::make_shared<FollowJointTrajectory::Feedback>();
    feedback->header.frame_id = goal->trajectory.header.frame_id;
    feedback->header.stamp = msg.header.stamp;
    feedback->joint_names = canonical_joint_names_;
    feedback->actual.positions = snapshot;
    feedback->desired.positions = snapshot;
    goal_handle->publish_feedback(feedback);
  }

  result->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
  result->error_string = "";
  goal_handle->succeed(result);
  RCLCPP_INFO(this->get_logger(), "Goal succeeded");
}

void rm_eng_action_server::publish_joint_states()
{
  rclcpp::Rate rate(joint_state_publish_rate_hz_);
  while (rclcpp::ok() && !stop_requested_.load()) {
    JointStateMsg joint_states;
    joint_states.header.frame_id = "base_link";
    joint_states.header.stamp = this->now();
    joint_states.name = canonical_joint_names_;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      joint_states.position = mJointStates_;
    }
    joint_states_publisher_->publish(joint_states);
    rate.sleep();
  }
}

RCLCPP_COMPONENTS_REGISTER_NODE(rm_eng_action_server)
