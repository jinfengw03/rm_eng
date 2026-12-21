#ifndef RM_ENG_ACTION_SERVER_HPP
#define RM_ENG_ACTION_SERVER_HPP

#include "rm_eng_action_server/trajectory_utils.hpp"
#include "serial_port/RMEngJointState.hpp"

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include <atomic>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

class rm_eng_action_server : public rclcpp::Node {
public:
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
  using GoalHandleFJT = rclcpp_action::ServerGoalHandle<FollowJointTrajectory>;
  using JointStateMsg = sensor_msgs::msg::JointState;

  explicit rm_eng_action_server(const rclcpp::NodeOptions& options);
  ~rm_eng_action_server() override;

private:
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID& uuid,
    std::shared_ptr<const FollowJointTrajectory::Goal> goal);
  rclcpp_action::CancelResponse handle_cancel(
    const std::shared_ptr<GoalHandleFJT> goal_handle);
  void handle_accepted(const std::shared_ptr<GoalHandleFJT> goal_handle);
  void execute_move(
    const std::shared_ptr<GoalHandleFJT> goal_handle,
    std::vector<std::size_t> joint_map);
  void publish_joint_states();

  rclcpp_action::Server<FollowJointTrajectory>::SharedPtr action_server_;
  rclcpp::Publisher<JointStateMsg>::SharedPtr joint_states_publisher_;
  rclcpp::Publisher<JointStateMsg>::SharedPtr goal_joint_states_publisher_;

  std::vector<std::string> canonical_joint_names_;
  std::vector<double> mJointStates_;
  double trajectory_time_scale_{0.1};
  bool publish_simulated_joint_states_{true};
  double joint_state_publish_rate_hz_{20.0};

  std::mutex mutex_;
  std::mutex exec_thread_mutex_;
  std::thread exec_thread_;
  std::thread joint_state_pub_thread_;
  std::atomic<bool> goal_active_{false};
  std::atomic<bool> stop_requested_{false};
};

#endif  // RM_ENG_ACTION_SERVER_HPP
