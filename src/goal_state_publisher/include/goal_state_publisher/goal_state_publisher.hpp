#ifndef GOAL_STATE_PUBLISHER_HPP_
#define GOAL_STATE_PUBLISHER_HPP_

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <msg_interfaces/msg/slot_state.hpp>
#include <rclcpp/rclcpp.hpp>

class GoalStatePublisher : public rclcpp::Node {
public:
  using PoseStamped = geometry_msgs::msg::PoseStamped;

  explicit GoalStatePublisher(const rclcpp::NodeOptions& options);
  ~GoalStatePublisher() override = default;

private:
  void visionTargetMsgCallBack(const PoseStamped::SharedPtr msg);

  rclcpp::Publisher<PoseStamped>::SharedPtr goal_state_publisher_;
  rclcpp::Subscription<msg_interfaces::msg::SlotState>::SharedPtr sucker_goal_subscriber_;
  rclcpp::Time last_publish_time_;
  bool has_published_{false};
  double min_publish_interval_sec_{10.0};
};

#endif  // GOAL_STATE_PUBLISHER_HPP_
