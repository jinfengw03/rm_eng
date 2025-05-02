#include "goal_state_publisher/goal_state_publisher.hpp"

#include <rclcpp_components/register_node_macro.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <cmath>

GoalStatePublisher::GoalStatePublisher(const rclcpp::NodeOptions& options)
: Node("goal_joint_state_publisher", options)
{
  min_publish_interval_sec_ = this->declare_parameter<double>("min_publish_interval_sec", 10.0);
  if (min_publish_interval_sec_ < 0.0) {
    min_publish_interval_sec_ = 0.0;
  }

  rclcpp::QoS qos(10);
  last_publish_time_ = this->now();
  goal_state_publisher_ = this->create_publisher<PoseStamped>("goal_state", qos);

  sucker_goal_subscriber_ = this->create_subscription<msg_interfaces::msg::SlotState>(
    "sucker_goal", qos,
    [this](const msg_interfaces::msg::SlotState::SharedPtr msg) {
      if (!msg->slot_stabled) {
        return;
      }

      PoseStamped pose_out = msg->pose;
      pose_out.header.frame_id = "base_link";
      const bool has_stamp =
        (pose_out.header.stamp.sec != 0 || pose_out.header.stamp.nanosec != 0);
      const rclcpp::Time msg_time = has_stamp
        ? rclcpp::Time(pose_out.header.stamp, this->get_clock()->get_clock_type())
        : this->now();

      if (has_published_) {
        const double elapsed_sec = (msg_time - last_publish_time_).seconds();
        if (elapsed_sec < 0.0) {
          RCLCPP_WARN(
            this->get_logger(),
            "Detected timestamp rollback (%.3fs); resetting throttle baseline",
            elapsed_sec);
          last_publish_time_ = msg_time;
          return;
        }
        if (elapsed_sec <= min_publish_interval_sec_) {
          return;
        }
      }

      const auto& o = pose_out.pose.orientation;
      const double norm = std::sqrt(o.x * o.x + o.y * o.y + o.z * o.z + o.w * o.w);
      tf2::Quaternion q(0.0, 0.0, 0.0, 1.0);
      if (std::isfinite(norm) && norm > 1e-12) {
        q.setValue(o.x / norm, o.y / norm, o.z / norm, o.w / norm);
        pose_out.pose.orientation.x = q.x();
        pose_out.pose.orientation.y = q.y();
        pose_out.pose.orientation.z = q.z();
        pose_out.pose.orientation.w = q.w();
      } else {
        RCLCPP_WARN(this->get_logger(), "Invalid quaternion norm; normalizing to identity");
        pose_out.pose.orientation.x = 0.0;
        pose_out.pose.orientation.y = 0.0;
        pose_out.pose.orientation.z = 0.0;
        pose_out.pose.orientation.w = 1.0;
      }

      double roll = 0.0, pitch = 0.0, yaw = 0.0;
      tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
      RCLCPP_INFO(
        this->get_logger(),
        "Goal state: x=%.4f, y=%.4f, z=%.4f | RPY(deg)=(%.2f, %.2f, %.2f)",
        pose_out.pose.position.x,
        pose_out.pose.position.y,
        pose_out.pose.position.z,
        roll * 180.0 / M_PI,
        pitch * 180.0 / M_PI,
        yaw * 180.0 / M_PI);

      goal_state_publisher_->publish(pose_out);
      last_publish_time_ = msg_time;
      has_published_ = true;
    });
}

void GoalStatePublisher::visionTargetMsgCallBack(const PoseStamped::SharedPtr msg)
{
  goal_state_publisher_->publish(*msg);
}

RCLCPP_COMPONENTS_REGISTER_NODE(GoalStatePublisher)
