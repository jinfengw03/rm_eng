#ifndef RM_ARM_AUTO_CONTROL_HPP_
#define RM_ARM_AUTO_CONTROL_HPP_

#include "rm_eng_auto_control/slot.hpp"
#include "rm_eng_auto_control/slot_geometry.hpp"

#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <msg_interfaces/msg/slot_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>

#include <memory>
#include <string>
#include <thread>

class RMEngAutoControl : public rclcpp::Node {
public:
  using PoseStamped = geometry_msgs::msg::PoseStamped;

  explicit RMEngAutoControl(const rclcpp::NodeOptions& options);
  ~RMEngAutoControl() override;
  void goalStateCallback(const PoseStamped::SharedPtr msg);

private:
  void publish_main_resource_island();
  void publish_slot(const msg_interfaces::msg::SlotState& slot_state);
  void publish_slot();
  void publish_mine();
  void main_resource_island_action();
  shape_msgs::msg::Mesh assimpToShapeMsgMesh(const aiMesh* mesh);
  shape_msgs::msg::Mesh loadSTLAsShapeMsgMesh(const std::string& file_path);

  bool execute_trajectory_{false};
  bool publish_default_slot_{false};
  std::string planning_group_{"robotic_arm"};
  std::string end_effector_link_{"mine_link"};
  std::string planning_pipeline_{"ompl"};
  std::string planner_id_{"RRTstarkConfigDefault"};
  double planning_scene_wait_timeout_sec_{5.0};

  geometry_msgs::msg::Pose last_target_pose_;
  PoseStamped last_pose_;

  rclcpp::Node::SharedPtr move_group_node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> move_group_executor_;
  std::thread move_group_spinner_thread_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;

  rclcpp::Subscription<msg_interfaces::msg::SlotState>::SharedPtr slot_pose_subscriber_;
  rclcpp::Subscription<PoseStamped>::SharedPtr goal_joint_state_subscriber_;
  rclcpp::Publisher<moveit_msgs::msg::PlanningScene>::SharedPtr planning_scene_diff_publisher_;
};

#endif  // RM_ARM_AUTO_CONTROL_HPP_
