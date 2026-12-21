#ifndef RM_ARM_AUTO_CONTROL_HPP_
#define RM_ARM_AUTO_CONTROL_HPP_

#include "rm_eng_auto_control/payload_geometry.hpp"
#include "rm_eng_auto_control/slot.hpp"
#include "rm_eng_auto_control/slot_geometry.hpp"
#include "rm_eng_auto_control/urdf_updater.hpp"

#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <msg_interfaces/msg/payload_state.hpp>
#include <msg_interfaces/msg/slot_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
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
  void payloadStateCallback(const msg_interfaces::msg::PayloadState::SharedPtr msg);
  void applyPayloadToPlanningScene(
    bool attached,
    const std::string& object_id,
    const std::string& attach_link,
    double side_length,
    const slot_geometry::Pose3D& pose_in_link);
  void updateAndPublishUrdf(bool attached, const slot_geometry::Pose3D& pose_in_link);
  void planForGoal(const geometry_msgs::msg::Pose& target_pose);
  void loadBaseUrdf();

  void publish_main_resource_island();
  void publish_slot(const msg_interfaces::msg::SlotState& slot_state);
  void publish_slot();
  void publish_mine();
  void main_resource_island_action();
  shape_msgs::msg::Mesh assimpToShapeMsgMesh(const aiMesh* mesh);
  shape_msgs::msg::Mesh loadSTLAsShapeMsgMesh(const std::string& file_path);

  bool execute_trajectory_{false};
  bool publish_default_slot_{false};
  bool enable_payload_tracking_{true};
  bool auto_replan_on_payload_change_{true};
  bool update_urdf_on_payload_change_{true};
  std::string planning_group_{"robotic_arm"};
  std::string end_effector_link_{"mine_link"};
  std::string planning_pipeline_{"ompl"};
  std::string planner_id_{"RRTstarkConfigDefault"};
  double planning_scene_wait_timeout_sec_{5.0};

  std::string payload_topic_{"/payload_state"};
  std::string payload_attach_link_{"roll_link_2"};
  std::string payload_object_id_{"mine_cube"};
  std::string mine_joint_name_{"mine_joint"};
  std::string urdf_path_;
  std::string updated_urdf_output_path_;
  std::string updated_urdf_topic_{"robot_description"};
  std::string base_urdf_xml_;
  double replan_position_threshold_m_{0.01};
  double replan_angle_threshold_rad_{0.05};

  bool payload_attached_{false};
  slot_geometry::Pose3D current_payload_pose_{};
  bool has_last_goal_{false};
  geometry_msgs::msg::Pose last_target_pose_{};
  PoseStamped last_pose_{};

  rclcpp::Node::SharedPtr move_group_node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> move_group_executor_;
  std::thread move_group_spinner_thread_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;

  rclcpp::Subscription<msg_interfaces::msg::SlotState>::SharedPtr slot_pose_subscriber_;
  rclcpp::Subscription<msg_interfaces::msg::PayloadState>::SharedPtr payload_state_subscriber_;
  rclcpp::Subscription<PoseStamped>::SharedPtr goal_joint_state_subscriber_;
  rclcpp::Publisher<moveit_msgs::msg::PlanningScene>::SharedPtr planning_scene_diff_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr updated_urdf_publisher_;
};

#endif  // RM_ARM_AUTO_CONTROL_HPP_
