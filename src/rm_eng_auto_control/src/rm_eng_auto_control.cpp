#include "rm_eng_auto_control/rm_eng_auto_control.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <algorithm>
#include <chrono>
#include <fstream>
#include <sstream>
#include <stdexcept>

RMEngAutoControl::RMEngAutoControl(const rclcpp::NodeOptions& options)
: Node("rm_arm_auto_control", options)
{
  execute_trajectory_ = this->declare_parameter<bool>("execute_trajectory", false);
  publish_default_slot_ = this->declare_parameter<bool>("publish_default_slot", false);
  enable_payload_tracking_ = this->declare_parameter<bool>("enable_payload_tracking", true);
  auto_replan_on_payload_change_ =
    this->declare_parameter<bool>("auto_replan_on_payload_change", true);
  update_urdf_on_payload_change_ =
    this->declare_parameter<bool>("update_urdf_on_payload_change", true);

  planning_group_ = this->declare_parameter<std::string>("planning_group", "robotic_arm");
  end_effector_link_ = this->declare_parameter<std::string>("end_effector_link", "mine_link");
  planning_pipeline_ = this->declare_parameter<std::string>("planning_pipeline", "ompl");
  planner_id_ = this->declare_parameter<std::string>("planner_id", "RRTstarkConfigDefault");
  planning_scene_wait_timeout_sec_ =
    this->declare_parameter<double>("planning_scene_wait_timeout_sec", 5.0);

  payload_topic_ = this->declare_parameter<std::string>("payload_topic", "/payload_state");
  payload_attach_link_ = this->declare_parameter<std::string>("payload_attach_link", "roll_link_2");
  payload_object_id_ = this->declare_parameter<std::string>("payload_object_id", "mine_cube");
  mine_joint_name_ = this->declare_parameter<std::string>("mine_joint_name", "mine_joint");
  updated_urdf_output_path_ =
    this->declare_parameter<std::string>("updated_urdf_output_path", "");
  updated_urdf_topic_ = this->declare_parameter<std::string>("updated_urdf_topic", "robot_description");
  replan_position_threshold_m_ =
    this->declare_parameter<double>("replan_position_threshold_m", 0.01);
  replan_angle_threshold_rad_ =
    this->declare_parameter<double>("replan_angle_threshold_rad", 0.05);

  std::string default_urdf_path;
  try {
    default_urdf_path =
      ament_index_cpp::get_package_share_directory("robotic_arm") + "/urdf/robotic_arm.urdf";
  } catch (const std::exception& e) {
    RCLCPP_WARN(this->get_logger(), "Failed to resolve robotic_arm share dir: %s", e.what());
  }
  urdf_path_ = this->declare_parameter<std::string>("urdf_path", default_urdf_path);

  if (update_urdf_on_payload_change_) {
    loadBaseUrdf();
  }

  rclcpp::QoS qos(30);
  rclcpp::QoS latched_qos(1);
  latched_qos.transient_local();

  // MoveGroupInterface requires a node spun by an active executor for action/service callbacks.
  move_group_node_ = std::make_shared<rclcpp::Node>(
    "rm_eng_move_group_client",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  move_group_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  move_group_executor_->add_node(move_group_node_);
  move_group_spinner_thread_ = std::thread([this]() {
    move_group_executor_->spin();
  });

  move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
    move_group_node_, planning_group_);

  updated_urdf_publisher_ =
    this->create_publisher<std_msgs::msg::String>(updated_urdf_topic_, latched_qos);

  goal_joint_state_subscriber_ = this->create_subscription<PoseStamped>(
    "goal_state", qos,
    std::bind(&RMEngAutoControl::goalStateCallback, this, std::placeholders::_1));

  slot_pose_subscriber_ = this->create_subscription<msg_interfaces::msg::SlotState>(
    "slot_state", qos,
    [this](const msg_interfaces::msg::SlotState::SharedPtr msg) {
      if (msg->slot_stabled) {
        last_pose_ = msg->pose;
        publish_slot(*msg);
      }
    });

  if (enable_payload_tracking_) {
    payload_state_subscriber_ = this->create_subscription<msg_interfaces::msg::PayloadState>(
      payload_topic_, qos,
      std::bind(&RMEngAutoControl::payloadStateCallback, this, std::placeholders::_1));
  }

  planning_scene_diff_publisher_ =
    this->create_publisher<moveit_msgs::msg::PlanningScene>("planning_scene", 1);

  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::duration<double>(std::max(0.0, planning_scene_wait_timeout_sec_));
  while (rclcpp::ok() && planning_scene_diff_publisher_->get_subscription_count() < 1) {
    if (std::chrono::steady_clock::now() >= deadline) {
      RCLCPP_WARN(
        this->get_logger(),
        "Timed out after %.1fs waiting for planning_scene subscriber; continuing",
        planning_scene_wait_timeout_sec_);
      break;
    }
    RCLCPP_INFO(this->get_logger(), "Waiting for planning_scene subscriber...");
    rclcpp::sleep_for(std::chrono::milliseconds(500));
  }

  RCLCPP_INFO(
    this->get_logger(),
    "RMEngAutoControl ready (execute_trajectory=%s, publish_default_slot=%s, payload_tracking=%s, update_urdf=%s)",
    execute_trajectory_ ? "true" : "false",
    publish_default_slot_ ? "true" : "false",
    enable_payload_tracking_ ? "true" : "false",
    update_urdf_on_payload_change_ ? "true" : "false");

  if (publish_default_slot_) {
    publish_slot();
  }
}

RMEngAutoControl::~RMEngAutoControl()
{
  move_group_.reset();
  if (move_group_executor_) {
    move_group_executor_->cancel();
  }
  if (move_group_spinner_thread_.joinable()) {
    move_group_spinner_thread_.join();
  }
  if (move_group_executor_ && move_group_node_) {
    move_group_executor_->remove_node(move_group_node_);
  }
}

void RMEngAutoControl::loadBaseUrdf()
{
  if (urdf_path_.empty()) {
    RCLCPP_WARN(this->get_logger(), "urdf_path is empty; runtime URDF publishing disabled");
    return;
  }
  std::ifstream ifs(urdf_path_);
  if (!ifs.is_open()) {
    RCLCPP_WARN(
      this->get_logger(), "Could not open base URDF '%s'; runtime URDF publishing disabled",
      urdf_path_.c_str());
    return;
  }
  std::ostringstream oss;
  oss << ifs.rdbuf();
  base_urdf_xml_ = oss.str();
  RCLCPP_INFO(this->get_logger(), "Loaded base URDF from '%s'", urdf_path_.c_str());
}

void RMEngAutoControl::applyPayloadToPlanningScene(
  bool attached,
  const std::string& object_id,
  const std::string& attach_link,
  double side_length,
  const slot_geometry::Pose3D& pose_in_link)
{
  moveit_msgs::msg::PlanningScene planning_scene;
  planning_scene.is_diff = true;
  planning_scene.robot_state.is_diff = true;

  moveit_msgs::msg::AttachedCollisionObject attached_object;
  attached_object.link_name = attach_link;
  attached_object.object.header.frame_id = attach_link;
  attached_object.object.id = object_id;

  if (attached) {
    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = shape_msgs::msg::SolidPrimitive::BOX;
    primitive.dimensions = {side_length, side_length, side_length};

    geometry_msgs::msg::Pose pose;
    pose.position.x = pose_in_link.x;
    pose.position.y = pose_in_link.y;
    pose.position.z = pose_in_link.z;
    pose.orientation.x = pose_in_link.orientation.x;
    pose.orientation.y = pose_in_link.orientation.y;
    pose.orientation.z = pose_in_link.orientation.z;
    pose.orientation.w = pose_in_link.orientation.w;

    attached_object.object.primitives.push_back(primitive);
    attached_object.object.primitive_poses.push_back(pose);
    attached_object.object.operation = attached_object.object.ADD;
    attached_object.touch_links = {attach_link, end_effector_link_};
    planning_scene.robot_state.attached_collision_objects.push_back(attached_object);
  } else {
    attached_object.object.operation = attached_object.object.REMOVE;
    planning_scene.robot_state.attached_collision_objects.push_back(attached_object);

    moveit_msgs::msg::CollisionObject remove_world;
    remove_world.id = object_id;
    remove_world.header.frame_id = attach_link;
    remove_world.operation = remove_world.REMOVE;
    planning_scene.world.collision_objects.push_back(remove_world);
  }

  planning_scene_diff_publisher_->publish(planning_scene);
}

void RMEngAutoControl::updateAndPublishUrdf(
  bool attached,
  const slot_geometry::Pose3D& pose_in_link)
{
  if (!update_urdf_on_payload_change_ || base_urdf_xml_.empty()) {
    return;
  }

  double x = 0.0, y = 0.0, z = 0.08895;
  double roll = 0.0, pitch = 0.0, yaw = 0.0;
  if (attached) {
    x = pose_in_link.x;
    y = pose_in_link.y;
    z = pose_in_link.z;
    const auto rpy = payload_geometry::quaternionToRpy(pose_in_link.orientation);
    roll = rpy[0];
    pitch = rpy[1];
    yaw = rpy[2];
  }

  std::string updated_xml;
  std::string err;
  if (!urdf_updater::updateMineJointOriginInUrdf(
        base_urdf_xml_, mine_joint_name_, x, y, z, roll, pitch, yaw, updated_xml, &err))
  {
    RCLCPP_WARN(
      this->get_logger(), "Failed to update URDF joint '%s': %s",
      mine_joint_name_.c_str(), err.c_str());
    return;
  }

  std_msgs::msg::String urdf_msg;
  urdf_msg.data = updated_xml;
  updated_urdf_publisher_->publish(urdf_msg);

  if (!updated_urdf_output_path_.empty()) {
    std::ofstream ofs(updated_urdf_output_path_);
    if (ofs.is_open()) {
      ofs << updated_xml;
      RCLCPP_INFO(
        this->get_logger(), "Wrote updated URDF to '%s'", updated_urdf_output_path_.c_str());
    } else {
      RCLCPP_WARN(
        this->get_logger(), "Failed to write updated URDF to '%s'",
        updated_urdf_output_path_.c_str());
    }
  }
}

void RMEngAutoControl::payloadStateCallback(
  const msg_interfaces::msg::PayloadState::SharedPtr msg)
{
  const std::string object_id = msg->object_id.empty() ? payload_object_id_ : msg->object_id;
  const std::string attach_link = msg->attach_link.empty() ? payload_attach_link_ : msg->attach_link;

  slot_geometry::Pose3D incoming{
    msg->pose_in_link.position.x,
    msg->pose_in_link.position.y,
    msg->pose_in_link.position.z,
    {
      msg->pose_in_link.orientation.x,
      msg->pose_in_link.orientation.y,
      msg->pose_in_link.orientation.z,
      msg->pose_in_link.orientation.w,
    }
  };

  if (msg->attached) {
    if (!std::isfinite(msg->side_length) || msg->side_length <= 0.0) {
      RCLCPP_WARN(this->get_logger(), "Ignoring PayloadState with invalid side_length=%f", msg->side_length);
      return;
    }
    if (!slot_geometry::isFinitePose(incoming)) {
      RCLCPP_WARN(this->get_logger(), "Ignoring PayloadState with non-finite pose values");
      return;
    }
    incoming.orientation = slot_geometry::normalizeQuaternion(
      incoming.orientation.x, incoming.orientation.y, incoming.orientation.z, incoming.orientation.w);
  }

  const bool replan = payload_geometry::shouldTriggerPayloadReplan(
    payload_attached_, current_payload_pose_,
    msg->attached, incoming,
    replan_position_threshold_m_, replan_angle_threshold_rad_);

  payload_attached_ = msg->attached;
  current_payload_pose_ = msg->attached ? incoming : slot_geometry::Pose3D{};
  if (!attach_link.empty()) {
    payload_attach_link_ = attach_link;
  }

  applyPayloadToPlanningScene(msg->attached, object_id, attach_link, msg->side_length, current_payload_pose_);
  updateAndPublishUrdf(msg->attached, current_payload_pose_);

  if (replan && auto_replan_on_payload_change_ && has_last_goal_) {
    RCLCPP_INFO(
      this->get_logger(),
      "Payload state changed (attached=%s); triggering online replanning",
      msg->attached ? "true" : "false");
    planForGoal(last_target_pose_);
  }
}

void RMEngAutoControl::planForGoal(const geometry_msgs::msg::Pose& target_pose)
{
  geometry_msgs::msg::Pose ee_target = target_pose;
  std::string active_link = end_effector_link_;

  if (payload_attached_) {
    const slot_geometry::Pose3D mine_target{
      target_pose.position.x,
      target_pose.position.y,
      target_pose.position.z,
      {
        target_pose.orientation.x,
        target_pose.orientation.y,
        target_pose.orientation.z,
        target_pose.orientation.w,
      }
    };
    const auto compensated = payload_geometry::computeCompensatedEeTarget(
      mine_target, current_payload_pose_);
    ee_target.position.x = compensated.x;
    ee_target.position.y = compensated.y;
    ee_target.position.z = compensated.z;
    ee_target.orientation.x = compensated.orientation.x;
    ee_target.orientation.y = compensated.orientation.y;
    ee_target.orientation.z = compensated.orientation.z;
    ee_target.orientation.w = compensated.orientation.w;
    active_link = payload_attach_link_;
  }

  move_group_->setPoseTarget(ee_target, active_link);
  move_group_->setPlanningPipelineId(planning_pipeline_);
  move_group_->setPlannerId(planner_id_);

  moveit::planning_interface::MoveGroupInterface::Plan plan;
  const bool plan_ok = static_cast<bool>(move_group_->plan(plan));
  if (!plan_ok) {
    RCLCPP_ERROR(this->get_logger(), "Motion planning failed (target link: %s)!", active_link.c_str());
    return;
  }

  if (!execute_trajectory_) {
    RCLCPP_INFO(
      this->get_logger(),
      "Motion planning succeeded (target link: %s); skipping execution because execute_trajectory=false",
      active_link.c_str());
    return;
  }

  const auto exec_code = move_group_->asyncExecute(plan);
  if (exec_code == moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_INFO(this->get_logger(), "Motion planning succeeded; async execution started");
  } else {
    RCLCPP_ERROR(
      this->get_logger(),
      "Motion planning succeeded, but asyncExecute failed (MoveItErrorCode=%d)",
      exec_code.val);
  }
}

void RMEngAutoControl::publish_main_resource_island()
{
  moveit_msgs::msg::PlanningScene planning_scene;
  SlotObstacle slot("base_link");
  geometry_msgs::msg::Pose pose;
  pose.position.x = 1.0;
  pose.position.y = -0.035;
  pose.position.z = 0.2845;
  pose.orientation.w = 1.0;
  auto main_resource_island_objects = slot.generateMainResourceIslandCollisionObjects(pose);
  planning_scene.world.collision_objects.insert(
    planning_scene.world.collision_objects.end(),
    main_resource_island_objects.begin(),
    main_resource_island_objects.end());
  planning_scene.is_diff = true;
  planning_scene_diff_publisher_->publish(planning_scene);
}

void RMEngAutoControl::publish_slot(const msg_interfaces::msg::SlotState& slot_state)
{
  const slot_geometry::Pose3D incoming{
    slot_state.pose.pose.position.x,
    slot_state.pose.pose.position.y,
    slot_state.pose.pose.position.z,
    {
      slot_state.pose.pose.orientation.x,
      slot_state.pose.pose.orientation.y,
      slot_state.pose.pose.orientation.z,
      slot_state.pose.pose.orientation.w,
    }
  };
  if (!slot_geometry::isFinitePose(incoming)) {
    RCLCPP_WARN(this->get_logger(), "Ignoring slot_state with non-finite pose values");
    return;
  }

  const auto q = slot_geometry::normalizeQuaternion(
    incoming.orientation.x, incoming.orientation.y, incoming.orientation.z, incoming.orientation.w);
  geometry_msgs::msg::Pose slot_pose;
  slot_pose.position = slot_state.pose.pose.position;
  slot_pose.orientation.x = q.x;
  slot_pose.orientation.y = q.y;
  slot_pose.orientation.z = q.z;
  slot_pose.orientation.w = q.w;

  moveit_msgs::msg::PlanningScene planning_scene;
  SlotObstacle slot("base_link");
  auto slot_objects = slot.generateSlotCollisionObjects(slot_pose);
  planning_scene.world.collision_objects.insert(
    planning_scene.world.collision_objects.end(), slot_objects.begin(), slot_objects.end());
  planning_scene.is_diff = true;
  planning_scene_diff_publisher_->publish(planning_scene);
}

void RMEngAutoControl::publish_slot()
{
  moveit_msgs::msg::PlanningScene planning_scene;
  SlotObstacle slot("base_link");
  geometry_msgs::msg::Pose slot_pose;
  slot_pose.position.x = 0.43;
  slot_pose.position.y = -0.35;
  slot_pose.position.z = 0.6;
  const auto q = slot_geometry::normalizeQuaternion(0.018158, 0.099788, 0.17786, 0.97881);
  slot_pose.orientation.x = q.x;
  slot_pose.orientation.y = q.y;
  slot_pose.orientation.z = q.z;
  slot_pose.orientation.w = q.w;

  auto slot_objects = slot.generateSlotCollisionObjects(slot_pose);
  planning_scene.world.collision_objects.insert(
    planning_scene.world.collision_objects.end(), slot_objects.begin(), slot_objects.end());
  planning_scene.is_diff = true;
  planning_scene_diff_publisher_->publish(planning_scene);
}

void RMEngAutoControl::publish_mine()
{
  slot_geometry::Pose3D default_pose{0.0, -0.16, 0.0, {0.0, 0.0, 0.0, 1.0}};
  applyPayloadToPlanningScene(true, "box", payload_attach_link_, 0.224, default_pose);
}

void RMEngAutoControl::goalStateCallback(const PoseStamped::SharedPtr msg)
{
  const slot_geometry::Pose3D incoming{
    msg->pose.position.x,
    msg->pose.position.y,
    msg->pose.position.z,
    {
      msg->pose.orientation.x,
      msg->pose.orientation.y,
      msg->pose.orientation.z,
      msg->pose.orientation.w,
    }
  };
  if (!slot_geometry::isFinitePose(incoming)) {
    RCLCPP_ERROR(this->get_logger(), "Rejecting goal_state with non-finite pose values");
    return;
  }

  const auto q = slot_geometry::normalizeQuaternion(
    incoming.orientation.x, incoming.orientation.y, incoming.orientation.z, incoming.orientation.w);
  geometry_msgs::msg::Pose target_pose;
  target_pose.position = msg->pose.position;
  target_pose.orientation.x = q.x;
  target_pose.orientation.y = q.y;
  target_pose.orientation.z = q.z;
  target_pose.orientation.w = q.w;

  last_target_pose_ = target_pose;
  has_last_goal_ = true;
  planForGoal(target_pose);
}

shape_msgs::msg::Mesh RMEngAutoControl::assimpToShapeMsgMesh(const aiMesh* mesh)
{
  shape_msgs::msg::Mesh shape_mesh;
  for (unsigned int i = 0; i < mesh->mNumVertices; ++i) {
    geometry_msgs::msg::Point p;
    p.x = mesh->mVertices[i].x;
    p.y = mesh->mVertices[i].y;
    p.z = mesh->mVertices[i].z;
    shape_mesh.vertices.push_back(p);
  }
  for (unsigned int i = 0; i < mesh->mNumFaces; ++i) {
    const aiFace& face = mesh->mFaces[i];
    if (face.mNumIndices != 3) {
      continue;
    }
    shape_msgs::msg::MeshTriangle triangle;
    triangle.vertex_indices[0] = face.mIndices[0];
    triangle.vertex_indices[1] = face.mIndices[1];
    triangle.vertex_indices[2] = face.mIndices[2];
    shape_mesh.triangles.push_back(triangle);
  }
  return shape_mesh;
}

shape_msgs::msg::Mesh RMEngAutoControl::loadSTLAsShapeMsgMesh(const std::string& file_path)
{
  Assimp::Importer importer;
  const aiScene* scene = importer.ReadFile(file_path, aiProcess_Triangulate);
  if (!scene || !scene->HasMeshes()) {
    throw std::runtime_error(
      "Failed to load STL file: " + file_path + ", error: " + importer.GetErrorString());
  }
  return assimpToShapeMsgMesh(scene->mMeshes[0]);
}

void RMEngAutoControl::main_resource_island_action()
{
  std::this_thread::sleep_for(std::chrono::seconds(1));
  publish_main_resource_island();
  geometry_msgs::msg::Pose phase_1_pose;
  phase_1_pose.position.x = 0.65;
  phase_1_pose.position.y = -0.035;
  phase_1_pose.position.z = 0.21;
  tf2::Quaternion q;
  q.setRPY(-M_PI, 0, -M_PI / 2);
  phase_1_pose.orientation.x = q.x();
  phase_1_pose.orientation.y = q.y();
  phase_1_pose.orientation.z = q.z();
  phase_1_pose.orientation.w = q.w();
  move_group_->setGoalPositionTolerance(0.01);
  move_group_->setGoalOrientationTolerance(0.002);
  move_group_->setPoseTarget(phase_1_pose, "roll_link_2");

  moveit::planning_interface::MoveGroupInterface::Plan plan;
  if (!static_cast<bool>(move_group_->plan(plan))) {
    RCLCPP_ERROR(this->get_logger(), "Plan_1 failed!");
    return;
  }
  if (!execute_trajectory_) {
    RCLCPP_INFO(this->get_logger(), "Plan_1 succeeded; skipping execution (execute_trajectory=false)");
    return;
  }
  const auto exec_code = move_group_->asyncExecute(plan);
  if (exec_code == moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_INFO(this->get_logger(), "Plan_1 succeeded; async execution started");
  } else {
    RCLCPP_ERROR(this->get_logger(), "Plan_1 asyncExecute failed (code=%d)", exec_code.val);
  }
}

RCLCPP_COMPONENTS_REGISTER_NODE(RMEngAutoControl)
