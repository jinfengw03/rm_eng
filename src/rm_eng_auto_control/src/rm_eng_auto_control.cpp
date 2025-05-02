#include "rm_eng_auto_control/rm_eng_auto_control.hpp"

#include <rclcpp_components/register_node_macro.hpp>

#include <algorithm>
#include <chrono>
#include <stdexcept>

RMEngAutoControl::RMEngAutoControl(const rclcpp::NodeOptions& options)
: Node("rm_arm_auto_control", options)
{
  execute_trajectory_ = this->declare_parameter<bool>("execute_trajectory", false);
  publish_default_slot_ = this->declare_parameter<bool>("publish_default_slot", false);
  planning_group_ = this->declare_parameter<std::string>("planning_group", "robotic_arm");
  end_effector_link_ = this->declare_parameter<std::string>("end_effector_link", "mine_link");
  planning_pipeline_ = this->declare_parameter<std::string>("planning_pipeline", "ompl");
  planner_id_ = this->declare_parameter<std::string>("planner_id", "RRTstarkConfigDefault");
  planning_scene_wait_timeout_sec_ =
    this->declare_parameter<double>("planning_scene_wait_timeout_sec", 5.0);

  rclcpp::QoS qos(30);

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
    "RMEngAutoControl ready (execute_trajectory=%s, publish_default_slot=%s)",
    execute_trajectory_ ? "true" : "false",
    publish_default_slot_ ? "true" : "false");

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
  moveit_msgs::msg::AttachedCollisionObject attached_object;
  attached_object.link_name = "roll_link_2";
  attached_object.object.header.frame_id = "roll_link_2";
  attached_object.object.id = "box";

  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1.0;
  pose.position.x = 0.0;
  pose.position.y = -0.16;
  pose.position.z = 0.0;

  shape_msgs::msg::SolidPrimitive primitive;
  primitive.type = primitive.BOX;
  primitive.dimensions = {0.18, 0.18, 0.18};

  attached_object.object.primitives.push_back(primitive);
  attached_object.object.primitive_poses.push_back(pose);
  attached_object.object.operation = attached_object.object.ADD;
  attached_object.touch_links = std::vector<std::string>{"roll_link_2"};

  moveit_msgs::msg::PlanningScene planning_scene;
  planning_scene.robot_state.attached_collision_objects.push_back(attached_object);
  planning_scene.is_diff = true;
  planning_scene.robot_state.is_diff = true;
  planning_scene_diff_publisher_->publish(planning_scene);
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

  move_group_->setPoseTarget(target_pose, end_effector_link_);
  move_group_->setPlanningPipelineId(planning_pipeline_);
  move_group_->setPlannerId(planner_id_);

  moveit::planning_interface::MoveGroupInterface::Plan plan;
  const bool plan_ok = static_cast<bool>(move_group_->plan(plan));
  if (!plan_ok) {
    RCLCPP_ERROR(this->get_logger(), "Motion planning failed!");
    return;
  }

  if (!execute_trajectory_) {
    RCLCPP_INFO(
      this->get_logger(),
      "Motion planning succeeded; skipping execution because execute_trajectory=false");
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
