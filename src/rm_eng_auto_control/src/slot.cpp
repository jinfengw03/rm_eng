#include "rm_eng_auto_control/slot.hpp"
#include "rm_eng_auto_control/slot_geometry.hpp"

SlotObstacle::SlotObstacle(const std::string& frame_id) : frame_id_(frame_id) {
  initializeComponents();
}

std::vector<moveit_msgs::msg::CollisionObject>
SlotObstacle::generateMainResourceIslandCollisionObjects(const geometry_msgs::msg::Pose& center_pose) {
  std::vector<moveit_msgs::msg::CollisionObject> objects;
  objects.push_back(createComponent(main_resource_island_top, center_pose, 0.0, 0.0, 0.130));
  objects.push_back(createComponent(main_resource_island_left, center_pose, 0.0, -0.119, 0.0));
  objects.push_back(createComponent(main_resource_island_right, center_pose, 0.0, 0.119, 0.0));
  objects.push_back(createComponent(main_resource_island_bottom, center_pose, 0.0, 0.0, -0.130));
  return objects;
}

std::vector<moveit_msgs::msg::CollisionObject>
SlotObstacle::generateSlotCollisionObjects(const geometry_msgs::msg::Pose& center_pose) {
  std::vector<moveit_msgs::msg::CollisionObject> objects;
  objects.push_back(createComponent(bottom_, center_pose, 0.0, 0.0, -0.132));
  objects.push_back(createComponent(left_wall_, center_pose, 0.0, -0.132, 0.0));
  objects.push_back(createComponent(right_wall_, center_pose, 0.0, 0.132, 0.0));
  objects.push_back(createComponent(ceiling_, center_pose, 0.0, 0.0, 0.132));
  objects.push_back(createComponent(back_wall_, center_pose, 0.106, 0.0, 0.0));
  return objects;
}

geometry_msgs::msg::Pose SlotObstacle::calculateTransformedPose(
  const geometry_msgs::msg::Pose& center_pose,
  double offset_x,
  double offset_y,
  double offset_z)
{
  const slot_geometry::Pose3D center{
    center_pose.position.x,
    center_pose.position.y,
    center_pose.position.z,
    {
      center_pose.orientation.x,
      center_pose.orientation.y,
      center_pose.orientation.z,
      center_pose.orientation.w,
    }
  };

  const slot_geometry::Pose3D result =
    slot_geometry::transformLocalOffset(center, offset_x, offset_y, offset_z);

  geometry_msgs::msg::Pose transformed_pose;
  transformed_pose.position.x = result.x;
  transformed_pose.position.y = result.y;
  transformed_pose.position.z = result.z;
  transformed_pose.orientation.x = result.orientation.x;
  transformed_pose.orientation.y = result.orientation.y;
  transformed_pose.orientation.z = result.orientation.z;
  transformed_pose.orientation.w = result.orientation.w;
  return transformed_pose;
}

moveit_msgs::msg::CollisionObject SlotObstacle::createComponent(
  const moveit_msgs::msg::CollisionObject& template_object,
  const geometry_msgs::msg::Pose& center_pose,
  double offset_x,
  double offset_y,
  double offset_z)
{
  moveit_msgs::msg::CollisionObject component = template_object;
  geometry_msgs::msg::Pose relative_pose =
    calculateTransformedPose(center_pose, offset_x, offset_y, offset_z);
  component.primitive_poses.clear();
  component.primitive_poses.push_back(relative_pose);
  component.operation = moveit_msgs::msg::CollisionObject::ADD;
  return component;
}

void SlotObstacle::initializeComponent(
  moveit_msgs::msg::CollisionObject& component,
  const std::string& id,
  const std::vector<double>& dimensions)
{
  component.id = id;
  component.header.frame_id = frame_id_;
  component.primitives.resize(1);
  component.primitives[0].type = shape_msgs::msg::SolidPrimitive::BOX;
  component.primitives[0].dimensions.resize(3);
  component.primitives[0].dimensions[0] = dimensions[0];
  component.primitives[0].dimensions[1] = dimensions[1];
  component.primitives[0].dimensions[2] = dimensions[2];
}

void SlotObstacle::initializeComponents() {
  initializeComponent(bottom_, "slot_bottom", {0.288, 0.288, 0.024});
  initializeComponent(ceiling_, "slot_ceiling", {0.288, 0.288, 0.024});
  initializeComponent(left_wall_, "slot_left_wall", {0.288, 0.024, 0.240});
  initializeComponent(right_wall_, "slot_right_wall", {0.288, 0.024, 0.240});
  initializeComponent(back_wall_, "slot_back_wall", {0.076, 0.288, 0.240});
  initializeComponent(main_resource_island_top, "main_resource_island_top", {0.800, 0.218, 0.02});
  initializeComponent(main_resource_island_left, "main_resource_island_left", {0.800, 0.020, 0.259});
  initializeComponent(main_resource_island_right, "main_resource_island_right", {0.800, 0.020, 0.259});
  initializeComponent(main_resource_island_bottom, "main_resource_island_bottom", {1.200, 0.218, 0.02});
}
