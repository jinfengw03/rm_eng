#include "rm_eng_auto_control/payload_geometry.hpp"
#include "rm_eng_auto_control/urdf_updater.hpp"

#include <cassert>
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

namespace {
bool near(double a, double b, double tol = 1e-6) {
  return std::abs(a - b) <= tol;
}
}  // namespace

int main() {
  using payload_geometry::Pose3D;
  using payload_geometry::Quaternion;
  using payload_geometry::composePose;
  using payload_geometry::computeCompensatedEeTarget;
  using payload_geometry::invertPose;
  using payload_geometry::quaternionToRpy;
  using payload_geometry::shouldTriggerPayloadReplan;

  constexpr double kHalfSqrt2 = 0.7071067811865475244;

  // 1. Offset-compensated EE target round-trip: T_base_ee* * T_ee_mine == T_base_mine*
  const Pose3D mine_target_in_base{0.65, -0.25, 0.42, {0.0, 0.0, kHalfSqrt2, kHalfSqrt2}};
  const Pose3D mine_in_ee{0.035, -0.020, 0.112, {0.0, 0.0, 0.0871557, 0.9961947}};  // ~10 deg yaw offset

  const Pose3D ee_target = computeCompensatedEeTarget(mine_target_in_base, mine_in_ee);
  const Pose3D reconstructed_mine = composePose(ee_target, mine_in_ee);
  assert(near(reconstructed_mine.x, mine_target_in_base.x));
  assert(near(reconstructed_mine.y, mine_target_in_base.y));
  assert(near(reconstructed_mine.z, mine_target_in_base.z));
  assert(near(payload_geometry::quaternionAngleRad(
    reconstructed_mine.orientation, mine_target_in_base.orientation), 0.0, 1e-5));

  // 2. Inverse identity check
  const Pose3D id = composePose(mine_in_ee, invertPose(mine_in_ee));
  assert(near(id.x, 0.0) && near(id.y, 0.0) && near(id.z, 0.0));
  assert(near(id.orientation.w, 1.0));

  // 3. Replan trigger rules
  const Pose3D base_p{0.0, 0.0, 0.112, {0.0, 0.0, 0.0, 1.0}};
  assert(shouldTriggerPayloadReplan(false, base_p, true, base_p, 0.01, 0.05));
  assert(shouldTriggerPayloadReplan(true, base_p, false, base_p, 0.01, 0.05));
  assert(!shouldTriggerPayloadReplan(false, base_p, false, base_p, 0.01, 0.05));
  assert(!shouldTriggerPayloadReplan(true, base_p, true, {0.005, 0.0, 0.112, {0, 0, 0, 1}}, 0.01, 0.05));
  assert(shouldTriggerPayloadReplan(true, base_p, true, {0.025, 0.0, 0.112, {0, 0, 0, 1}}, 0.01, 0.05));
  assert(shouldTriggerPayloadReplan(
    true, base_p, true, {0.0, 0.0, 0.112, {0, 0, 0.0871557, 0.9961947}}, 0.01, 0.05));

  // 4. Quaternion -> RPY check (90 deg yaw)
  const auto rpy = quaternionToRpy(Quaternion{0.0, 0.0, kHalfSqrt2, kHalfSqrt2});
  assert(near(rpy[0], 0.0) && near(rpy[1], 0.0) && near(rpy[2], 1.5707963267948966, 1e-5));

  // 5. Real robotic_arm.urdf mine_joint origin update (C++ urdf_updater)
  std::ifstream ifs("src/robotic_arm/urdf/robotic_arm.urdf");
  assert(ifs.is_open());
  std::ostringstream oss;
  oss << ifs.rdbuf();
  const std::string urdf_xml = oss.str();

  std::string updated_xml;
  std::string err;
  assert(urdf_updater::updateMineJointOriginInUrdf(
    urdf_xml, "mine_joint", 0.035, -0.020, 0.112, 0.0, 0.0, 0.174533, updated_xml, &err));
  assert(updated_xml.find("xyz=\"0.035000 -0.020000 0.112000\"") != std::string::npos);
  assert(updated_xml.find("rpy=\"0.000000 0.000000 0.174533\"") != std::string::npos);
  assert(updated_xml.find("name=\"yaw_joint_1\"") != std::string::npos);
  assert(!urdf_updater::updateMineJointOriginInUrdf(
    urdf_xml, "nonexistent_joint", 0, 0, 0, 0, 0, 0, updated_xml, &err));

  std::cout << "test_payload_geometry PASSED\n";
  return 0;
}
