#include "rm_eng_action_server/trajectory_utils.hpp"

#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

int main() {
  using action_server_utils::applyWaypointToJointState;
  using action_server_utils::computeSegmentSleepNs;
  using action_server_utils::kCanonicalJointNames;
  using action_server_utils::validateTrajectory;

  const std::vector<std::string> canonical(
    kCanonicalJointNames.begin(), kCanonicalJointNames.end());

  // 1. Reordered 6-DOF trajectory maps to canonical indices accurately
  const std::vector<std::string> traj_names = {
    "pitch_joint_2", "yaw_joint_1", "roll_joint_2",
    "pitch_joint_1", "roll_joint_1", "pitch_joint_3",
  };
  std::vector<std::size_t> joint_map;
  std::string err;
  assert(validateTrajectory(traj_names, {6, 6}, canonical, joint_map, &err));

  std::vector<double> state = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  assert(applyWaypointToJointState({1.2, -0.3, 2.1, 0.4, -0.5, 0.6}, joint_map, state, &err));
  assert(std::abs(state[0] - (-0.3)) < 1e-12);  // yaw_joint_1
  assert(std::abs(state[1] - 0.4) < 1e-12);     // pitch_joint_1
  assert(std::abs(state[2] - 1.2) < 1e-12);     // pitch_joint_2
  assert(std::abs(state[3] - (-0.5)) < 1e-12);  // roll_joint_1
  assert(std::abs(state[4] - 0.6) < 1e-12);     // pitch_joint_3
  assert(std::abs(state[5] - 2.1) < 1e-12);     // roll_joint_2

  // 2. Reject empty, duplicate, unknown (e.g. legacy shift_joint), size mismatch, NaN
  assert(!validateTrajectory({}, {0}, canonical, joint_map, &err));
  assert(!validateTrajectory(traj_names, {}, canonical, joint_map, &err));
  assert(!validateTrajectory({"yaw_joint_1", "yaw_joint_1"}, {2}, canonical, joint_map, &err));
  assert(!validateTrajectory({"shift_joint"}, {1}, canonical, joint_map, &err));
  assert(!validateTrajectory(traj_names, {6, 5}, canonical, joint_map, &err));
  assert(validateTrajectory(traj_names, {6}, canonical, joint_map, &err));
  assert(!applyWaypointToJointState(
    {std::numeric_limits<double>::quiet_NaN(), 0, 0, 0, 0, 0}, joint_map, state, &err));

  // 3. Exact segment sleep calculation (no double counting of whole seconds)
  assert(computeSegmentSleepNs(1, 200'000'000, 2, 700'000'000, 1.0) == 1'500'000'000LL);
  assert(computeSegmentSleepNs(1, 200'000'000, 2, 700'000'000, 0.1) == 150'000'000LL);
  assert(computeSegmentSleepNs(3, 500'000'000, 3, 100'000'000, 1.0) == 0);
  assert(computeSegmentSleepNs(1, 0, 2, 0, 0.0) == 0);

  std::cout << "test_trajectory_utils PASSED\n";
  return 0;
}
