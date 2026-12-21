#ifndef RM_ENG_ACTION_SERVER_TRAJECTORY_UTILS_HPP
#define RM_ENG_ACTION_SERVER_TRAJECTORY_UTILS_HPP

#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace action_server_utils {

inline constexpr std::array<const char*, 6> kCanonicalJointNames = {
  "yaw_joint_1",
  "pitch_joint_1",
  "pitch_joint_2",
  "roll_joint_1",
  "pitch_joint_3",
  "roll_joint_2",
};

inline bool buildJointIndexMap(
  const std::vector<std::string>& traj_joint_names,
  const std::vector<std::string>& canonical_names,
  std::vector<std::size_t>& out_map,
  std::string* err_msg = nullptr)
{
  out_map.clear();
  if (traj_joint_names.empty()) {
    if (err_msg) {
      *err_msg = "Trajectory joint_names is empty";
    }
    return false;
  }

  std::unordered_map<std::string, std::size_t> canonical_index;
  canonical_index.reserve(canonical_names.size());
  for (std::size_t i = 0; i < canonical_names.size(); ++i) {
    canonical_index.emplace(canonical_names[i], i);
  }

  std::unordered_set<std::string> seen;
  seen.reserve(traj_joint_names.size());
  out_map.reserve(traj_joint_names.size());

  for (const auto& name : traj_joint_names) {
    if (!seen.insert(name).second) {
      if (err_msg) {
        *err_msg = "Duplicate joint name in trajectory: '" + name + "'";
      }
      out_map.clear();
      return false;
    }
    const auto it = canonical_index.find(name);
    if (it == canonical_index.end()) {
      if (err_msg) {
        *err_msg = "Unknown joint name in trajectory: '" + name + "'";
      }
      out_map.clear();
      return false;
    }
    out_map.push_back(it->second);
  }

  return true;
}

inline bool validateTrajectory(
  const std::vector<std::string>& traj_joint_names,
  const std::vector<std::size_t>& point_position_sizes,
  const std::vector<std::string>& canonical_names,
  std::vector<std::size_t>& out_map,
  std::string* err_msg = nullptr)
{
  if (!buildJointIndexMap(traj_joint_names, canonical_names, out_map, err_msg)) {
    return false;
  }
  if (point_position_sizes.empty()) {
    if (err_msg) {
      *err_msg = "Trajectory contains no waypoints";
    }
    return false;
  }
  for (std::size_t i = 0; i < point_position_sizes.size(); ++i) {
    if (point_position_sizes[i] != traj_joint_names.size()) {
      if (err_msg) {
        *err_msg = "Waypoint " + std::to_string(i) + " position size (" +
                   std::to_string(point_position_sizes[i]) +
                   ") does not match joint_names size (" +
                   std::to_string(traj_joint_names.size()) + ")";
      }
      return false;
    }
  }
  return true;
}

inline bool applyWaypointToJointState(
  const std::vector<double>& waypoint_positions,
  const std::vector<std::size_t>& joint_map,
  std::vector<double>& joint_state,
  std::string* err_msg = nullptr)
{
  if (waypoint_positions.size() != joint_map.size()) {
    if (err_msg) {
      *err_msg = "Waypoint position count does not match joint index map";
    }
    return false;
  }
  for (std::size_t i = 0; i < joint_map.size(); ++i) {
    if (!std::isfinite(waypoint_positions[i])) {
      if (err_msg) {
        *err_msg = "Non-finite waypoint position at index " + std::to_string(i);
      }
      return false;
    }
    if (joint_map[i] >= joint_state.size()) {
      if (err_msg) {
        *err_msg = "Mapped joint index out of bounds";
      }
      return false;
    }
  }
  for (std::size_t i = 0; i < joint_map.size(); ++i) {
    joint_state[joint_map[i]] = waypoint_positions[i];
  }
  return true;
}

inline int64_t computeSegmentSleepNs(
  int32_t prev_sec,
  uint32_t prev_nanosec,
  int32_t curr_sec,
  uint32_t curr_nanosec,
  double time_scale)
{
  if (!std::isfinite(time_scale) || time_scale <= 0.0) {
    return 0;
  }
  constexpr int64_t kNsPerSec = 1'000'000'000LL;
  const int64_t prev_ns = static_cast<int64_t>(prev_sec) * kNsPerSec +
                          static_cast<int64_t>(prev_nanosec);
  const int64_t curr_ns = static_cast<int64_t>(curr_sec) * kNsPerSec +
                          static_cast<int64_t>(curr_nanosec);
  const int64_t delta_ns = curr_ns - prev_ns;
  if (delta_ns <= 0) {
    return 0;
  }
  return static_cast<int64_t>(std::llround(static_cast<double>(delta_ns) * time_scale));
}

}  // namespace action_server_utils

#endif  // RM_ENG_ACTION_SERVER_TRAJECTORY_UTILS_HPP
