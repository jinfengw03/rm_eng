#ifndef RM_ENG_AUTO_CONTROL_PAYLOAD_GEOMETRY_HPP
#define RM_ENG_AUTO_CONTROL_PAYLOAD_GEOMETRY_HPP

#include "rm_eng_auto_control/slot_geometry.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace payload_geometry {

using slot_geometry::Pose3D;
using slot_geometry::Quaternion;
using slot_geometry::normalizeQuaternion;
using slot_geometry::rotateVector;

inline Quaternion conjugateQuaternion(const Quaternion& q_in) {
  const Quaternion q = normalizeQuaternion(q_in.x, q_in.y, q_in.z, q_in.w);
  return Quaternion{-q.x, -q.y, -q.z, q.w};
}

inline Quaternion multiplyQuaternion(const Quaternion& a_in, const Quaternion& b_in) {
  const Quaternion a = normalizeQuaternion(a_in.x, a_in.y, a_in.z, a_in.w);
  const Quaternion b = normalizeQuaternion(b_in.x, b_in.y, b_in.z, b_in.w);
  return normalizeQuaternion(
    a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z);
}

inline Pose3D composePose(const Pose3D& a, const Pose3D& b) {
  const auto rb = rotateVector(a.orientation, b.x, b.y, b.z);
  return Pose3D{
    a.x + rb[0],
    a.y + rb[1],
    a.z + rb[2],
    multiplyQuaternion(a.orientation, b.orientation),
  };
}

inline Pose3D invertPose(const Pose3D& p) {
  const Quaternion q_inv = conjugateQuaternion(p.orientation);
  const auto neg_rot_t = rotateVector(q_inv, -p.x, -p.y, -p.z);
  return Pose3D{neg_rot_t[0], neg_rot_t[1], neg_rot_t[2], q_inv};
}

inline Pose3D computeCompensatedEeTarget(
  const Pose3D& mine_target_in_base,
  const Pose3D& mine_in_ee)
{
  // T_base_ee* = T_base_mine* * (T_ee_mine)^-1
  return composePose(mine_target_in_base, invertPose(mine_in_ee));
}

inline double quaternionAngleRad(const Quaternion& a_in, const Quaternion& b_in) {
  const Quaternion a = normalizeQuaternion(a_in.x, a_in.y, a_in.z, a_in.w);
  const Quaternion b = normalizeQuaternion(b_in.x, b_in.y, b_in.z, b_in.w);
  const double dot = std::clamp(
    std::abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w), 0.0, 1.0);
  return 2.0 * std::acos(dot);
}

inline std::array<double, 3> quaternionToRpy(const Quaternion& q_in) {
  const Quaternion q = normalizeQuaternion(q_in.x, q_in.y, q_in.z, q_in.w);
  const double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
  const double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
  const double roll = std::atan2(sinr_cosp, cosr_cosp);

  const double sinp = 2.0 * (q.w * q.y - q.z * q.x);
  constexpr double kHalfPi = 1.57079632679489661923;
  const double pitch = (std::abs(sinp) >= 1.0)
    ? std::copysign(kHalfPi, sinp)
    : std::asin(sinp);

  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  const double yaw = std::atan2(siny_cosp, cosy_cosp);
  return {roll, pitch, yaw};
}

inline bool shouldTriggerPayloadReplan(
  bool prev_attached,
  const Pose3D& prev_pose,
  bool new_attached,
  const Pose3D& new_pose,
  double pos_thresh_m,
  double angle_thresh_rad)
{
  if (prev_attached != new_attached) {
    return true;
  }
  if (!new_attached) {
    return false;
  }
  const double dx = new_pose.x - prev_pose.x;
  const double dy = new_pose.y - prev_pose.y;
  const double dz = new_pose.z - prev_pose.z;
  const double pos_diff = std::sqrt(dx * dx + dy * dy + dz * dz);
  const double angle_diff = quaternionAngleRad(prev_pose.orientation, new_pose.orientation);
  return (pos_diff > pos_thresh_m) || (angle_diff > angle_thresh_rad);
}

}  // namespace payload_geometry

#endif  // RM_ENG_AUTO_CONTROL_PAYLOAD_GEOMETRY_HPP
