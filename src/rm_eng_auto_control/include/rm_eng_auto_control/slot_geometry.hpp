#ifndef RM_ENG_AUTO_CONTROL_SLOT_GEOMETRY_HPP
#define RM_ENG_AUTO_CONTROL_SLOT_GEOMETRY_HPP

#include <array>
#include <cmath>

namespace slot_geometry {

struct Quaternion {
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double w{1.0};
};

struct Pose3D {
  double x{0.0};
  double y{0.0};
  double z{0.0};
  Quaternion orientation{};
};

inline bool isFinitePose(const Pose3D& p) {
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
         std::isfinite(p.orientation.x) && std::isfinite(p.orientation.y) &&
         std::isfinite(p.orientation.z) && std::isfinite(p.orientation.w);
}

inline Quaternion normalizeQuaternion(double x, double y, double z, double w) {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(w)) {
    return Quaternion{0.0, 0.0, 0.0, 1.0};
  }
  const double norm = std::sqrt(x * x + y * y + z * z + w * w);
  if (norm < 1e-12) {
    return Quaternion{0.0, 0.0, 0.0, 1.0};
  }
  return Quaternion{x / norm, y / norm, z / norm, w / norm};
}

inline std::array<double, 3> rotateVector(
  const Quaternion& q_in,
  double vx,
  double vy,
  double vz)
{
  const Quaternion q = normalizeQuaternion(q_in.x, q_in.y, q_in.z, q_in.w);
  // Rodrigues / Hamilton vector rotation: v' = v + 2*w*(q_xyz x v) + 2*(q_xyz x (q_xyz x v))
  const double tx = 2.0 * (q.y * vz - q.z * vy);
  const double ty = 2.0 * (q.z * vx - q.x * vz);
  const double tz = 2.0 * (q.x * vy - q.y * vx);
  return {
    vx + q.w * tx + (q.y * tz - q.z * ty),
    vy + q.w * ty + (q.z * tx - q.x * tz),
    vz + q.w * tz + (q.x * ty - q.y * tx),
  };
}

inline Pose3D transformLocalOffset(
  const Pose3D& center,
  double offset_x,
  double offset_y,
  double offset_z)
{
  const Quaternion q = normalizeQuaternion(
    center.orientation.x, center.orientation.y, center.orientation.z, center.orientation.w);
  const auto global_offset = rotateVector(q, offset_x, offset_y, offset_z);
  return Pose3D{
    center.x + global_offset[0],
    center.y + global_offset[1],
    center.z + global_offset[2],
    q,
  };
}

}  // namespace slot_geometry

#endif  // RM_ENG_AUTO_CONTROL_SLOT_GEOMETRY_HPP
