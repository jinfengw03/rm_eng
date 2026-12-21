#include "rm_eng_auto_control/slot_geometry.hpp"

#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

namespace {
bool near(double a, double b, double tol = 1e-9) {
  return std::abs(a - b) <= tol;
}
}  // namespace

int main() {
  using slot_geometry::Pose3D;
  using slot_geometry::isFinitePose;
  using slot_geometry::normalizeQuaternion;
  using slot_geometry::transformLocalOffset;

  // 1. Non-unit quaternion (from historical publish_slot()) normalizes to unit length
  const auto q = normalizeQuaternion(0.018158, 0.099788, 0.17786, 0.97881);
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  assert(near(norm, 1.0));

  // 2. Degenerate / NaN quaternions safely fall back to identity
  const auto q_zero = normalizeQuaternion(0.0, 0.0, 0.0, 0.0);
  assert(near(q_zero.w, 1.0) && near(q_zero.x, 0.0));
  const auto q_nan = normalizeQuaternion(std::numeric_limits<double>::quiet_NaN(), 0, 0, 1);
  assert(near(q_nan.w, 1.0));

  // 3. 90-degree yaw rotation transforms local +X offset to global +Y
  constexpr double kHalf = 0.7071067811865475244;
  const Pose3D center{1.0, 2.0, 3.0, {0.0, 0.0, kHalf, kHalf}};
  const Pose3D moved = transformLocalOffset(center, 0.5, 0.0, -0.2);
  assert(near(moved.x, 1.0));
  assert(near(moved.y, 2.5));
  assert(near(moved.z, 2.8));

  // 4. Non-finite pose detection
  Pose3D bad = center;
  bad.x = std::numeric_limits<double>::infinity();
  assert(!isFinitePose(bad));
  assert(isFinitePose(center));

  std::cout << "test_slot_geometry PASSED\n";
  return 0;
}
