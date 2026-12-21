#include "front_sign_detector/sign_geometry.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace {
constexpr double kPi = 3.14159265358979323846;

bool near(double a, double b, double tol = 1e-6) {
  return std::abs(a - b) <= tol;
}
}  // namespace

int main() {
  using sign_geometry::Point2D;
  using sign_geometry::computeVertexAngleRad;
  using sign_geometry::loadCameraCalibrationYaml;
  using sign_geometry::selectTriangleCorner;
  using sign_geometry::smoothCornersEma;

  // 1. Acute, right (dot == 0), and obtuse angles
  assert(near(computeVertexAngleRad({1, 0}, {0, 0}, {0, 1}), kPi / 2.0));
  assert(near(computeVertexAngleRad({1, 0}, {0, 0}, {-1, 0}), kPi));
  assert(near(computeVertexAngleRad({1, 0}, {0, 0}, {-1, 1}), 3.0 * kPi / 4.0));
  assert(near(computeVertexAngleRad({1, 0}, {0, 0}, {1, 1}), kPi / 4.0));

  // 2. Obtuse triangle vertex (> 130 deg) is selected
  Point2D corner{};
  const std::vector<Point2D> obtuse_tri = {{-1, 0}, {0, 0.1}, {1, 0}};
  assert(selectTriangleCorner(obtuse_tri, {0, 5}, corner, 130.0));
  assert(near(corner.x, 0.0) && near(corner.y, 0.1));

  // 3. Non-obtuse triangle falls back cleanly to furthest point from center
  const std::vector<Point2D> right_tri = {{0, 0}, {1, 0}, {0, 1}};
  assert(selectTriangleCorner(right_tri, {0, 0}, corner, 130.0));
  assert(near(corner.x, 1.0) && near(corner.y, 0.0));  // deterministic first tie

  // 4. EMA corner smoothing initializes directly (no bogus (+/-100, +/-100) bias)
  std::vector<Point2D> prev;
  bool has_prev = false;
  const std::vector<Point2D> f1 = {{10, 20}, {30, 40}};
  const auto s1 = smoothCornersEma(f1, prev, has_prev, 0.4);
  assert(has_prev && s1.size() == 2);
  assert(near(s1[0].x, 10.0) && near(s1[0].y, 20.0));
  const std::vector<Point2D> f2 = {{20, 40}, {50, 60}};
  const auto s2 = smoothCornersEma(f2, prev, has_prev, 0.4);
  assert(near(s2[0].x, 14.0) && near(s2[0].y, 28.0));

  // 5. Load real front_sign_detector/config/camera.yaml (distortion_coeff key)
  std::array<double, 9> cam{};
  std::vector<double> dist;
  std::string err;
  assert(loadCameraCalibrationYaml("src/front_sign_detector/config/camera.yaml", cam, dist, &err));
  assert(near(cam[0], 936.804923));
  assert(dist.size() == 5);
  assert(near(dist[0], 0.009212));
  assert(near(dist[1], -0.006759));

  // 6. Also accept standard 'distortion_coefficients.data' schema
  const std::string tmp_yaml = "/tmp/test_std_camera_cal.yaml";
  {
    std::ofstream ofs(tmp_yaml);
    ofs << "camera_matrix:\n  data: [1, 0, 2, 0, 3, 4, 0, 0, 1]\n"
        << "distortion_coefficients:\n  data: [0.1, -0.2, 0.01, -0.02, 0.0]\n";
  }
  assert(loadCameraCalibrationYaml(tmp_yaml, cam, dist, &err));
  std::remove(tmp_yaml.c_str());
  assert(near(dist[0], 0.1) && near(dist[1], -0.2));

  std::cout << "test_sign_geometry PASSED\n";
  return 0;
}
