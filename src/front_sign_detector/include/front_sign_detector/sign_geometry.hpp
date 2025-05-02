#ifndef FRONT_SIGN_DETECTOR_SIGN_GEOMETRY_HPP
#define FRONT_SIGN_DETECTOR_SIGN_GEOMETRY_HPP

#include <yaml-cpp/yaml.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace sign_geometry {

struct Point2D {
  double x{0.0};
  double y{0.0};
};

inline double computeVertexAngleRad(const Point2D& a, const Point2D& b, const Point2D& c) {
  const double abx = a.x - b.x;
  const double aby = a.y - b.y;
  const double cbx = c.x - b.x;
  const double cby = c.y - b.y;

  const double dot = abx * cbx + aby * cby;
  const double cross = abx * cby - aby * cbx;
  // atan2 returns [0, pi], properly distinguishing obtuse angles and avoiding dot==0 division.
  return std::atan2(std::abs(cross), dot);
}

inline bool selectTriangleCorner(
  const std::vector<Point2D>& triangle,
  const Point2D& group_center,
  Point2D& out_corner,
  double angle_threshold_deg = 130.0)
{
  if (triangle.size() != 3) {
    return false;
  }

  double max_angle = -1.0;
  Point2D max_angle_point = triangle[0];
  for (std::size_t i = 0; i < 3; ++i) {
    const Point2D& a = triangle[i];
    const Point2D& b = triangle[(i + 1) % 3];
    const Point2D& c = triangle[(i + 2) % 3];
    const double angle = computeVertexAngleRad(a, b, c);
    if (angle > max_angle) {
      max_angle = angle;
      max_angle_point = b;
    }
  }

  constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
  if (max_angle * kRadToDeg > angle_threshold_deg) {
    out_corner = max_angle_point;
    return true;
  }

  double max_dist = -1.0;
  std::size_t max_dist_idx = 0;
  for (std::size_t i = 0; i < 3; ++i) {
    const double dx = triangle[i].x - group_center.x;
    const double dy = triangle[i].y - group_center.y;
    const double dist = std::hypot(dx, dy);
    if (dist > max_dist) {
      max_dist = dist;
      max_dist_idx = i;
    }
  }
  out_corner = triangle[max_dist_idx];
  return true;
}

inline std::vector<Point2D> smoothCornersEma(
  const std::vector<Point2D>& detected,
  std::vector<Point2D>& prev_corners,
  bool& has_prev,
  double alpha)
{
  if (detected.empty()) {
    has_prev = false;
    prev_corners.clear();
    return {};
  }

  const double clamped_alpha = (alpha < 0.0) ? 0.0 : ((alpha > 1.0) ? 1.0 : alpha);
  if (!has_prev || prev_corners.size() != detected.size()) {
    prev_corners = detected;
    has_prev = true;
    return detected;
  }

  std::vector<Point2D> smoothed;
  smoothed.reserve(detected.size());
  for (std::size_t i = 0; i < detected.size(); ++i) {
    smoothed.push_back({
      clamped_alpha * detected[i].x + (1.0 - clamped_alpha) * prev_corners[i].x,
      clamped_alpha * detected[i].y + (1.0 - clamped_alpha) * prev_corners[i].y,
    });
  }
  prev_corners = smoothed;
  return smoothed;
}

inline bool loadCameraCalibrationYaml(
  const std::string& yaml_path,
  std::array<double, 9>& camera_matrix,
  std::vector<double>& dist_coeffs,
  std::string* err_msg = nullptr)
{
  if (yaml_path.empty()) {
    if (err_msg) {
      *err_msg = "Camera calibration YAML path is empty";
    }
    return false;
  }

  try {
    const YAML::Node config = YAML::LoadFile(yaml_path);
    const YAML::Node cam_node = config["camera_matrix"];
    const YAML::Node cam_data = (cam_node && cam_node["data"]) ? cam_node["data"] : cam_node;
    if (!cam_data || !cam_data.IsSequence() || cam_data.size() != 9) {
      if (err_msg) {
        *err_msg = "camera_matrix.data must be a sequence of 9 numbers";
      }
      return false;
    }
    for (std::size_t i = 0; i < 9; ++i) {
      camera_matrix[i] = cam_data[i].as<double>();
    }

    // Support both legacy 'distortion_coeff' and standard 'distortion_coefficients' keys.
    YAML::Node dist_node;
    if (config["distortion_coeff"]) {
      dist_node = config["distortion_coeff"];
    } else if (config["distortion_coefficients"]) {
      dist_node = config["distortion_coefficients"];
    } else {
      if (err_msg) {
        *err_msg = "Missing distortion_coeff / distortion_coefficients key";
      }
      return false;
    }

    const YAML::Node dist_data = (dist_node.IsMap() && dist_node["data"]) ? dist_node["data"] : dist_node;
    if (!dist_data || !dist_data.IsSequence() || dist_data.size() < 4) {
      if (err_msg) {
        *err_msg = "Distortion coefficients must be a sequence of at least 4 numbers";
      }
      return false;
    }

    dist_coeffs.clear();
    dist_coeffs.reserve(dist_data.size());
    for (std::size_t i = 0; i < dist_data.size(); ++i) {
      dist_coeffs.push_back(dist_data[i].as<double>());
    }
    return true;
  } catch (const YAML::Exception& e) {
    if (err_msg) {
      *err_msg = std::string("YAML error: ") + e.what();
    }
    return false;
  } catch (const std::exception& e) {
    if (err_msg) {
      *err_msg = std::string("Calibration load error: ") + e.what();
    }
    return false;
  }
}

}  // namespace sign_geometry

#endif  // FRONT_SIGN_DETECTOR_SIGN_GEOMETRY_HPP
