#ifndef MINE_DETECTOR_MINE_POSE_UTILS_HPP
#define MINE_DETECTOR_MINE_POSE_UTILS_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace mine_pose_utils {

struct Rect2i {
  int x{0};
  int y{0};
  int width{0};
  int height{0};
};

struct Detection {
  Rect2i box{};
  float confidence{0.0f};
  int class_id{0};
};

struct Point2D {
  double x{0.0};
  double y{0.0};
};

struct RigidTransform {
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double qx{0.0};
  double qy{0.0};
  double qz{0.0};
  double qw{1.0};
};

inline bool clampRoiToImage(const Rect2i& box, int img_w, int img_h, Rect2i& out) {
  if (img_w <= 0 || img_h <= 0 || box.width <= 0 || box.height <= 0) {
    return false;
  }
  const int x1 = std::clamp(box.x, 0, img_w);
  const int y1 = std::clamp(box.y, 0, img_h);
  const int x2 = std::clamp(box.x + box.width, 0, img_w);
  const int y2 = std::clamp(box.y + box.height, 0, img_h);
  if (x2 <= x1 || y2 <= y1) {
    return false;
  }
  out = Rect2i{x1, y1, x2 - x1, y2 - y1};
  return true;
}

inline float computeIoU(const Rect2i& a, const Rect2i& b) {
  const int x1 = std::max(a.x, b.x);
  const int y1 = std::max(a.y, b.y);
  const int x2 = std::min(a.x + a.width, b.x + b.width);
  const int y2 = std::min(a.y + a.height, b.y + b.height);
  if (x2 <= x1 || y2 <= y1) {
    return 0.0f;
  }
  const float inter = static_cast<float>((x2 - x1) * (y2 - y1));
  const float area_a = static_cast<float>(std::max(0, a.width) * std::max(0, a.height));
  const float area_b = static_cast<float>(std::max(0, b.width) * std::max(0, b.height));
  const float denom = area_a + area_b - inter;
  return (denom > 0.0f) ? (inter / denom) : 0.0f;
}

inline std::vector<Detection> applyNms(
  std::vector<Detection> detections,
  float iou_threshold)
{
  std::sort(
    detections.begin(), detections.end(),
    [](const Detection& a, const Detection& b) {
      return a.confidence > b.confidence;
    });

  std::vector<Detection> kept;
  std::vector<bool> suppressed(detections.size(), false);
  for (std::size_t i = 0; i < detections.size(); ++i) {
    if (suppressed[i]) {
      continue;
    }
    kept.push_back(detections[i]);
    for (std::size_t j = i + 1; j < detections.size(); ++j) {
      if (!suppressed[j] && computeIoU(detections[i].box, detections[j].box) > iou_threshold) {
        suppressed[j] = true;
      }
    }
  }
  return kept;
}

inline std::vector<Detection> decodeYolov8SingleClass(
  const float* data,
  int dim1,
  int dim2,
  int input_w,
  int input_h,
  int img_w,
  int img_h,
  float conf_threshold,
  float nms_threshold)
{
  if (!data || dim1 <= 0 || dim2 <= 0 || input_w <= 0 || input_h <= 0 || img_w <= 0 || img_h <= 0) {
    return {};
  }

  // Real best.onnx outputs [1, 5, 8400] (channels-first); also support [1, 8400, 5].
  bool channels_first = false;
  int num_boxes = 0;
  if (dim1 == 5 && dim2 > 5) {
    channels_first = true;
    num_boxes = dim2;
  } else if (dim2 == 5 && dim1 > 5) {
    channels_first = false;
    num_boxes = dim1;
  } else {
    return {};
  }

  const float scale_x = static_cast<float>(img_w) / static_cast<float>(input_w);
  const float scale_y = static_cast<float>(img_h) / static_cast<float>(input_h);

  std::vector<Detection> candidates;
  for (int i = 0; i < num_boxes; ++i) {
    const float cx = channels_first ? data[0 * num_boxes + i] : data[i * 5 + 0];
    const float cy = channels_first ? data[1 * num_boxes + i] : data[i * 5 + 1];
    const float w = channels_first ? data[2 * num_boxes + i] : data[i * 5 + 2];
    const float h = channels_first ? data[3 * num_boxes + i] : data[i * 5 + 3];
    const float conf = channels_first ? data[4 * num_boxes + i] : data[i * 5 + 4];

    if (!std::isfinite(conf) || conf < conf_threshold || w <= 0.0f || h <= 0.0f) {
      continue;
    }

    const int left = static_cast<int>(std::lround((cx - 0.5f * w) * scale_x));
    const int top = static_cast<int>(std::lround((cy - 0.5f * h) * scale_y));
    const int bw = static_cast<int>(std::lround(w * scale_x));
    const int bh = static_cast<int>(std::lround(h * scale_y));

    Rect2i clipped{};
    if (!clampRoiToImage(Rect2i{left, top, bw, bh}, img_w, img_h, clipped)) {
      continue;
    }
    candidates.push_back(Detection{clipped, conf, 0});
  }

  return applyNms(std::move(candidates), nms_threshold);
}

inline bool orderQuadCornersClockwise(std::vector<Point2D>& corners) {
  if (corners.size() != 4) {
    return false;
  }

  double cx = 0.0;
  double cy = 0.0;
  for (const auto& p : corners) {
    cx += p.x;
    cy += p.y;
  }
  cx /= 4.0;
  cy /= 4.0;

  // Sort clockwise around centroid in image coordinates (y downwards),
  // then rotate so top-left (smallest x + y) is index 0.
  std::sort(
    corners.begin(), corners.end(),
    [cx, cy](const Point2D& a, const Point2D& b) {
      return std::atan2(a.y - cy, a.x - cx) < std::atan2(b.y - cy, b.x - cx);
    });

  std::size_t tl_idx = 0;
  double min_sum = corners[0].x + corners[0].y;
  for (std::size_t i = 1; i < 4; ++i) {
    const double s = corners[i].x + corners[i].y;
    if (s < min_sum) {
      min_sum = s;
      tl_idx = i;
    }
  }
  std::rotate(corners.begin(), corners.begin() + static_cast<std::ptrdiff_t>(tl_idx), corners.end());
  return true;
}

inline RigidTransform normalizeTransform(const RigidTransform& t) {
  RigidTransform out = t;
  const double norm = std::sqrt(
    t.qx * t.qx + t.qy * t.qy + t.qz * t.qz + t.qw * t.qw);
  if (!std::isfinite(norm) || norm < 1e-12) {
    out.qx = 0.0;
    out.qy = 0.0;
    out.qz = 0.0;
    out.qw = 1.0;
    return out;
  }
  out.qx /= norm;
  out.qy /= norm;
  out.qz /= norm;
  out.qw /= norm;
  return out;
}

inline std::array<double, 4> rpyToQuaternion(double roll, double pitch, double yaw) {
  const double cr = std::cos(roll * 0.5);
  const double sr = std::sin(roll * 0.5);
  const double cp = std::cos(pitch * 0.5);
  const double sp = std::sin(pitch * 0.5);
  const double cy = std::cos(yaw * 0.5);
  const double sy = std::sin(yaw * 0.5);

  const double qw = cr * cp * cy + sr * sp * sy;
  const double qx = sr * cp * cy - cr * sp * sy;
  const double qy = cr * sp * cy + sr * cp * sy;
  const double qz = cr * cp * sy - sr * sp * cy;
  return {qx, qy, qz, qw};
}

inline std::array<double, 3> rotateByQuaternion(
  const RigidTransform& t_in,
  double vx,
  double vy,
  double vz)
{
  const RigidTransform t = normalizeTransform(t_in);
  const double tx = 2.0 * (t.qy * vz - t.qz * vy);
  const double ty = 2.0 * (t.qz * vx - t.qx * vz);
  const double tz = 2.0 * (t.qx * vy - t.qy * vx);
  return {
    vx + t.qw * tx + (t.qy * tz - t.qz * ty),
    vy + t.qw * ty + (t.qz * tx - t.qx * tz),
    vz + t.qw * tz + (t.qx * ty - t.qy * tx),
  };
}

inline RigidTransform composeTransform(const RigidTransform& a_in, const RigidTransform& b_in) {
  const RigidTransform a = normalizeTransform(a_in);
  const RigidTransform b = normalizeTransform(b_in);
  const auto rb = rotateByQuaternion(a, b.x, b.y, b.z);

  const double qx = a.qw * b.qx + a.qx * b.qw + a.qy * b.qz - a.qz * b.qy;
  const double qy = a.qw * b.qy - a.qx * b.qz + a.qy * b.qw + a.qz * b.qx;
  const double qz = a.qw * b.qz + a.qx * b.qy - a.qy * b.qx + a.qz * b.qw;
  const double qw = a.qw * b.qw - a.qx * b.qx - a.qy * b.qy - a.qz * b.qz;

  return normalizeTransform(RigidTransform{
    a.x + rb[0],
    a.y + rb[1],
    a.z + rb[2],
    qx, qy, qz, qw,
  });
}

inline RigidTransform facePoseToCubeCenter(const RigidTransform& face_in_cam, double side_length_m) {
  // Shift along the observed face normal (+Z) by half the cube side length.
  RigidTransform shift{};
  shift.z = 0.5 * side_length_m;
  return composeTransform(face_in_cam, shift);
}

inline RigidTransform cameraCubePoseToEndEffector(
  const RigidTransform& ee_to_cam,
  const RigidTransform& cube_in_cam)
{
  return composeTransform(ee_to_cam, cube_in_cam);
}

}  // namespace mine_pose_utils

#endif  // MINE_DETECTOR_MINE_POSE_UTILS_HPP
