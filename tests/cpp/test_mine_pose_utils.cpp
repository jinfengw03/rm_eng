#include "mine_detector/mine_pose_utils.hpp"

#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

namespace {
bool near(double a, double b, double tol = 1e-6) {
  return std::abs(a - b) <= tol;
}
}  // namespace

int main() {
  using mine_pose_utils::Point2D;
  using mine_pose_utils::Rect2i;
  using mine_pose_utils::RigidTransform;
  using mine_pose_utils::cameraCubePoseToEndEffector;
  using mine_pose_utils::clampRoiToImage;
  using mine_pose_utils::decodeYolov8SingleClass;
  using mine_pose_utils::facePoseToCubeCenter;
  using mine_pose_utils::orderQuadCornersClockwise;
  using mine_pose_utils::rpyToQuaternion;

  // 1. ROI clamping
  Rect2i clipped{};
  assert(clampRoiToImage(Rect2i{-10, 20, 100, 80}, 640, 480, clipped));
  assert(clipped.x == 0 && clipped.y == 20 && clipped.width == 90 && clipped.height == 80);
  assert(clampRoiToImage(Rect2i{600, 450, 100, 80}, 640, 480, clipped));
  assert(clipped.x == 600 && clipped.y == 450 && clipped.width == 40 && clipped.height == 30);
  assert(!clampRoiToImage(Rect2i{700, 10, 50, 50}, 640, 480, clipped));
  assert(!clampRoiToImage(Rect2i{10, 10, 0, 50}, 640, 480, clipped));

  // 2. YOLOv8 channels-first [1, 5, 8400] decode + scale + NMS
  constexpr int kAnchors = 8400;
  std::vector<float> cf(5 * kAnchors, 0.0f);
  // High-confidence box at anchor 12: cx=320, cy=320, w=160, h=160, conf=0.92
  cf[0 * kAnchors + 12] = 320.0f;
  cf[1 * kAnchors + 12] = 320.0f;
  cf[2 * kAnchors + 12] = 160.0f;
  cf[3 * kAnchors + 12] = 160.0f;
  cf[4 * kAnchors + 12] = 0.92f;
  // Overlapping lower-confidence box at anchor 13 (should be suppressed by NMS)
  cf[0 * kAnchors + 13] = 324.0f;
  cf[1 * kAnchors + 13] = 324.0f;
  cf[2 * kAnchors + 13] = 160.0f;
  cf[3 * kAnchors + 13] = 160.0f;
  cf[4 * kAnchors + 13] = 0.70f;
  // Separate valid box near edge (should be clipped cleanly)
  cf[0 * kAnchors + 99] = 630.0f;
  cf[1 * kAnchors + 99] = 20.0f;
  cf[2 * kAnchors + 99] = 60.0f;
  cf[3 * kAnchors + 99] = 80.0f;
  cf[4 * kAnchors + 99] = 0.65f;

  const auto dets_cf = decodeYolov8SingleClass(cf.data(), 5, kAnchors, 640, 640, 1280, 960, 0.5f, 0.4f);
  assert(dets_cf.size() == 2);
  assert(near(dets_cf[0].confidence, 0.92f, 1e-4f));
  assert(dets_cf[0].box.x == 480 && dets_cf[0].box.y == 360);
  assert(dets_cf[0].box.width == 320 && dets_cf[0].box.height == 240);
  assert(dets_cf[1].box.x == 1200 && dets_cf[1].box.y == 0);
  assert(dets_cf[1].box.width == 80 && dets_cf[1].box.height == 90);

  // 3. Also support transposed [1, 8400, 5] layout
  std::vector<float> cl(kAnchors * 5, 0.0f);
  cl[12 * 5 + 0] = 320.0f;
  cl[12 * 5 + 1] = 320.0f;
  cl[12 * 5 + 2] = 160.0f;
  cl[12 * 5 + 3] = 160.0f;
  cl[12 * 5 + 4] = 0.88f;
  const auto dets_cl = decodeYolov8SingleClass(cl.data(), kAnchors, 5, 640, 640, 640, 640, 0.5f, 0.4f);
  assert(dets_cl.size() == 1);
  assert(dets_cl[0].box.x == 240 && dets_cl[0].box.y == 240);

  // 4. Deterministic clockwise quad corner ordering starting at top-left
  std::vector<Point2D> quad = {{100, 100}, {10, 100}, {100, 10}, {10, 10}};
  assert(orderQuadCornersClockwise(quad));
  assert(near(quad[0].x, 10) && near(quad[0].y, 10));
  assert(near(quad[1].x, 100) && near(quad[1].y, 10));
  assert(near(quad[2].x, 100) && near(quad[2].y, 100));
  assert(near(quad[3].x, 10) && near(quad[3].y, 100));

  // 5. 224 mm cube face -> center shift along local +Z, then transform into EE frame
  RigidTransform face_in_cam{0.02, -0.01, 0.40, 0.0, 0.0, 0.0, 1.0};
  const auto cube_in_cam = facePoseToCubeCenter(face_in_cam, 0.224);
  assert(near(cube_in_cam.x, 0.02));
  assert(near(cube_in_cam.y, -0.01));
  assert(near(cube_in_cam.z, 0.512));

  // 90 deg yaw camera-to-EE extrinsic rotates camera +X to EE +Y
  constexpr double kHalfPi = 1.57079632679489661923;
  const auto q_yaw = rpyToQuaternion(0.0, 0.0, kHalfPi);
  const RigidTransform ee_to_cam{0.10, 0.0, 0.05, q_yaw[0], q_yaw[1], q_yaw[2], q_yaw[3]};
  const auto cube_in_ee = cameraCubePoseToEndEffector(ee_to_cam, cube_in_cam);
  assert(near(cube_in_ee.x, 0.11));
  assert(near(cube_in_ee.y, 0.02));
  assert(near(cube_in_ee.z, 0.562));

  std::cout << "test_mine_pose_utils PASSED\n";
  return 0;
}
