#include "front_sign_detector/front_sign_detector.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <array>
#include <cmath>
#include <limits>

front_sign_detector::front_sign_detector(const rclcpp::NodeOptions& options)
: Node("front_sign_detector", options)
{
  this->declare_parameter("red_threshold", 100);
  this->declare_parameter("blue_threshold", 80);
  this->declare_parameter("min_area", 1000.0);
  this->declare_parameter("max_area", 10000.0);
  this->declare_parameter("min_small_square_area", 300.0);
  this->declare_parameter("max_small_square_area", 1000.0);
  this->declare_parameter("detect_blue_color", false);
  this->declare_parameter("camera_to_reference_roll", 0.0);
  this->declare_parameter("camera_to_reference_pitch", 0.0);
  this->declare_parameter("camera_to_reference_yaw", 0.0);
  this->declare_parameter("image_topic", std::string("/camera1/image_raw"));
  this->declare_parameter("show_debug_windows", false);
  this->declare_parameter("enable_corner_smoothing", true);
  this->declare_parameter("corner_smoothing_alpha", 0.4);

  std::string default_yaml_path;
  try {
    default_yaml_path =
      ament_index_cpp::get_package_share_directory("front_sign_detector") + "/config/camera.yaml";
  } catch (const std::exception& e) {
    RCLCPP_WARN(this->get_logger(), "Failed to locate package share directory: %s", e.what());
  }
  this->declare_parameter("camera_config_path", default_yaml_path);

  redThreshold = this->get_parameter("red_threshold").as_int();
  blueThreshold = this->get_parameter("blue_threshold").as_int();
  camera_to_reference_pitch = this->get_parameter("camera_to_reference_pitch").as_double();
  camera_to_reference_roll = this->get_parameter("camera_to_reference_roll").as_double();
  camera_to_reference_yaw = this->get_parameter("camera_to_reference_yaw").as_double();
  minArea = this->get_parameter("min_area").as_double();
  maxArea = this->get_parameter("max_area").as_double();
  minSmallSquareArea = this->get_parameter("min_small_square_area").as_double();
  maxSmallSquareArea = this->get_parameter("max_small_square_area").as_double();
  detect_color = this->get_parameter("detect_blue_color").as_bool();
  image_topic_ = this->get_parameter("image_topic").as_string();
  show_debug_windows_ = this->get_parameter("show_debug_windows").as_bool();
  enable_corner_smoothing_ = this->get_parameter("enable_corner_smoothing").as_bool();
  corner_smoothing_alpha_ = this->get_parameter("corner_smoothing_alpha").as_double();
  const std::string yaml_file_path = this->get_parameter("camera_config_path").as_string();

  params_callback_handle_ = this->add_on_set_parameters_callback(
    std::bind(&front_sign_detector::parametersCallback, this, std::placeholders::_1));

  CameraMatrix = cv::Mat::eye(3, 3, CV_64F);
  DistCoeffs = cv::Mat::zeros(5, 1, CV_64F);

  std::array<double, 9> cam_array{};
  std::vector<double> dist_vec;
  std::string cal_err;
  if (sign_geometry::loadCameraCalibrationYaml(yaml_file_path, cam_array, dist_vec, &cal_err)) {
    for (int i = 0; i < 9; ++i) {
      CameraMatrix.at<double>(i) = cam_array[i];
    }
    DistCoeffs = cv::Mat::zeros(static_cast<int>(dist_vec.size()), 1, CV_64F);
    for (std::size_t i = 0; i < dist_vec.size(); ++i) {
      DistCoeffs.at<double>(static_cast<int>(i)) = dist_vec[i];
    }
    RCLCPP_INFO(this->get_logger(), "Loaded camera calibration from '%s'", yaml_file_path.c_str());
  } else {
    RCLCPP_ERROR(
      this->get_logger(), "Failed to load camera calibration from '%s': %s",
      yaml_file_path.c_str(), cal_err.c_str());
  }

  RCLCPP_INFO(
    this->get_logger(), "Camera Matrix: %f %f %f %f %f %f %f %f %f",
    CameraMatrix.at<double>(0), CameraMatrix.at<double>(1), CameraMatrix.at<double>(2),
    CameraMatrix.at<double>(3), CameraMatrix.at<double>(4), CameraMatrix.at<double>(5),
    CameraMatrix.at<double>(6), CameraMatrix.at<double>(7), CameraMatrix.at<double>(8));

  sucker_goal_publisher = this->create_publisher<msg_interfaces::msg::SlotState>(
    "sucker_goal", rclcpp::QoS(10));
  slot_state_publisher = this->create_publisher<msg_interfaces::msg::SlotState>(
    "slot_state", rclcpp::QoS(10));
  image_publisher = this->create_publisher<sensor_msgs::msg::Image>(
    "processed_image", rclcpp::QoS(10));

  last_frame_pose.position.x = 0.0;
  last_frame_pose.position.y = 0.0;
  last_frame_pose.position.z = 0.0;
  last_frame_pose.orientation.x = 0.0;
  last_frame_pose.orientation.y = 0.0;
  last_frame_pose.orientation.z = 0.0;
  last_frame_pose.orientation.w = 1.0;

  image_subscription = this->create_subscription<sensor_msgs::msg::Image>(
    image_topic_,
    rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::Image::SharedPtr msg) {
      imageCallback(msg);
    });
}

rcl_interfaces::msg::SetParametersResult front_sign_detector::parametersCallback(
  const std::vector<rclcpp::Parameter>& parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  for (const auto& param : parameters) {
    if (param.get_name() == "red_threshold") {
      redThreshold = param.as_int();
    } else if (param.get_name() == "blue_threshold") {
      blueThreshold = param.as_int();
    } else if (param.get_name() == "min_area") {
      minArea = param.as_double();
    } else if (param.get_name() == "max_area") {
      maxArea = param.as_double();
    } else if (param.get_name() == "min_small_square_area") {
      minSmallSquareArea = param.as_double();
    } else if (param.get_name() == "max_small_square_area") {
      maxSmallSquareArea = param.as_double();
    } else if (param.get_name() == "detect_blue_color") {
      detect_color = param.as_bool();
    } else if (param.get_name() == "camera_to_reference_roll") {
      camera_to_reference_roll = param.as_double();
    } else if (param.get_name() == "camera_to_reference_pitch") {
      camera_to_reference_pitch = param.as_double();
    } else if (param.get_name() == "camera_to_reference_yaw") {
      camera_to_reference_yaw = param.as_double();
    } else if (param.get_name() == "show_debug_windows") {
      show_debug_windows_ = param.as_bool();
    } else if (param.get_name() == "enable_corner_smoothing") {
      enable_corner_smoothing_ = param.as_bool();
    } else if (param.get_name() == "corner_smoothing_alpha") {
      corner_smoothing_alpha_ = param.as_double();
    } else {
      result.successful = false;
      result.reason = "Parameter name not recognized: " + param.get_name();
    }
  }

  return result;
}

void front_sign_detector::imageCallback(const sensor_msgs::msg::Image::SharedPtr& msg)
{
  auto img = cv_bridge::toCvCopy(msg, "bgr8")->image;
  if (img.empty()) {
    return;
  }
  processImage(img);
  selectContours();
  getCorners();
  solveAngle();
}

void front_sign_detector::processImage(const cv::Mat& image)
{
  source_image = image;
  cv::Mat gray_image;
  cv::Mat binary_result;
  std::vector<cv::Mat> channels;
  cv::split(source_image, channels);
  cv::Mat red_channel = channels[2];
  cv::Mat blue_channel = channels[0];
  std::vector<cv::Mat> merged_channels = {
    blue_channel,
    cv::Mat::zeros(blue_channel.size(), CV_8UC1),
    red_channel
  };
  cv::Mat merged_image;
  cv::merge(merged_channels, merged_image);

  cv::cvtColor(merged_image, gray_image, cv::COLOR_BGR2GRAY);
  if (detect_color == RED) {
    cv::threshold(gray_image, binary_result, redThreshold, 255, cv::THRESH_BINARY);
  } else {
    cv::threshold(gray_image, binary_result, blueThreshold, 255, cv::THRESH_BINARY);
  }

  cv::Mat denoised_result;
  const int kernel_size = 3;
  cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(kernel_size, kernel_size));
  cv::erode(binary_result, denoised_result, kernel);
  cv::dilate(denoised_result, denoised_result, kernel, cv::Point(-1, -1), 2);
  if (show_debug_windows_) {
    cv::imshow("denoised result", denoised_result);
    cv::waitKey(1);
  }
  processed_image = denoised_result;
}

void front_sign_detector::selectContours()
{
  found = false;
  currentFrameSmallSquares.clear();
  const double maxRatio = 4.5;
  const double minAreaRatio = 0.2;
  const double maxAreaRatio = 5.0;
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(processed_image, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  std::vector<candidateContour> candidateContours;

  for (const auto& contour : contours) {
    const double area = cv::contourArea(contour);
    std::vector<std::vector<cv::Point>> contour_ = {contour};
    cv::drawContours(source_image, contour_, 0, cv::Scalar(0, 255, 0), 2);

    const cv::Moments moments = cv::moments(contour);
    if (moments.m00 > 1e-6) {
      const int centerX = static_cast<int>(moments.m10 / moments.m00);
      const int centerY = static_cast<int>(moments.m01 / moments.m00);
      const std::string areaText = "Area: " + std::to_string(area);
      cv::putText(
        source_image, areaText, cv::Point(centerX, centerY),
        cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 255, 255), 1);
    }

    const cv::RotatedRect boundary = cv::minAreaRect(contour);
    if (boundary.size.width <= 1e-6f || boundary.size.height <= 1e-6f) {
      continue;
    }

    const double boundArea =
      static_cast<double>(boundary.size.height) * static_cast<double>(boundary.size.width);
    const double widthHeightRatio =
      static_cast<double>(boundary.size.width) / static_cast<double>(boundary.size.height);
    const double heightWidthRatio =
      static_cast<double>(boundary.size.height) / static_cast<double>(boundary.size.width);

    if (area > minSmallSquareArea && area < maxSmallSquareArea &&
        boundArea < 2.0 * area && widthHeightRatio < 2.0 && heightWidthRatio < 2.0)
    {
      if (currentFrameSmallSquares.size() < 2) {
        currentFrameSmallSquares.push_back(boundary.center);
      }
      continue;
    }

    if (area < minArea || area > maxArea) {
      continue;
    }

    std::vector<cv::Point> approx;
    const double epsilon = 0.02 * cv::arcLength(contour, true);
    cv::approxPolyDP(contour, approx, epsilon, true);
    if (approx.size() <= 4 || approx.size() >= 13) {
      continue;
    }

    if (widthHeightRatio > maxRatio || heightWidthRatio > maxRatio) {
      continue;
    }

    candidateContour chosenContour(contour);
    cv::Point2f enclosing_center;
    float radius = 0.0f;
    cv::minEnclosingCircle(contour, enclosing_center, radius);
    chosenContour.corner = enclosing_center;
    chosenContour.area = area;
    candidateContours.push_back(chosenContour);
  }

  if (!currentFrameSmallSquares.empty()) {
    lastFrameSmallSquares = currentFrameSmallSquares;
  }

  for (const auto& point : currentFrameSmallSquares) {
    cv::circle(source_image, point, 10, cv::Scalar(0, 0, 255), -1);
  }
  if (candidateContours.size() < 4) {
    has_last_frame_corners_ = false;
    return;
  }

  const cv::Point2f group_center = computeCentroid(candidateContours);
  this->center = group_center;
  std::sort(
    candidateContours.begin(), candidateContours.end(),
    [&](const candidateContour& a, const candidateContour& b) {
      return compareByRelativeAngle(a, b, group_center);
    });

  const int contourNum = static_cast<int>(candidateContours.size());
  UnionFind UF(contourNum);
  for (int i = 0; i < contourNum; ++i) {
    for (int j = i + 1; j < contourNum; ++j) {
      if (candidateContours[j].area <= 1e-6) {
        continue;
      }
      const double areaRatio = candidateContours[i].area / candidateContours[j].area;
      if (areaRatio > minAreaRatio && areaRatio < maxAreaRatio) {
        UF.unite(i, j);
      }
    }
  }

  std::vector<int> setSizes(contourNum, 0);
  for (int i = 0; i < contourNum; ++i) {
    setSizes[UF.find(i)]++;
  }
  int root = -1;
  for (int i = 0; i < contourNum; ++i) {
    if (setSizes[i] == 4) {
      root = i;
      break;
    }
  }
  if (root == -1) {
    has_last_frame_corners_ = false;
    return;
  }

  found = true;
  std::vector<candidateContour> resultCorners;
  for (int i = 0; i < contourNum; ++i) {
    if (UF.same(i, root)) {
      resultCorners.push_back(candidateContours[i]);
    }
  }
  this->corners = resultCorners;
}

void front_sign_detector::getCorners()
{
  if (!found) {
    return;
  }
  cv::circle(source_image, center, 10, cv::Scalar(0, 255, 0), -1);

  const sign_geometry::Point2D group_center{
    static_cast<double>(this->center.x), static_cast<double>(this->center.y)};

  for (auto& corner : this->corners) {
    std::vector<cv::Point> approxTriangle;
    cv::minEnclosingTriangle(corner.contour, approxTriangle);
    if (approxTriangle.size() != 3) {
      found = false;
      has_last_frame_corners_ = false;
      return;
    }

    std::vector<sign_geometry::Point2D> tri = {
      {static_cast<double>(approxTriangle[0].x), static_cast<double>(approxTriangle[0].y)},
      {static_cast<double>(approxTriangle[1].x), static_cast<double>(approxTriangle[1].y)},
      {static_cast<double>(approxTriangle[2].x), static_cast<double>(approxTriangle[2].y)},
    };
    sign_geometry::Point2D selected{};
    if (!sign_geometry::selectTriangleCorner(tri, group_center, selected, 130.0)) {
      found = false;
      has_last_frame_corners_ = false;
      return;
    }
    corner.corner = cv::Point2f(
      static_cast<float>(selected.x), static_cast<float>(selected.y));
  }

  for (const auto& point : currentFrameSmallSquares) {
    cv::circle(source_image, point, 10, cv::Scalar(255, 0, 0), -1);
  }

  if (currentFrameSmallSquares.empty()) {
    currentFrameSmallSquares = lastFrameSmallSquares;
  }
  if (!currentFrameSmallSquares.empty()) {
    double minDis = std::numeric_limits<double>::max();
    auto minAreaContour = this->corners.begin();
    for (auto iterator = this->corners.begin(); iterator < this->corners.end(); ++iterator) {
      double distanceFromSquares = 0.0;
      for (const auto& point : currentFrameSmallSquares) {
        distanceFromSquares += cv::norm(point - iterator->corner);
      }
      if (distanceFromSquares < minDis) {
        minDis = distanceFromSquares;
        minAreaContour = iterator;
      }
    }
    cv::circle(source_image, minAreaContour->corner, 10, cv::Scalar(0, 255, 0), -1);
    std::rotate(this->corners.begin(), minAreaContour, this->corners.end());
  }

  if (enable_corner_smoothing_) {
    std::vector<sign_geometry::Point2D> detected;
    detected.reserve(this->corners.size());
    for (const auto& c : this->corners) {
      detected.push_back({static_cast<double>(c.corner.x), static_cast<double>(c.corner.y)});
    }
    const auto smoothed = sign_geometry::smoothCornersEma(
      detected, lastFrameCorners_, has_last_frame_corners_, corner_smoothing_alpha_);
    for (std::size_t i = 0; i < smoothed.size(); ++i) {
      this->corners[i].corner = cv::Point2f(
        static_cast<float>(smoothed[i].x), static_cast<float>(smoothed[i].y));
    }
  } else {
    has_last_frame_corners_ = false;
    lastFrameCorners_.clear();
  }

  for (std::size_t i = 0; i < this->corners.size(); ++i) {
    cv::circle(source_image, this->corners[i].corner, 5, cv::Scalar(255, 0, 0), -1);
  }
}

void front_sign_detector::solveAngle()
{
  if (!found) {
    stable_frame_count = 0;
    cv::putText(source_image, "pitch: unknown", cv::Point(20, 60), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
    cv::putText(source_image, "yaw: unknown", cv::Point(20, 110), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
    cv::putText(source_image, "roll: unknown", cv::Point(20, 160), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
    cv::putText(source_image, "reference_pitch: unknown", cv::Point(20, 210), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
    cv::putText(source_image, "reference_yaw: unknown", cv::Point(20, 260), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
    cv::putText(source_image, "reference_roll: unknown", cv::Point(20, 310), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
    cv::putText(source_image, "x: unknown", cv::Point(20, 360), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
    cv::putText(source_image, "y: unknown", cv::Point(20, 410), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
    cv::putText(source_image, "z: unknown", cv::Point(20, 460), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
    cv::putText(source_image, "reference_x: unknown", cv::Point(20, 510), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
    cv::putText(source_image, "reference_y: unknown", cv::Point(20, 550), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
    cv::putText(source_image, "reference_z: unknown", cv::Point(20, 610), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
    if (show_debug_windows_) {
      cv::imshow("result", source_image);
      cv::waitKey(1);
    }
    return;
  }

  cv::Mat camera_to_reference_rVec = cv::Mat::zeros(3, 1, CV_64F);
  cv::Mat camera_to_reference_rMat = cv::Mat::eye(3, 3, CV_64F);
  cv::Mat T_camera_to_reference = cv::Mat::eye(4, 4, CV_64F);
  cv::Mat T_world_to_reference = cv::Mat::eye(4, 4, CV_64F);
  cv::Mat T_world_to_camera = cv::Mat::eye(4, 4, CV_64F);

  // PENDING: Historical extrinsic rotation convention/units are unverified.
  // Keeping the existing Rodrigues assignment unchanged until confirmed.
  camera_to_reference_rVec.at<double>(0, 0) = camera_to_reference_pitch;
  camera_to_reference_rVec.at<double>(1, 0) = camera_to_reference_yaw;
  camera_to_reference_rVec.at<double>(2, 0) = camera_to_reference_roll;

  cv::Mat R_matrix = cv::Mat::eye(4, 4, CV_64F);
  cv::Mat T_matrix = cv::Mat::eye(4, 4, CV_64F);
  T_matrix.at<double>(0, 3) = camera_to_reference_x_offset;
  T_matrix.at<double>(1, 3) = camera_to_reference_y_offset;
  T_matrix.at<double>(2, 3) = camera_to_reference_z_offset;

  cv::Rodrigues(camera_to_reference_rVec, camera_to_reference_rMat);
  camera_to_reference_rMat.copyTo(R_matrix(cv::Rect(0, 0, 3, 3)));
  T_camera_to_reference = R_matrix * T_matrix;

  const float size = 288.0f;
  std::vector<cv::Point3f> object_points = {
    cv::Point3f(size / 2, -size / 2, -size / 2),
    cv::Point3f(size / 2, size / 2, -size / 2),
    cv::Point3f(-size / 2, size / 2, -size / 2),
    cv::Point3f(-size / 2, -size / 2, -size / 2)
  };
  std::vector<cv::Point3f> object_points_ = {
    cv::Point3f(size / 2, -size / 2, 0),
    cv::Point3f(size / 2, size / 2, 0),
    cv::Point3f(-size / 2, size / 2, 0),
    cv::Point3f(-size / 2, -size / 2, 0)
  };
  std::vector<cv::Point2f> image_points = {
    this->corners[0].corner,
    this->corners[1].corner,
    this->corners[2].corner,
    this->corners[3].corner
  };

  if (!cv::solvePnP(
        object_points, image_points, CameraMatrix, DistCoeffs,
        this->rVec, this->tVec, false, cv::SOLVEPNP_SQPNP))
  {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "solvePnP failed for slot pose; skipping frame");
    stable_frame_count = 0;
    return;
  }

  cv::Mat rotation_matrix;
  cv::Rodrigues(this->rVec, rotation_matrix);
  rotation_matrix.copyTo(T_world_to_camera(cv::Rect(0, 0, 3, 3)));
  this->tVec.copyTo(T_world_to_camera(cv::Rect(3, 0, 1, 3)));
  T_world_to_reference = T_camera_to_reference.inv() * T_world_to_camera;
  cv::Mat world_to_reference_rMat = T_world_to_reference(cv::Rect(0, 0, 3, 3));
  cv::Mat world_to_reference_tVec = T_world_to_reference(cv::Rect(3, 0, 1, 3));
  cv::Mat mtxR, mtxQ;
  cv::Vec3d euler_angles = cv::RQDecomp3x3(rotation_matrix, mtxR, mtxQ, cv::noArray(), cv::noArray());
  cv::Vec3d reference_euler_angles =
    cv::RQDecomp3x3(world_to_reference_rMat, mtxR, mtxQ, cv::noArray(), cv::noArray());
  const double reference_x = world_to_reference_tVec.at<double>(2, 0);
  const double reference_y = -world_to_reference_tVec.at<double>(0, 0);
  const double reference_z = -world_to_reference_tVec.at<double>(1, 0);
  const double reference_pitch = reference_euler_angles[0];
  const double reference_yaw = reference_euler_angles[1];
  const double reference_roll = reference_euler_angles[2];

  cv::Mat rVecSucker, tVecSucker;
  if (!cv::solvePnP(
        object_points_, image_points, CameraMatrix, DistCoeffs,
        rVecSucker, tVecSucker, false, cv::SOLVEPNP_SQPNP))
  {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "solvePnP failed for sucker goal pose; skipping frame");
    stable_frame_count = 0;
    return;
  }

  cv::Mat rotation_matrix_;
  cv::Rodrigues(rVecSucker, rotation_matrix_);
  cv::Mat T_world_to_camera_ = cv::Mat::eye(4, 4, CV_64F);
  rotation_matrix_.copyTo(T_world_to_camera_(cv::Rect(0, 0, 3, 3)));
  tVecSucker.copyTo(T_world_to_camera_(cv::Rect(3, 0, 1, 3)));
  cv::Mat T_world_to_reference_ = T_camera_to_reference.inv() * T_world_to_camera_;
  cv::Mat world_to_reference_rMat_ = T_world_to_reference_(cv::Rect(0, 0, 3, 3));
  cv::Mat world_to_reference_tVec_ = T_world_to_reference_(cv::Rect(3, 0, 1, 3));
  cv::Mat mtxR_, mtxQ_;
  cv::Vec3d reference_euler_angles_ =
    cv::RQDecomp3x3(world_to_reference_rMat_, mtxR_, mtxQ_, cv::noArray(), cv::noArray());
  const double reference_x_ = world_to_reference_tVec_.at<double>(2, 0);
  const double reference_y_ = -world_to_reference_tVec_.at<double>(0, 0);
  const double reference_z_ = -world_to_reference_tVec_.at<double>(1, 0);
  const double reference_pitch_ = reference_euler_angles_[0];
  const double reference_yaw_ = reference_euler_angles_[1];
  const double reference_roll_ = reference_euler_angles_[2];

  cv::putText(source_image, "pitch:" + std::to_string(euler_angles[0]), cv::Point(20, 60), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
  cv::putText(source_image, "yaw:" + std::to_string(euler_angles[1]), cv::Point(20, 110), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
  cv::putText(source_image, "roll:" + std::to_string(euler_angles[2]), cv::Point(20, 160), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
  cv::putText(source_image, "reference_pitch:" + std::to_string(reference_euler_angles[0]), cv::Point(20, 210), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
  cv::putText(source_image, "reference_yaw:" + std::to_string(reference_euler_angles[1]), cv::Point(20, 260), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
  cv::putText(source_image, "reference_roll:" + std::to_string(reference_euler_angles[2]), cv::Point(20, 310), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
  cv::putText(source_image, "x:" + std::to_string(this->tVec.at<double>(0, 0)), cv::Point(20, 360), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
  cv::putText(source_image, "y:" + std::to_string(this->tVec.at<double>(1, 0)), cv::Point(20, 410), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
  cv::putText(source_image, "z:" + std::to_string(this->tVec.at<double>(2, 0)), cv::Point(20, 460), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
  cv::putText(source_image, "reference_x:" + std::to_string(world_to_reference_tVec.at<double>(0, 0)), cv::Point(20, 510), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
  cv::putText(source_image, "reference_y:" + std::to_string(world_to_reference_tVec.at<double>(1, 0)), cv::Point(20, 550), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
  cv::putText(source_image, "reference_z:" + std::to_string(world_to_reference_tVec.at<double>(2, 0)), cv::Point(20, 610), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
  cv::putText(source_image, "mine_reference_pitch" + std::to_string(reference_pitch_), cv::Point(20, 660), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
  cv::putText(source_image, "mine_reference_yaw" + std::to_string(reference_yaw_), cv::Point(20, 710), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
  cv::putText(source_image, "mine_reference_roll" + std::to_string(reference_roll_), cv::Point(20, 760), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
  cv::putText(source_image, "stabilization_state:" + ((stable_frame_count > 20) ? std::string("STABLE") : std::string("UNSTABLE")), cv::Point(20, 800), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 255, 255), 2);
  if (show_debug_windows_) {
    cv::imshow("result", source_image);
    cv::waitKey(1);
  }

  geometry_msgs::msg::PoseStamped pose_msg;
  pose_msg.header.stamp = this->now();
  pose_msg.header.frame_id = "base_link";
  pose_msg.pose.position.x = reference_x / 1000.0;
  pose_msg.pose.position.y = reference_y / 1000.0;
  pose_msg.pose.position.z = reference_z / 1000.0;
  tf2::Quaternion q;
  q.setRPY(reference_roll / 180.0 * M_PI, -reference_pitch / 180.0 * M_PI, -reference_yaw / 180.0 * M_PI);
  pose_msg.pose.orientation.x = q.x();
  pose_msg.pose.orientation.y = q.y();
  pose_msg.pose.orientation.z = q.z();
  pose_msg.pose.orientation.w = q.w();

  if (std::abs(last_frame_pose.position.x - pose_msg.pose.position.x) < 0.01 &&
      std::abs(last_frame_pose.position.y - pose_msg.pose.position.y) < 0.01 &&
      std::abs(last_frame_pose.position.z - pose_msg.pose.position.z) < 0.01)
  {
    stable_frame_count += 1;
  } else {
    stable_frame_count = 0;
  }

  msg_interfaces::msg::SlotState current_slot_state;
  current_slot_state.pose = pose_msg;
  current_slot_state.slot_stabled = static_cast<int8_t>(stable_frame_count > 10);
  last_frame_pose = pose_msg.pose;
  slot_state_publisher->publish(current_slot_state);

  msg_interfaces::msg::SlotState sucker_goal;
  sucker_goal.pose.header.stamp = pose_msg.header.stamp;
  sucker_goal.pose.header.frame_id = "base_link";
  sucker_goal.slot_stabled = static_cast<int8_t>(stable_frame_count > 50);
  sucker_goal.pose.pose.position.x = reference_x_ / 1000.0;
  sucker_goal.pose.pose.position.y = reference_y_ / 1000.0;
  sucker_goal.pose.pose.position.z = reference_z_ / 1000.0;
  tf2::Quaternion q_;
  q_.setRPY(reference_roll_ / 180.0 * M_PI, -reference_pitch_ / 180.0 * M_PI, -reference_yaw_ / 180.0 * M_PI);
  sucker_goal.pose.pose.orientation.x = q_.x();
  sucker_goal.pose.pose.orientation.y = q_.y();
  sucker_goal.pose.pose.orientation.z = q_.z();
  sucker_goal.pose.pose.orientation.w = q_.w();
  sucker_goal_publisher->publish(sucker_goal);

  sensor_msgs::msg::Image::SharedPtr processed_image_msg =
    cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", source_image).toImageMsg();
  image_publisher->publish(*processed_image_msg);
}

cv::Point2f front_sign_detector::computeCentroid(const std::vector<candidateContour>& candidates)
{
  if (candidates.empty()) {
    return cv::Point2f(0.0f, 0.0f);
  }
  cv::Point2f centroid(0.0f, 0.0f);
  for (const candidateContour& candidate : candidates) {
    centroid.x += candidate.corner.x;
    centroid.y += candidate.corner.y;
  }
  centroid.x /= static_cast<float>(candidates.size());
  centroid.y /= static_cast<float>(candidates.size());
  return centroid;
}

bool front_sign_detector::compareByRelativeAngle(
  const candidateContour& a,
  const candidateContour& b,
  const cv::Point2f& ref_center)
{
  const float angleA = std::atan2(a.corner.y - ref_center.y, a.corner.x - ref_center.x);
  const float angleB = std::atan2(b.corner.y - ref_center.y, b.corner.x - ref_center.x);
  return angleA < angleB;
}

RCLCPP_COMPONENTS_REGISTER_NODE(front_sign_detector)
