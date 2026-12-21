#include "mine_detector/mine_detector.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <vector>

mine_detector::mine_detector(const rclcpp::NodeOptions& options)
: Node("mine_detector", options)
{
  image_topic_ = this->declare_parameter<std::string>("image_topic", "/camera1/image_raw");
  payload_topic_ = this->declare_parameter<std::string>("payload_topic", "/payload_state");
  object_id_ = this->declare_parameter<std::string>("object_id", "mine_cube");
  attach_link_ = this->declare_parameter<std::string>("attach_link", "roll_link_2");
  mine_side_length_m_ = this->declare_parameter<double>("mine_side_length_m", 0.224);
  conf_threshold_ = static_cast<float>(this->declare_parameter<double>("conf_threshold", 0.5));
  nms_threshold_ = static_cast<float>(this->declare_parameter<double>("nms_threshold", 0.4));
  stable_frame_threshold_ = static_cast<int>(
    this->declare_parameter<int64_t>("stable_frame_threshold", 5));
  stability_position_tolerance_m_ =
    this->declare_parameter<double>("stability_position_tolerance_m", 0.01);
  auto_detach_on_loss_ = this->declare_parameter<bool>("auto_detach_on_loss", false);
  loss_frame_threshold_ = static_cast<int>(
    this->declare_parameter<int64_t>("loss_frame_threshold", 15));
  show_debug_windows_ = this->declare_parameter<bool>("show_debug_windows", false);

  const auto cam_xyz = this->declare_parameter<std::vector<double>>(
    "camera_to_ee_xyz", {0.0, 0.0, 0.0});
  const auto cam_rpy = this->declare_parameter<std::vector<double>>(
    "camera_to_ee_rpy_rad", {0.0, 0.0, 0.0});
  if (cam_xyz.size() == 3 && cam_rpy.size() == 3) {
    const auto q = mine_pose_utils::rpyToQuaternion(cam_rpy[0], cam_rpy[1], cam_rpy[2]);
    ee_to_cam_ = mine_pose_utils::RigidTransform{
      cam_xyz[0], cam_xyz[1], cam_xyz[2], q[0], q[1], q[2], q[3]};
  } else {
    RCLCPP_WARN(
      this->get_logger(),
      "camera_to_ee_xyz/camera_to_ee_rpy_rad must have length 3; using identity extrinsic");
  }

  camera_matrix_ = cv::Mat::eye(3, 3, CV_64F);
  dist_coeffs_ = cv::Mat::zeros(5, 1, CV_64F);

  loadModel();
  loadCameraCalibration();

  payload_state_publisher_ =
    this->create_publisher<msg_interfaces::msg::PayloadState>(payload_topic_, rclcpp::QoS(10));

  image_subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
    image_topic_,
    rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::Image::SharedPtr msg) {
      imageCallback(msg);
    });

  RCLCPP_INFO(
    this->get_logger(),
    "mine_detector ready (side_length=%.3fm, image_topic=%s, payload_topic=%s)",
    mine_side_length_m_, image_topic_.c_str(), payload_topic_.c_str());
}

void mine_detector::loadModel()
{
  std::string default_model_path;
  try {
    default_model_path =
      ament_index_cpp::get_package_share_directory("mine_detector") + "/best.onnx";
  } catch (const std::exception& e) {
    RCLCPP_WARN(this->get_logger(), "Failed to resolve mine_detector share directory: %s", e.what());
  }
  const std::string model_path = this->declare_parameter<std::string>("model_path", default_model_path);
  if (model_path.empty()) {
    RCLCPP_ERROR(this->get_logger(), "No ONNX model_path provided");
    return;
  }

  try {
    model_ = cv::dnn::readNetFromONNX(model_path);
    if (model_.empty()) {
      RCLCPP_ERROR(this->get_logger(), "Failed to load ONNX model from '%s'", model_path.c_str());
      return;
    }
    RCLCPP_INFO(this->get_logger(), "Loaded ONNX model from '%s'", model_path.c_str());
  } catch (const cv::Exception& e) {
    RCLCPP_ERROR(this->get_logger(), "Error loading ONNX model '%s': %s", model_path.c_str(), e.what());
  }
}

void mine_detector::loadCameraCalibration()
{
  std::string default_cal_path;
  try {
    default_cal_path =
      ament_index_cpp::get_package_share_directory("mine_detector") + "/config/camera.yaml";
  } catch (const std::exception& e) {
    RCLCPP_WARN(this->get_logger(), "Failed to resolve camera config path: %s", e.what());
  }
  const std::string cal_path =
    this->declare_parameter<std::string>("camera_config_path", default_cal_path);
  if (cal_path.empty()) {
    RCLCPP_WARN(this->get_logger(), "No camera_config_path provided; using identity intrinsics");
    return;
  }

  try {
    const YAML::Node config = YAML::LoadFile(cal_path);
    const YAML::Node cam_node = config["camera_matrix"];
    const YAML::Node cam_data = (cam_node && cam_node["data"]) ? cam_node["data"] : cam_node;
    if (cam_data && cam_data.IsSequence() && cam_data.size() == 9) {
      for (int i = 0; i < 9; ++i) {
        camera_matrix_.at<double>(i) = cam_data[i].as<double>();
      }
    } else {
      RCLCPP_WARN(this->get_logger(), "Invalid camera_matrix in '%s'", cal_path.c_str());
    }

    YAML::Node dist_node;
    if (config["distortion_coeff"]) {
      dist_node = config["distortion_coeff"];
    } else if (config["distortion_coefficients"]) {
      dist_node = config["distortion_coefficients"];
    }
    const YAML::Node dist_data =
      (dist_node && dist_node.IsMap() && dist_node["data"]) ? dist_node["data"] : dist_node;
    if (dist_data && dist_data.IsSequence() && dist_data.size() >= 4) {
      dist_coeffs_ = cv::Mat::zeros(static_cast<int>(dist_data.size()), 1, CV_64F);
      for (std::size_t i = 0; i < dist_data.size(); ++i) {
        dist_coeffs_.at<double>(static_cast<int>(i)) = dist_data[i].as<double>();
      }
    }
    RCLCPP_INFO(this->get_logger(), "Loaded camera calibration from '%s'", cal_path.c_str());
  } catch (const std::exception& e) {
    RCLCPP_WARN(
      this->get_logger(), "Failed to load camera calibration '%s': %s", cal_path.c_str(), e.what());
  }
}

std::vector<mine_pose_utils::Detection> mine_detector::detectROI(const cv::Mat& image)
{
  if (model_.empty() || image.empty()) {
    return {};
  }

  try {
    cv::Mat blob = cv::dnn::blobFromImage(
      image, 1.0 / 255.0, cv::Size(input_size_, input_size_), cv::Scalar(), true, false);
    model_.setInput(blob);

    std::vector<cv::Mat> outputs;
    model_.forward(outputs, model_.getUnconnectedOutLayersNames());
    if (outputs.empty() || outputs[0].empty()) {
      return {};
    }

    const cv::Mat& output = outputs[0];
    if (output.dims != 3 || output.type() != CV_32F) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Unexpected ONNX output dims=%d type=%d (expected 3D CV_32F [1,5,8400])",
        output.dims, output.type());
      return {};
    }

    return mine_pose_utils::decodeYolov8SingleClass(
      reinterpret_cast<const float*>(output.data),
      output.size[1],
      output.size[2],
      input_size_,
      input_size_,
      image.cols,
      image.rows,
      conf_threshold_,
      nms_threshold_);
  } catch (const cv::Exception& e) {
    RCLCPP_ERROR(this->get_logger(), "ONNX detection error: %s", e.what());
    return {};
  }
}

bool mine_detector::estimateMinePoseInRoi(
  cv::Mat& image,
  const mine_pose_utils::Rect2i& roi_in,
  mine_pose_utils::RigidTransform& out_ee_mine)
{
  mine_pose_utils::Rect2i roi{};
  if (!mine_pose_utils::clampRoiToImage(roi_in, image.cols, image.rows, roi)) {
    return false;
  }

  cv::Rect cv_roi(roi.x, roi.y, roi.width, roi.height);
  cv::Mat roi_mat = image(cv_roi);

  cv::Mat gray;
  cv::cvtColor(roi_mat, gray, cv::COLOR_BGR2GRAY);
  cv::GaussianBlur(gray, gray, cv::Size(5, 5), 0);
  cv::Mat binary;
  cv::adaptiveThreshold(
    gray, binary, 255, cv::ADAPTIVE_THRESH_GAUSSIAN_C, cv::THRESH_BINARY_INV, 11, 2);

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(binary, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  if (contours.empty()) {
    return false;
  }

  std::size_t best_idx = 0;
  double best_area = 0.0;
  for (std::size_t i = 0; i < contours.size(); ++i) {
    const double area = cv::contourArea(contours[i]);
    if (area > best_area) {
      best_area = area;
      best_idx = i;
    }
  }
  if (best_area < 100.0) {
    return false;
  }

  std::vector<cv::Point> approx;
  cv::approxPolyDP(contours[best_idx], approx, 0.04 * cv::arcLength(contours[best_idx], true), true);

  std::vector<mine_pose_utils::Point2D> corners;
  if (approx.size() == 4) {
    for (const auto& pt : approx) {
      corners.push_back({static_cast<double>(pt.x + roi.x), static_cast<double>(pt.y + roi.y)});
    }
  } else {
    const cv::RotatedRect rect = cv::minAreaRect(contours[best_idx]);
    cv::Point2f box_pts[4];
    rect.points(box_pts);
    for (int i = 0; i < 4; ++i) {
      corners.push_back({
        static_cast<double>(box_pts[i].x + roi.x),
        static_cast<double>(box_pts[i].y + roi.y)});
    }
  }

  if (!mine_pose_utils::orderQuadCornersClockwise(corners)) {
    return false;
  }

  const float half = static_cast<float>(0.5 * mine_side_length_m_);
  const std::vector<cv::Point3f> object_points = {
    cv::Point3f(-half, -half, 0.0f),
    cv::Point3f(half, -half, 0.0f),
    cv::Point3f(half, half, 0.0f),
    cv::Point3f(-half, half, 0.0f),
  };
  const std::vector<cv::Point2f> image_points = {
    cv::Point2f(static_cast<float>(corners[0].x), static_cast<float>(corners[0].y)),
    cv::Point2f(static_cast<float>(corners[1].x), static_cast<float>(corners[1].y)),
    cv::Point2f(static_cast<float>(corners[2].x), static_cast<float>(corners[2].y)),
    cv::Point2f(static_cast<float>(corners[3].x), static_cast<float>(corners[3].y)),
  };

  cv::Mat rvec, tvec;
  bool pnp_ok = cv::solvePnP(
    object_points, image_points, camera_matrix_, dist_coeffs_, rvec, tvec, false, cv::SOLVEPNP_IPPE_SQUARE);
  if (!pnp_ok) {
    pnp_ok = cv::solvePnP(
      object_points, image_points, camera_matrix_, dist_coeffs_, rvec, tvec, false, cv::SOLVEPNP_SQPNP);
  }
  if (!pnp_ok) {
    return false;
  }

  cv::Mat rmat;
  cv::Rodrigues(rvec, rmat);
  tf2::Matrix3x3 tf_rot(
    rmat.at<double>(0, 0), rmat.at<double>(0, 1), rmat.at<double>(0, 2),
    rmat.at<double>(1, 0), rmat.at<double>(1, 1), rmat.at<double>(1, 2),
    rmat.at<double>(2, 0), rmat.at<double>(2, 1), rmat.at<double>(2, 2));
  tf2::Quaternion tf_q;
  tf_rot.getRotation(tf_q);
  tf_q.normalize();

  const mine_pose_utils::RigidTransform face_in_cam{
    tvec.at<double>(0),
    tvec.at<double>(1),
    tvec.at<double>(2),
    tf_q.x(), tf_q.y(), tf_q.z(), tf_q.w(),
  };
  const auto cube_in_cam = mine_pose_utils::facePoseToCubeCenter(face_in_cam, mine_side_length_m_);
  out_ee_mine = mine_pose_utils::cameraCubePoseToEndEffector(ee_to_cam_, cube_in_cam);

  cv::rectangle(image, cv_roi, cv::Scalar(255, 0, 0), 2);
  for (const auto& pt : image_points) {
    cv::circle(image, pt, 4, cv::Scalar(0, 255, 0), -1);
  }
  return true;
}

void mine_detector::publishPayloadState(
  bool attached,
  const mine_pose_utils::RigidTransform& ee_mine)
{
  msg_interfaces::msg::PayloadState msg;
  msg.attached = attached;
  msg.object_id = object_id_;
  msg.attach_link = attach_link_;
  msg.side_length = mine_side_length_m_;
  msg.pose_in_link.position.x = ee_mine.x;
  msg.pose_in_link.position.y = ee_mine.y;
  msg.pose_in_link.position.z = ee_mine.z;
  msg.pose_in_link.orientation.x = ee_mine.qx;
  msg.pose_in_link.orientation.y = ee_mine.qy;
  msg.pose_in_link.orientation.z = ee_mine.qz;
  msg.pose_in_link.orientation.w = ee_mine.qw;
  payload_state_publisher_->publish(msg);
  payload_currently_attached_ = attached;
}

void mine_detector::imageCallback(const sensor_msgs::msg::Image::SharedPtr& msg)
{
  try {
    cv::Mat frame = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8)->image;
    if (frame.empty()) {
      return;
    }

    const auto detections = detectROI(frame);
    bool pose_found = false;
    mine_pose_utils::RigidTransform ee_mine{};

    if (!detections.empty()) {
      pose_found = estimateMinePoseInRoi(frame, detections.front().box, ee_mine);
    }

    if (pose_found) {
      consecutive_miss_count_ = 0;
      if (has_last_pose_) {
        const double dist = std::hypot(
          std::hypot(ee_mine.x - last_pose_.x, ee_mine.y - last_pose_.y),
          ee_mine.z - last_pose_.z);
        if (dist <= stability_position_tolerance_m_) {
          stable_frame_count_++;
        } else {
          stable_frame_count_ = 1;
        }
      } else {
        stable_frame_count_ = 1;
      }
      last_pose_ = ee_mine;
      has_last_pose_ = true;

      if (stable_frame_count_ >= stable_frame_threshold_) {
        publishPayloadState(true, ee_mine);
      }
    } else {
      stable_frame_count_ = 0;
      consecutive_miss_count_++;
      if (auto_detach_on_loss_ && payload_currently_attached_ &&
          consecutive_miss_count_ >= loss_frame_threshold_)
      {
        publishPayloadState(false, mine_pose_utils::RigidTransform{});
        has_last_pose_ = false;
      }
    }

    if (show_debug_windows_) {
      cv::imshow("Mine Detector", frame);
      cv::waitKey(1);
    }
  } catch (const cv::Exception& e) {
    RCLCPP_ERROR(this->get_logger(), "CV error: %s", e.what());
  } catch (const std::exception& e) {
    RCLCPP_ERROR(this->get_logger(), "Error: %s", e.what());
  }
}

RCLCPP_COMPONENTS_REGISTER_NODE(mine_detector)
