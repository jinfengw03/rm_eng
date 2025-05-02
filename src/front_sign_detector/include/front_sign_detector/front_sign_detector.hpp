#ifndef FRONT_SIGN_DETECTOR_HPP
#define FRONT_SIGN_DETECTOR_HPP

#define RED 0
#define BLUE 1
#define LEFT_ORIENTATION 0
#define RIGHT_ORIENTATION 1

#include "front_sign_detector/sign_geometry.hpp"

#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <msg_interfaces/msg/slot_state.hpp>
#include <opencv4/opencv2/opencv.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2/LinearMath/Quaternion.h>

#include <algorithm>
#include <string>
#include <vector>

class front_sign_detector : public rclcpp::Node {
public:
  explicit front_sign_detector(const rclcpp::NodeOptions& options);

private:
  struct candidateContour {
    std::vector<cv::Point> contour;
    double area = 0.0;
    cv::Point2f corner;
    candidateContour() = default;
    explicit candidateContour(const std::vector<cv::Point>& c) : contour(c) {}
  };

  void imageCallback(const sensor_msgs::msg::Image::SharedPtr& msg);
  void processImage(const cv::Mat& image);
  void selectContours();
  void getCorners();
  void solveAngle();
  OnSetParametersCallbackHandle::SharedPtr params_callback_handle_;
  rcl_interfaces::msg::SetParametersResult parametersCallback(
    const std::vector<rclcpp::Parameter>& parameters);
  bool compareByRelativeAngle(
    const candidateContour& a,
    const candidateContour& b,
    const cv::Point2f& center);
  cv::Point2f computeCentroid(const std::vector<candidateContour>& candidates);

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscription;
  rclcpp::Publisher<msg_interfaces::msg::SlotState>::SharedPtr sucker_goal_publisher;
  rclcpp::Publisher<msg_interfaces::msg::SlotState>::SharedPtr slot_state_publisher;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_publisher;
  geometry_msgs::msg::Pose last_frame_pose;
  int stable_frame_count = 0;
  cv::Mat CameraMatrix;
  cv::Mat DistCoeffs;
  cv::Mat source_image;
  cv::Mat processed_image;
  std::string image_topic_ = "/camera1/image_raw";
  bool show_debug_windows_ = false;
  bool enable_corner_smoothing_ = true;
  double corner_smoothing_alpha_ = 0.4;
  bool detect_color = false;
  int redThreshold = 100;
  int blueThreshold = 80;
  double minArea = 1000.0;
  double maxArea = 10000.0;
  double minSmallSquareArea = 300.0;
  double maxSmallSquareArea = 1000.0;
  bool found = false;
  cv::Mat rVec;
  cv::Mat tVec;

  // PENDING: Historical extrinsic offsets & rotation convention/units are unverified.
  double camera_to_reference_x_offset = 179.54;
  double camera_to_reference_y_offset = -290.66;
  double camera_to_reference_z_offset = 68.47;
  double camera_to_reference_roll = 0.0;
  double camera_to_reference_pitch = 0.0;
  double camera_to_reference_yaw = 0.0;

  std::vector<candidateContour> corners;
  std::vector<sign_geometry::Point2D> lastFrameCorners_;
  bool has_last_frame_corners_ = false;
  cv::Point2f center;
  std::vector<cv::Point2f> currentFrameSmallSquares;
  std::vector<cv::Point2f> lastFrameSmallSquares;

  class UnionFind {
  public:
    explicit UnionFind(int size) {
      parent.resize(size);
      rank.resize(size, 0);
      for (int i = 0; i < size; ++i) {
        parent[i] = i;
      }
    }

    int find(int x) {
      if (parent[x] != x) {
        parent[x] = find(parent[x]);
      }
      return parent[x];
    }

    void unite(int x, int y) {
      int rootX = find(x);
      int rootY = find(y);
      if (rootX != rootY) {
        if (rank[rootX] < rank[rootY]) {
          parent[rootX] = rootY;
        } else if (rank[rootX] > rank[rootY]) {
          parent[rootY] = rootX;
        } else {
          parent[rootY] = rootX;
          rank[rootX]++;
        }
      }
    }

    bool same(int x, int y) {
      return find(x) == find(y);
    }

  private:
    std::vector<int> parent;
    std::vector<int> rank;
  };
};

#endif  // FRONT_SIGN_DETECTOR_HPP
