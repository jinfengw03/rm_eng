#ifndef BUILD_MINE_DETECTOR_HPP
#define BUILD_MINE_DETECTOR_HPP

#include "mine_detector/mine_pose_utils.hpp"

#include <cv_bridge/cv_bridge.h>
#include <msg_interfaces/msg/payload_state.hpp>
#include <opencv2/dnn.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <string>
#include <vector>

class mine_detector : public rclcpp::Node {
public:
  explicit mine_detector(const rclcpp::NodeOptions& options);

private:
  void loadModel();
  void loadCameraCalibration();
  std::vector<mine_pose_utils::Detection> detectROI(const cv::Mat& image);
  bool estimateMinePoseInRoi(
    cv::Mat& image,
    const mine_pose_utils::Rect2i& roi,
    mine_pose_utils::RigidTransform& out_ee_mine);
  void publishPayloadState(bool attached, const mine_pose_utils::RigidTransform& ee_mine);
  void imageCallback(const sensor_msgs::msg::Image::SharedPtr& msg);

  cv::dnn::Net model_;
  cv::Mat camera_matrix_;
  cv::Mat dist_coeffs_;

  std::string image_topic_{"/camera1/image_raw"};
  std::string payload_topic_{"/payload_state"};
  std::string object_id_{"mine_cube"};
  std::string attach_link_{"roll_link_2"};
  double mine_side_length_m_{0.224};
  float conf_threshold_{0.5f};
  float nms_threshold_{0.4f};
  int input_size_{640};
  int stable_frame_threshold_{5};
  double stability_position_tolerance_m_{0.01};
  bool auto_detach_on_loss_{false};
  int loss_frame_threshold_{15};
  bool show_debug_windows_{false};

  mine_pose_utils::RigidTransform ee_to_cam_{};
  bool has_last_pose_{false};
  mine_pose_utils::RigidTransform last_pose_{};
  int stable_frame_count_{0};
  int consecutive_miss_count_{0};
  bool payload_currently_attached_{false};

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscription_;
  rclcpp::Publisher<msg_interfaces::msg::PayloadState>::SharedPtr payload_state_publisher_;
};

#endif  // BUILD_MINE_DETECTOR_HPP
