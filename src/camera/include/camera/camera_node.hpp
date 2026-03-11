#pragma once

#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"

class cameraNode : public rclcpp::Node {
 public:
  cameraNode();
  ~cameraNode();

 private:
  void declareParameters();
  void getParameters();
  bool openCamera();
  void setupCameraInfo();
  void timerCallback();

 private:
  std::string device;
  int width;
  int height;
  int fps;
  //   std::string frame_id;

  std::vector<double> camera_matrix;
  std::vector<double> dist_coeffs;

  cv::VideoCapture cap;

  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr cameraInfo_pub;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr img_pub;
  sensor_msgs::msg::CameraInfo cameraInfo;

  rclcpp::TimerBase::SharedPtr timer;
};