#pragma once

#include <opencv2/opencv.hpp>
#include <string>
#include <vector>
#include "std_msgs/msg/float32_multi_array.hpp"

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

class cameraNode : public rclcpp::Node {
 public:
  cameraNode();
  ~cameraNode();

 private:
  void declareParameters();  //声明节点参数
  void getParameters();      //从yaml中读取真正参数
  bool openCamera();         //判断是否打开相机
  void timerCallback();      //定时器

 private:
  std::string device;
  std::string pixel_format;
  int width;
  int height;
  int fps;

  int auto_exposure;
  double exposure;
  double brightness;
  double contrast;
  double gain;
  double wb_temp;
  double saturation;

  std::string frame_id;

  std::vector<double> camera_matrix;
  std::vector<double> dist_coeffs;

  cv::VideoCapture cap;

  // rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr img_pub;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr data_pub;

  rclcpp::TimerBase::SharedPtr timer;
};