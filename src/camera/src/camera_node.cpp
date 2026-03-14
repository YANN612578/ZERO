#include "camera/camera_node.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"

#include "cv_bridge/cv_bridge.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"
using namespace std::chrono_literals;

cameraNode::cameraNode() : Node("camera_node") {
  declareParameters();
  getParameters();

  data_pub = this->create_publisher<std_msgs::msg::Float32MultiArray>("frame", 10);

  if (!openCamera()) {
    RCLCPP_ERROR(this->get_logger(), "Failed to open USB camera.");
    throw std::runtime_error("Failed to open camera");
  }

  auto period = std::chrono::milliseconds(33);
  timer = this->create_wall_timer(period,
                                  std::bind(&cameraNode::timerCallback, this));

  RCLCPP_INFO(this->get_logger(), "USB camera node started.");
}

cameraNode::~cameraNode(){};

void cameraNode::declareParameters() {
  this->declare_parameter<std::string>("device", "");
  this->declare_parameter<int>("width", 640);
  this->declare_parameter<int>("height", 480);
  this->declare_parameter<int>("fps", 30);
  this->declare_parameter<std::string>("frame_id", "camera_frame");
  this->declare_parameter<std::string>("pixel_format", "YUYV");
  this->declare_parameter<int>(" auto_exposure", 1);
  this->declare_parameter<double>("exposure", 180);
  this->declare_parameter<double>("brightness", 0);
  this->declare_parameter<double>("contrast", 30);
  this->declare_parameter<double>("gain", 0);
  this->declare_parameter<double>("wb_temp", 4500);
  this->declare_parameter<double>("saturation", 60);

  this->declare_parameter<std::vector<double>>(
      "camera_matrix",
      std::vector<double>{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0});

  this->declare_parameter<std::vector<double>>(
      "dist_coeffs", std::vector<double>{0.0, 0.0, 0.0, 0.0, 0.0});

}  //声明节点参数

void cameraNode::getParameters() {
  device = this->get_parameter("device").as_string();
  width = this->get_parameter("width").as_int();
  height = this->get_parameter("height").as_int();
  fps = this->get_parameter("fps").as_int();
  frame_id = this->get_parameter("frame_id").as_string();

  auto_exposure = this->get_parameter(" auto_exposure").as_int();
  exposure = this->get_parameter("exposure").as_double();
  brightness = this->get_parameter("brightness").as_double();
  contrast = this->get_parameter("contrast").as_double();
  gain = this->get_parameter("gain").as_double();
  wb_temp = this->get_parameter("wb_temp").as_double();
  saturation = this->get_parameter("saturation").as_double();

  camera_matrix = this->get_parameter("camera_matrix").as_double_array();
  dist_coeffs = this->get_parameter("dist_coeffs").as_double_array();
  pixel_format = this->get_parameter("pixel_format").as_string();

  if (device.empty()) {
    throw ::std::runtime_error("Not found device");
  }

  if (width <= 0 || height <= 0) {
    throw ::std::runtime_error(
        "Image error, width and height must be positive");
  }

  if (fps <= 0) {
    throw ::std::runtime_error("fps must be positive");
  }

  if (camera_matrix.size() != 9) {
    throw ::std::runtime_error("camera matrix must have 9 coeffs");
  }

  if (dist_coeffs.size() != 5) {
    throw ::std::runtime_error("distCoeffs must be 5");
  }

  RCLCPP_INFO(
      this->get_logger(),
      "get params: device: %s, width: %d, height: %d, fps: %d, frame_id: %s",
      device.c_str(), width, height, fps, frame_id.c_str());

}  //从yaml中读取真正参数

bool cameraNode::openCamera() {
  cap.open(device, cv::CAP_V4L2);

  if (!cap.isOpened()) {
    RCLCPP_ERROR(this->get_logger(), "Camera Not found");
    return false;
  }

  if (pixel_format == "YUYV") {
    cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('Y', 'U', 'Y', 'V'));
  } else if (pixel_format == "MJPG") {
    cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
  } else {
    RCLCPP_WARN(this->get_logger(),
                "Unsupported pixel_format: %s, use camera default format",
                pixel_format.c_str());
  }

  cap.set(cv::CAP_PROP_FPS, fps);
  cap.set(cv::CAP_PROP_FRAME_HEIGHT, height);
  cap.set(cv::CAP_PROP_FRAME_WIDTH, width);

  cap.set(cv::CAP_PROP_AUTO_EXPOSURE, auto_exposure);
  cap.set(cv::CAP_PROP_EXPOSURE, exposure);
  cap.set(cv::CAP_PROP_WB_TEMPERATURE, wb_temp);
  cap.set(cv::CAP_PROP_GAIN, gain);

  //成像参数
  cap.set(cv::CAP_PROP_CONTRAST, contrast);
  cap.set(cv::CAP_PROP_SATURATION, saturation);
  cap.set(cv::CAP_PROP_BRIGHTNESS, brightness);

  double actual_width = cap.get(cv::CAP_PROP_FRAME_WIDTH);
  double actual_height = cap.get(cv::CAP_PROP_FRAME_HEIGHT);
  double actual_fps = cap.get(cv::CAP_PROP_FPS);

  double actual_auto_exposure = cap.get(cv::CAP_PROP_AUTO_EXPOSURE);
  double actual_exposure = cap.get(cv::CAP_PROP_EXPOSURE);
  double actual_brightness = cap.get(cv::CAP_PROP_BRIGHTNESS);
  double actual_contrast = cap.get(cv::CAP_PROP_CONTRAST);
  double actual_gain = cap.get(cv::CAP_PROP_GAIN);
  double actual_wb_temp = cap.get(cv::CAP_PROP_WB_TEMPERATURE);
  double actual_saturation = cap.get(cv::CAP_PROP_SATURATION);

  double actual_fourcc = cap.get(cv::CAP_PROP_FOURCC);
  char fourcc_str[] = {
      static_cast<char>(static_cast<int>(actual_fourcc) & 0xFF),
      static_cast<char>((static_cast<int>(actual_fourcc) >> 8) & 0xFF),
      static_cast<char>((static_cast<int>(actual_fourcc) >> 16) & 0xFF),
      static_cast<char>((static_cast<int>(actual_fourcc) >> 24) & 0xFF), '\0'};

  RCLCPP_INFO(this->get_logger(),
              "Camera opened. Requested: %dx%d @ %d fps, Actual: %.0fx%.0f @ "
              "%.2f fps, format=%s",
              width, height, fps, actual_width, actual_height, actual_fps,
              fourcc_str);

  RCLCPP_INFO(this->get_logger(),
              "Camera controls: auto_exposure = %.2f, exposure = %.2f, "
              "brightness = %.2f, contrast = %.2f, gain = %.2f, "
              "wb_temp = %.2f, saturation = %.2f",
              actual_auto_exposure, actual_exposure, actual_brightness,
              actual_contrast, actual_gain, actual_wb_temp, actual_saturation);
  return true;
}  //判断是否打开相机
// void cameraNode::timerCallback() {
//   cv::Mat frame;
//   if (!cap.read(frame)) {
//     RCLCPP_WARN(this->get_logger(), "Failed to read frame");
//     return;
//   }

//   if (frame.empty()) {
//     RCLCPP_WARN(this->get_logger(), "Not read frame");
//     return;
//   }

//   RCLCPP_INFO_THROTTLE(
//     this->get_logger(), *this->get_clock(), 5000,
//     "Publishing camera frames...");
    
//   auto stamp = this->now();

//   auto msg =
//       cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", frame).toImageMsg();
//   msg->header.stamp = stamp;
//   msg->header.frame_id = frame_id;
//   img_pub->publish(*msg);
// }  //定时器

void cameraNode::timerCallback() {
  cv::Mat frame;
  if (!cap.read(frame)) {
    RCLCPP_WARN(this->get_logger(), "Failed to read frame");
    return;
  }

  if (frame.empty()) {
    RCLCPP_WARN(this->get_logger(), "Not read frame");
    return;
  }

  std_msgs::msg::Float32MultiArray msg;
  msg.data = {
      static_cast<float>(frame.cols),
      static_cast<float>(frame.rows),
      static_cast<float>(frame.channels())
  };

  data_pub->publish(msg);
}