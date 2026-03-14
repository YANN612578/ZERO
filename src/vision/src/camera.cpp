#include "vision/camera.hpp"

#include <cctype>
#include <chrono>
#include <iostream>
#include <opencv2/opencv.hpp>

namespace vision {
Camera::Camera(const cameraConfig& config) : config(config){};
Camera::~Camera() { close(); }

bool Camera::open() {
  close();  //先把前面的资源释放掉， 防止造成读取混乱；
  bool confirm = false;

  if (!config.device.empty()) {
    confirm = cap.open(config.device, cv::CAP_V4L2);
  }

  if (!confirm) {
    std::cerr << "Couldn't open the camera" << std::endl;
    return false;
  }

  if (!applyConfiguration()) {
    std::cerr << "Some Params couldn't  config as yaml" << std::endl;
  }

  std::cout << " Camera opened successfully.\n"
            << "  device       : " << config.device << "\n"
            << "  width        : "
            << static_cast<int>(cap.get(cv::CAP_PROP_FRAME_WIDTH)) << "\n"
            << "  height       : "
            << static_cast<int>(cap.get(cv::CAP_PROP_FRAME_HEIGHT)) << "\n"
            << "  fps          : " << cap.get(cv::CAP_PROP_FPS) << "\n"
            << "  pixel_format : " << config.pixel_format << std::endl;

  return true;
}

void Camera::close() {
  if (cap.isOpened()) {
    cap.release();
  }
}

bool Camera::read(cv::Mat& frame) {
  if (!cap.isOpened()) {
    std::cerr << "Camera Not found" << std::endl;
    return false;
  }
  if (!cap.read(frame)) {
    std::cerr << "Frame not found" << std::endl;
  }

  if (frame.empty()) {
    std::cerr << "Frame is empty" << std::endl;
  }
}

bool Camera::readFrame(CameraFrame& frame) {
  if (!read(frame.image)) {
    return false;
  }

  frame.frame_id = config.frame_id;
  frame.timestamp_sec = nowSec();
  return true;
}

bool Camera::applyConfiguration() {
  if (!cap.isOpened()) {
    return false;
  }

  bool confirm = true;

  // 1. 设置像素格式
  if (!config.pixel_format.empty()) {
    int fourcc = parseFourCC(config.pixel_format);
    if (fourcc == 0) {
      std::cerr << "[CameraReader] Invalid pixel format: "
                << config.pixel_format << std::endl;
      confirm = false;
    } else if (!cap.set(cv::CAP_PROP_FOURCC, static_cast<double>(fourcc))) {
      std::cerr << "[CameraReader] Failed to set pixel format: "
                << config.pixel_format << std::endl;
      confirm = false;
    }
  }

  // 2. 分辨率和帧率
  if (config.width > 0 &&
      !cap.set(cv::CAP_PROP_FRAME_WIDTH, static_cast<double>(config.width))) {
    std::cerr << "[CameraReader] Failed to set width: " << config.width
              << std::endl;
    confirm = false;
  }

  if (config.height > 0 &&
      !cap.set(cv::CAP_PROP_FRAME_HEIGHT, static_cast<double>(config.height))) {
    std::cerr << "[CameraReader] Failed to set height: " << config.height
              << std::endl;
    confirm = false;
  }

  if (config.fps > 0 &&
      !cap.set(cv::CAP_PROP_FPS, static_cast<double>(config.fps))) {
    std::cerr << "[CameraReader] Failed to set fps: " << config.fps
              << std::endl;
    confirm = false;
  }

  // 3. 曝光
  if (!cap.set(cv::CAP_PROP_AUTO_EXPOSURE,
               static_cast<double>(config.auto_exposure))) {
    std::cerr << "[CameraReader] Failed to set auto_exposure: "
              << config.auto_exposure << std::endl;
    confirm = false;
  }

  if (config.exposure >= 0.0 &&
      !cap.set(cv::CAP_PROP_EXPOSURE, config.exposure)) {
    std::cerr << "[CameraReader] Failed to set exposure: " << config.exposure
              << std::endl;
    confirm = false;
  }

  // 4. 图像参数
  if (config.brightness >= 0.0 &&
      !cap.set(cv::CAP_PROP_BRIGHTNESS, config.brightness)) {
    std::cerr << "[CameraReader] Failed to set brightness: "
              << config.brightness << std::endl;
    confirm = false;
  }

  if (config.contrast >= 0.0 &&
      !cap.set(cv::CAP_PROP_CONTRAST, config.contrast)) {
    std::cerr << "[CameraReader] Failed to set contrast: " << config.contrast
              << std::endl;
    confirm = false;
  }

  if (config.gain >= 0.0 && !cap.set(cv::CAP_PROP_GAIN, config.gain)) {
    std::cerr << "[CameraReader] Failed to set gain: " << config.gain
              << std::endl;
    confirm = false;
  }

  if (config.wb_temp >= 0.0) {
    cap.set(cv::CAP_PROP_AUTO_WB, 0.0);
    if (!cap.set(cv::CAP_PROP_WB_TEMPERATURE, config.wb_temp)) {
      std::cerr << "[CameraReader] Failed to set wb_temp: " << config.wb_temp
                << std::endl;
      confirm = false;
    }
  }

  if (config.saturation >= 0.0 &&
      !cap.set(cv::CAP_PROP_SATURATION, config.saturation)) {
    std::cerr << "[CameraReader] Failed to set saturation: "
              << config.saturation << std::endl;
    confirm = false;
  }

  return confirm;
}

int Camera::parseFourCC(const std::string& fourcc_str) const {
  if (fourcc_str.size() != 4) {
    return 0;
  }

  return cv::VideoWriter::fourcc(fourcc_str[0], fourcc_str[1], fourcc_str[2],
                                 fourcc_str[3]);
}

double Camera::nowSec() const {
  using Clock = std::chrono::steady_clock;
  const auto now = Clock::now().time_since_epoch();
  return std::chrono::duration<double>(now).count();
}
}  // namespace vision
