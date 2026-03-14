#pragma once
#include <opencv2/opencv.hpp>
#include <string>

namespace vision {
struct cameraConfig {
  std::string device = "0";
  int width = 640;
  int height = 480;
  int fps = 30;

  std::string pixel_format = "YUYV";  // 常见: "YUYV" / "MJPG"

  int auto_exposure = 1;
  double exposure = 100.0;  // <0 表示不设置
  double brightness = 20.0;
  double contrast = -1.0;
  double gain = 0.0;
  double wb_temp = 4500.0;
  double saturation = 50.0;

  std::string frame_id = "camera_frame";
};

//图像数据
struct CameraFrame {
  cv::Mat image;
  std::string frame_id;
  double timestamp_sec = 0.0;  //时间戳
};

class Camera {
 public:
  explicit Camera(const cameraConfig& config);
  ~Camera();

  bool open();                         //开相机
  void close();                        //释放资源
  bool isOpened() const;               //外包接口（状态查询）
  bool read(cv::Mat& frame);           //只读图像
  bool readFrame(CameraFrame& frame);  //读图像附带时间戳

  //函数
 private:
  bool applyConfiguration();                             //写配置参数
  int parseFourCC(const std::string& fourcc_str) const;  // YUYV转格式编码
  double nowSec() const;                                 //获取当前时间戳

  //变量
 private:
  cameraConfig config;
  cv::VideoCapture cap;

  int actual_width = 0;
  int actual_height = 0;
  double actual_fps = 0.0;
};

}  // namespace vision
