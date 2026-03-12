#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "interfaces/msg/gimbal_state.hpp"
#include "interfaces/msg/target.hpp"
#include "protocol.hpp"
#include "rclcpp/rclcpp.hpp"
#include "serial_port.hpp"
#include "std_msgs/msg/header.hpp"

using namespace std::chrono_literals;

class SerialNode : public rclcpp::Node {
 public:
  SerialNode() : Node("serial_node") {
    this->declare_parameter("port", "/dev/ttyUSB0");
    this->declare_parameter("baudrate", 115200);
    this->declare_parameter("read_port_period_ms", 10);

    _port = this->get_parameter("port").as_string();
    _baudrate = this->get_parameter("baudrate").as_int();
    _read_port_period_ms = this->get_parameter("read_port_period_ms").as_int();

    gimbal_state_pub = this->create_publisher<interfaces::msg::GimbalState>(
        "/gimbal_state", 10);
    target_position_sub = this->create_subscription<interfaces::msg::Target>(
        "/target", 10,
        std::bind(&SerialNode::targetCallback, this, std::placeholders::_1));
    _timer = this->create_wall_timer(
        std::chrono::milliseconds(_read_port_period_ms),
        std::bind(&SerialNode::readSerialCallback, this));

    if (!_serial.openPort(_port, _baudrate)) {
      RCLCPP_ERROR(this->get_logger(), "Fail to open the serial port");
    } else {
      RCLCPP_INFO(this->get_logger(), "Serial opened: %s , baudrate: %d",
                  _port.c_str(), _baudrate);
    }
  };

  //两个回调函数, 追踪到目标回调， 接收到云台信息回调；
 private:
  void targetCallback(const interfaces::msg::Target::SharedPtr msg) {
    //把得到的目标位置封包成协议帧
    const std::vector<uint8_t> frame =
        serial::packTargetFrame(msg->yaw, msg->pitch);
    //协议帧里面就是一堆字节， 这里算读写到的帧的字节数
    const int writtenBytes = _serial.writeBytes(frame);
    if (writtenBytes < 0) {
      RCLCPP_ERROR(this->get_logger(), "Serial port write fail");
      return;
    }

    RCLCPP_INFO(this->get_logger(),
                "send target position: yaw = %.2f, pitch = %.2f", msg->yaw,
                msg->pitch);
  }

  void readSerialCallback() {
    std::vector<uint8_t> newBytes = _serial.readExist();
    if (!newBytes.empty()) {
      rx_buffer.insert(rx_buffer.end(), newBytes.begin(), newBytes.end());
    }
    //解包云台发送回来的信息
    auto result = serial::parseStateFrame(rx_buffer);
    if (!result.has_value()) {
      return;
    }

    interfaces::msg::GimbalState msg;
    msg.yaw = result->yaw;
    msg.pitch = result->pitch;
    msg.tracking = true;

    msg.header.stamp = this->now();
    gimbal_state_pub->publish(msg);
    RCLCPP_INFO(
        this->get_logger(),
        "Receive Gimbal State: yaw = %.2f, pitch = %.2f, stamp: %d.%09u",
        msg.yaw, msg.pitch, msg.header.stamp.sec, msg.header.stamp.nanosec);
  }

  //成员变量
 private:
  std::string _port;           //串口名称
  int _baudrate{};             //波特率
  int _read_port_period_ms{};  //读取周期

  serial::SerialPort _serial;  //串口
  std::vector<uint8_t> rx_buffer;
  rclcpp::Publisher<interfaces::msg::GimbalState>::SharedPtr
      gimbal_state_pub;  //云台角度发送给其他节点， 作为publisher
  rclcpp::Subscription<interfaces::msg::Target>::SharedPtr
      target_position_sub;  //接收其他节点发送过来的目标方块位置，
                            //作为topic的subscriber
  rclcpp::TimerBase::SharedPtr _timer;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SerialNode>());
  rclcpp::shutdown();
}