#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace serial {
class SerialPort {
public:
  SerialPort() = default;
  ~SerialPort();
  //向操作系统申请访问串口， 调用私有configurePort来设置通信规则
  bool openPort(const std::string &device, int baudrate);
  //硬件断连
  void closePort();
  //判断是否打开
  bool isOpen() const;
  int writeBytes(const std::vector<uint8_t> &Bytedata);
  //检查缓冲区， 读取收集到的最新数据
  std::vector<uint8_t> readExist();

private:
  int fd_ = -1; //串口
  bool configurePort(int baudrate);
};

} // namespace serial