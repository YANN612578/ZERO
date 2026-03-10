#include "serial_port.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <iostream>

namespace serial {
//匿名命名空间
namespace {
speed_t transBaud(int baudrate) {
  switch (baudrate) {
    case 9600:
      return B9600;
    case 19200:
      return B19200;
    case 38400:
      return B38400;
    case 57600:
      return B57600;
    case 115200:
      return B115200;
    case 230400:
      return B230400;
    default:
      return B115200;
  }
}
}  // namespace

SerialPort::~SerialPort() { closePort(); }
//打开串口
bool SerialPort::openPort(const std::string &device, int baudrate) {
  fd_ = open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  //检查是否打开
  if (fd_ < 0) {
    std::cerr << "Fail to Open the serial driver" << std::endl;
    return false;
  }

  if (!configurePort(baudrate)) {
    closePort();
    return false;
  }
  return true;
}void SerialPort::closePort()
{
    if (fd_ >= 0)
    {
        close(fd_);
        fd_ = -1;
    }
}



bool SerialPort::configurePort(int baudrate) {
  struct termios tty {};

  if (tcgetattr(fd_, &tty)) {
    std::cerr << "tcgetattr failed:" << std::strerror(errno) << std::endl;
    return false;
  }

  cfsetispeed(&tty, transBaud(baudrate));
  cfsetospeed(&tty, transBaud(baudrate));

  tty.c_cflag &= ~PARENB;  // no parity，关闭奇偶校验，即8N1的N
  tty.c_cflag &= ~CSTOPB;  //清除使用 2 个停止位,表示：使用 1 个停止位
  tty.c_cflag &=
      ~CSIZE;  //先把原来关于“数据位长度”的那几位清空，防止和后面的设置冲突

  tty.c_cflag |= CS8;  // 8bit
  tty.c_cflag |= CREAD | CLOCAL;
  //开启接收功能，如果不设置，串口可能不能正常接收数据
  //不去管什么载波检测、调制解调器状态这些，把串口当普通本地设备用，忽略 modem
  //控制线，认为本地直接连接

  tty.c_lflag = 0;
  //关闭规范模式、回显、信号处理等高级终端功能，也就是把串口设置成原始模式的一部分
  tty.c_oflag = 0;  //发送出去的数据不要经过额外加工，原样输出
  tty.c_iflag = 0;  //接收到的数据不要做特殊解释，原样接收

  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;  //无超时等待
  //非阻塞式立即返回
  // 也就是调用 read(fd_, buf, len) 时：
  // 如果当前串口缓冲区里有数据，就返回实际读到的字节数
  // 如果没有数据，就立刻返回，不等待

  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    std::cerr << "tcsetattr failed: " << std::strerror(errno) << std::endl;
    return false;
  }

  return true;
}

bool SerialPort::isOpen() const { return fd_ > 0; }

int SerialPort::writeBytes(const std::vector<uint8_t> &Bytedata) {
  if (fd_ < 0) {
    return -1;
  }

  return static_cast<int>(write(fd_, Bytedata.data(), Bytedata.size()));
}

std::vector<uint8_t> SerialPort::readExist() {
  std::vector<uint8_t> output;
  if (fd_ < 0) {
    return output;
  }
  //临时缓冲区， 最多先一次从串口读256字节
  uint8_t buf[256];

  //从串口里面读出来的字节数
  const int n = static_cast<int>(read(fd_, buf, sizeof(buf)));

  if (n > 0) {
    output.insert(output.end(), buf, buf + n);
    //如果读到了n字节就把字节追加到output的末尾；
  }
  return output;
}
}  // namespace serial