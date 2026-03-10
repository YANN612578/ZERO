#include "../include/protocol.hpp"

namespace serial {
int16_t angleToInt16(float angle) {
  return static_cast<int16_t>(angle * 100.0f);
}
float int16ToAngle(int16_t val) { return static_cast<float>(val) / 100.0f; }

uint16_t crc16(const std::vector<uint8_t> &data) {
  uint16_t crc = 0xFFFF;
  for (uint8_t byte : data) {
    crc ^= byte;
    for (int i = 0; i < 8; ++i) {
      if (crc & 0x0001) {
        crc = (crc >> 1) ^ 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

//上位机数据封包
std::vector<uint8_t> packTargetFrame(float yaw, float pitch) {
  std::vector<uint8_t> frame;

  const int16_t yaw_int16 = angleToInt16(yaw);
  const int16_t pitch_int16 = angleToInt16(pitch);

  const uint8_t yaw_low = static_cast<uint8_t>(yaw_int16 & 0xFF);
  const uint8_t yaw_high = static_cast<uint8_t>((yaw_int16 >> 8) & 0xFF);
  const uint8_t pitch_low = static_cast<uint8_t>(pitch_int16 & 0xFF);
  const uint8_t pitch_high = static_cast<uint8_t>((pitch_int16 >> 8) & 0xFF);

  frame.push_back(SOF1); //帧头1
  frame.push_back(SOF2); //帧头2
  frame.push_back(0x05); // Len

  frame.push_back(yaw_low);
  frame.push_back(yaw_high);
  frame.push_back(pitch_low);
  frame.push_back(pitch_high);

  std::vector<uint8_t> crc_data(frame.begin() + 2, frame.end());
  const uint16_t crc = crc16(crc_data);

  frame.push_back(static_cast<uint8_t>(crc & 0xFF));
  frame.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));

  return frame;
}

std::optional<gimbalAngle> parseStateFrame(std::vector<uint8_t> &buffer) {
  //队列校验 如果不是帧头就开始往外丢
  while (buffer.size() > 10) {
    if (buffer[0] != SOF1 || buffer[0] != SOF2) {
      buffer.erase(buffer.begin());
      continue;
    }

    const uint8_t len = buffer[2];
    const size_t fullSize = 2 + 1 + len + 2;
    //两个帧头 + 长度 + len（命令字+data） + CRC校验两位

    if (buffer.size() < fullSize) {
      //未满足就置空
      return std::nullopt;
    }

    const uint8_t command = buffer[3];
    if (command != static_cast<uint8_t>(Command::getState)) {
      buffer.erase(buffer.begin(), buffer.begin() + fullSize);
      continue;
    }

    std::vector<uint8_t> crc_data(buffer.begin() + 2,
                                  buffer.begin() + 2 + 1 + len);
    const uint16_t crc_calc = crc16(crc_data);

    const uint16_t crc_receive =
        static_cast<uint16_t>(buffer[fullSize - 2]) |
        (static_cast<uint16_t>(buffer[fullSize - 1]) << 8);

    if (crc_calc != crc_receive) {
      buffer.erase(buffer.begin());
      continue;
    }

    const uint8_t yaw_low = buffer[4];
    const uint8_t yaw_high = buffer[5];
    const uint8_t pitch_low = buffer[6];
    const uint8_t pitch_high = buffer[7];

    const uint16_t yaw_int16 =
        static_cast<int16_t>(static_cast<uint16_t>(yaw_high) << 8 | yaw_low);
    const uint16_t pitch_int16 = static_cast<int16_t>(
        static_cast<uint16_t>(pitch_high) << 8 | pitch_low);

    gimbalAngle gimbal_angles;
    gimbal_angles.pitch = int16ToAngle(pitch_int16);
    gimbal_angles.yaw = int16ToAngle(yaw_int16);
    return gimbal_angles;
  }

  return std::nullopt;
}

} // namespace serial