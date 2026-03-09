#pragma once

#include <cstdint>
#include <optional>
#include <vector>

namespace serial {
constexpr uint8_t SOF1 = 0xAA;
constexpr uint8_t SOF2 = 0x55;

enum class Command : uint8_t { sendTarget = 0x01, getState = 0x02 };

struct gimbalAngle{
float pitch{};
float yaw{};
};

//角度转换
int16_t angleToInt16(float angle);
float int16ToAngle(int16_t val);
//CRC校验
uint16_t crc16(const std::vector<uint8_t>& data);

//上位机数据封包
std::vector<uint8_t> packTargetFrame(float yaw, float pitch);

//上位机解析云台， 解包
std::optional<gimbalAngle> parseStateFrame(std::vector<uint8_t>& buffer);


} // namespace serial