#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <stdexcept>
#include <vector>

namespace utra_hardware
{
using Bytes = std::vector<uint8_t>;
using Joints = std::array<double, 6>;
constexpr size_t status_size = 89;
constexpr size_t config_size = 80;

struct Status
{
  uint8_t motion_status{}, motion_mode{};
  uint32_t mt_brake{}, mt_able{};
  uint8_t err_code{}, war_code{};
  uint16_t cmd_num{};
  Joints q{}, tcp{}, tau{};

  bool idle() const { return (motion_status == 0 || motion_status == 2) && cmd_num == 0; }
  bool powered() const { return (mt_able & mt_brake & 0x3f) == 0x3f; }
};

struct Config
{
  std::array<float, 19> values{};
  uint8_t collision{}, teach{};
};

struct InvalidScan : std::runtime_error
{
  explicit InvalidScan(uint8_t code);
  uint8_t err_code;
};

Status decode_status(std::span<const uint8_t> frame);
Config decode_config(std::span<const uint8_t> frame);

enum class Opcode : uint8_t
{
  mode = 0x20, state = 0x25, line = 0x30, lineb = 0x31, movej = 0x38,
  collision = 0x47, teach = 0x48
};

uint16_t crc16(std::span<const uint8_t> bytes);
Bytes encode(Opcode op, uint8_t value);
Bytes encode(Opcode op, std::span<const float> values);
void decode_reply(std::span<const uint8_t> frame, Opcode expected);
}  // namespace utra_hardware
