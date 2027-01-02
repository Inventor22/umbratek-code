#include "protocol.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <stdexcept>
#include <string>

namespace utra_hardware
{
namespace
{
uint16_t le16(const uint8_t *p)
{
  return p[0] | (p[1] << 8);
}

uint32_t le32(const uint8_t *p)
{
  return le16(p) | (uint32_t{le16(p + 2)} << 16);
}

bool movement(Opcode op)
{
  return op == Opcode::movej || op == Opcode::line || op == Opcode::lineb;
}

Bytes packet(Opcode op, std::span<const uint8_t> payload)
{
  Bytes bytes{0xaa, 0x55, static_cast<uint8_t>(payload.size() + 1),
              static_cast<uint8_t>(0x80 | static_cast<uint8_t>(op))};
  bytes.insert(bytes.end(), payload.begin(), payload.end());
  const uint16_t crc = crc16(bytes);
  bytes.push_back(crc & 0xff);
  bytes.push_back(crc >> 8);
  return bytes;
}
}  // namespace

InvalidScan::InvalidScan(uint8_t code)
: std::runtime_error("non-finite status, err_code=" + std::to_string(code)), err_code(code)
{
}

Status decode_status(std::span<const uint8_t> frame)
{
  const auto *p = frame.data();
  if (frame.size() != status_size || le16(p) != status_size || p[2] != 6) {
    throw std::runtime_error("expected an 89-byte, six-axis status report");
  }
  Status s{p[3], p[4], le32(p + 5), le32(p + 9), p[13], p[14], le16(p + 15)};
  p += 17;
  for (auto *group : {&s.q, &s.tcp, &s.tau}) {
    for (double &value : *group) {
      value = std::bit_cast<float>(le32(p));
      if (!std::isfinite(value)) throw InvalidScan(s.err_code);
      p += 4;
    }
  }
  return s;
}

Config decode_config(std::span<const uint8_t> frame)
{
  if (frame.size() != config_size || le16(frame.data()) != config_size) {
    throw std::runtime_error("expected an 80-byte configuration report");
  }
  Config c;
  for (size_t i = 0; i < c.values.size(); ++i) {
    const float value = std::bit_cast<float>(le32(frame.data() + 2 + i * 4));
    // r21 sends NaN for the two unsupported rotational limits, even on a healthy scan.
    if (!std::isfinite(value) && !((i == 2 || i == 3) && std::isnan(value))) {
      throw std::runtime_error("invalid configuration field " + std::to_string(i));
    }
    c.values[i] = value;
  }
  c.collision = frame[78];
  c.teach = frame[79];
  return c;
}

uint16_t crc16(std::span<const uint8_t> bytes)
{
  uint16_t crc = 0xffff;
  for (uint8_t byte : bytes) {
    crc ^= byte;
    for (int i = 0; i < 8; ++i) {
      crc = (crc & 1) ? (crc >> 1) ^ 0xa001 : crc >> 1;
    }
  }
  return crc;
}

Bytes encode(Opcode op, uint8_t value)
{
  const bool valid =
    (op == Opcode::state && (value == 0 || value == 3 || value == 4)) ||
    (op == Opcode::mode && (value == 0 || value == 2)) ||
    (op == Opcode::collision && value <= 5) ||
    (op == Opcode::teach && (value == 0 || (value >= 80 && value <= 115)));
  if (!valid) {
    throw std::invalid_argument("unsupported Stage 7 register value");
  }
  return packet(op, {&value, 1});
}

Bytes encode(Opcode op, std::span<const float> values)
{
  if (!movement(op) || values.size() != (op == Opcode::lineb ? 10u : 9u)) {
    throw std::invalid_argument("wrong Stage 7 movement payload length");
  }
  Bytes bytes;
  for (float value : values) {
    if (!std::isfinite(value)) {
      throw std::invalid_argument("non-finite movement payload");
    }
    const auto bits = std::bit_cast<uint32_t>(value);
    for (int shift : {24, 16, 8, 0}) {
      bytes.push_back((bits >> shift) & 0xff);
    }
  }
  return packet(op, bytes);
}

void decode_reply(std::span<const uint8_t> frame, Opcode expected)
{
  if (frame.size() < 6 || frame.size() != (frame[2] & 0x7fu) + 5 ||
      frame[0] != 0x55 || frame[1] != 0xaa ||
      frame[3] != (0x80 | static_cast<uint8_t>(expected))) {
    throw std::runtime_error("mismatched UTRC write reply");
  }
  if (crc16(frame.first(frame.size() - 2)) != le16(frame.data() + frame.size() - 2)) {
    throw std::runtime_error("bad UTRC reply CRC");
  }
  if (frame[2] & 0x80) {
    throw std::runtime_error("controller refused UTRC write (state bit set)");
  }
  if (frame.size() != (movement(expected) ? 10u : 6u) ||
      !std::all_of(frame.begin() + 4, frame.end() - 2, [](uint8_t b) { return b == 0; })) {
    throw std::runtime_error("unexpected UTRC acknowledgement");
  }
}
}  // namespace utra_hardware
