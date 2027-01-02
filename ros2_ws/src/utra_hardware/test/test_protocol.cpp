#include "ethernet.hpp"

#include <gtest/gtest.h>

#include <bit>
#include <cmath>

namespace utra_hardware
{
namespace
{
void set_float(Bytes &bytes, size_t offset, float value)
{
  const auto bits = std::bit_cast<uint32_t>(value);
  for (int i = 0; i < 4; ++i) {
    bytes[offset + i] = (bits >> (i * 8)) & 0xff;
  }
}

TEST(Status, ReadsAllFieldsAndRejectsTruncatedOrBadScans)
{
  Bytes bytes{89, 0, 6, 1, 2, 0x3f, 1, 0, 0, 0x33, 0, 0, 0, 0, 8, 0x15, 2};
  bytes.resize(89);
  for (int i = 0; i < 18; ++i) set_float(bytes, 17 + 4 * i, i - 7.5f);
  const auto report = decode_status(bytes);
  EXPECT_EQ(report.motion_status, 1);
  EXPECT_EQ(report.motion_mode, 2);
  EXPECT_EQ(report.mt_brake, 0x13f);
  EXPECT_EQ(report.mt_able, 0x33);
  EXPECT_EQ(report.war_code, 8);
  EXPECT_EQ(report.cmd_num, 0x215);
  EXPECT_DOUBLE_EQ(report.q[5], -2.5);
  EXPECT_DOUBLE_EQ(report.tcp[0], -1.5);
  EXPECT_DOUBLE_EQ(report.tau[5], 9.5);
  for (size_t n = 0; n < bytes.size(); ++n) {
    EXPECT_THROW(decode_status(std::span(bytes).first(n)), std::runtime_error);
  }
  for (auto offset : {17, 45, 85}) {
    auto bad = bytes;
    bad[13] = 40;
    set_float(bad, offset, NAN);
    EXPECT_THROW(decode_status(bad), std::runtime_error);
    set_float(bad, offset, INFINITY);
    EXPECT_THROW(decode_status(bad), std::runtime_error);
  }
  bytes[2] = 7;
  EXPECT_THROW(decode_status(bytes), std::runtime_error);
  bytes[2] = 6;
  bytes[0] = 80;
  EXPECT_THROW(decode_status(bytes), std::runtime_error);
}

TEST(Config, DistinguishesUnavailableRotationLimitsFromCorruption)
{
  Bytes bytes(80);
  bytes[0] = 80;
  set_float(bytes, 10, NAN);
  set_float(bytes, 14, NAN);
  set_float(bytes, 18, 0.5f);
  bytes[78] = 3;
  bytes[79] = 100;
  auto config = decode_config(bytes);
  EXPECT_FLOAT_EQ(config.values[4], 0.5f);
  EXPECT_EQ(config.collision, 3);
  EXPECT_EQ(config.teach, 100);
  set_float(bytes, 18, NAN);
  EXPECT_THROW(decode_config(bytes), std::runtime_error);
}

TEST(Utrc, MatchesSdkGoldenFramesAndRejectsErrorReplies)
{
  EXPECT_EQ(crc16(Bytes{'1','2','3','4','5','6','7','8','9'}), 0x4b37);
  EXPECT_EQ(encode(Opcode::state, 4), (Bytes{0xaa, 0x55, 2, 0xa5, 4, 0xf6, 0x87}));
  EXPECT_EQ(encode(Opcode::state, 3), (Bytes{0xaa, 0x55, 2, 0xa5, 3, 0xb7, 0x45}));
  const Bytes ack{0x55, 0xaa, 1, 0xa5, 0xf0, 0x23};
  EXPECT_NO_THROW(decode_reply(ack, Opcode::state));
  EXPECT_NO_THROW(decode_reply(Bytes{0x55, 0xaa, 5, 0xb8, 0, 0, 0, 0, 0x2f, 0x4c}, Opcode::movej));
  EXPECT_THROW(decode_reply(ack, Opcode::mode), std::runtime_error);
  EXPECT_THROW(decode_reply(Bytes{0x55, 0xaa, 0x81, 0xa5, 0x91, 0xe3}, Opcode::state),
               std::runtime_error);
  for (size_t i = 0; i < ack.size(); ++i) {
    auto corrupt = ack;
    corrupt[i] ^= 1;
    EXPECT_THROW(decode_reply(corrupt, Opcode::state), std::runtime_error);
  }
}

TEST(Utrc, UsesBigEndianFloatsAndOpcodeLengths)
{
  std::array<float, 10> values{1, -2, 0, 0, 0, 0, 0.25f, 0.5f, 0, 5};
  const auto nine = std::span(values).first(9);
  const auto move = encode(Opcode::movej, nine);
  EXPECT_EQ(Bytes(move.begin(), move.begin() + 12),
            (Bytes{0xaa, 0x55, 37, 0xb8, 0x3f, 0x80, 0, 0, 0xc0, 0, 0, 0}));
  EXPECT_EQ(encode(Opcode::line, nine).size(), 42u);
  EXPECT_EQ(encode(Opcode::lineb, values).size(), 46u);
  EXPECT_THROW(encode(Opcode::lineb, nine), std::invalid_argument);
  values[5] = NAN;
  EXPECT_THROW(encode(Opcode::movej, nine), std::invalid_argument);
  EXPECT_THROW(encode(Opcode::collision, 6), std::invalid_argument);
  EXPECT_THROW(encode(Opcode::teach, 79), std::invalid_argument);
  EXPECT_THROW(encode(Opcode::mode, 3), std::invalid_argument);
}

TEST(CommandPort, RefusesNonMockEndpointsBeforeConnecting)
{
  EXPECT_THROW(CommandPort("192.0.2.1"), std::invalid_argument);
  EXPECT_THROW(CommandPort("localhost"), std::invalid_argument);
}
}  // namespace
}  // namespace utra_hardware
