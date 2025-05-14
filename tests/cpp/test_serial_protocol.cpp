#include "serial_port/serial_protocol.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace {
bool near(double a, double b, double tol = 1e-6) {
  return std::abs(a - b) <= tol;
}

bool isHostLittleEndian() {
  const uint16_t probe = 0x0102;
  uint8_t bytes[2]{};
  std::memcpy(bytes, &probe, sizeof(probe));
  return bytes[0] == 0x02 && bytes[1] == 0x01;
}
}  // namespace

int main() {
  using serial_protocol::decodeJointStatePayload;
  using serial_protocol::encodeJointStatePacket;
  using serial_protocol::kCanonicalJointNames;
  using serial_protocol::kPacketHeader;
  using serial_protocol::kPacketSize;
  using serial_protocol::kPacketTail;
  using serial_protocol::kPayloadSize;
  using serial_protocol::kTwoPi;
  using serial_protocol::serializePacket;

  // 0. Exact packed struct layout checks matching original 14-byte MCU protocol
  static_assert(sizeof(joint_states_for_send) == 14, "TX struct must be 14 bytes");
  static_assert(offsetof(joint_states_for_send, header) == 0);
  static_assert(offsetof(joint_states_for_send, yaw_joint_1) == 1);
  static_assert(offsetof(joint_states_for_send, pitch_joint_1) == 3);
  static_assert(offsetof(joint_states_for_send, pitch_joint_2) == 5);
  static_assert(offsetof(joint_states_for_send, roll_joint_1) == 7);
  static_assert(offsetof(joint_states_for_send, pitch_joint_3) == 9);
  static_assert(offsetof(joint_states_for_send, roll_joint_2) == 11);
  static_assert(offsetof(joint_states_for_send, tail) == 13);

  static_assert(sizeof(joint_states_) == 14, "RX struct must be 14 bytes");
  static_assert(offsetof(joint_states_, mode) == 0);
  static_assert(offsetof(joint_states_, yaw_joint_1) == 2);
  static_assert(offsetof(joint_states_, pitch_joint_1) == 4);
  static_assert(offsetof(joint_states_, pitch_joint_2) == 6);
  static_assert(offsetof(joint_states_, roll_joint_1) == 8);
  static_assert(offsetof(joint_states_, pitch_joint_3) == 10);
  static_assert(offsetof(joint_states_, roll_joint_2) == 12);

  // PENDING: Live MCU wire endianness is inferred from original memcpy() +
  // standard ARM Cortex-M/STM32 little-endian layout; verify on hardware.
  assert(isHostLittleEndian());

  // 1. Golden TX Packet Test #1 (dyadic fractions of 2*pi, shuffled joint names)
  // Expected int16 counts (sign * radians / 2pi * counts_per_rev):
  //   yaw_joint_1   = +1000 (0x03E8 -> E8 03)
  //   pitch_joint_1 = -2000 (0xF830 -> 30 F8)
  //   pitch_joint_2 = -3000 (0xF448 -> 48 F4)  [sign -]
  //   roll_joint_1  = +4000 (0x0FA0 -> A0 0F)  [sign -]
  //   pitch_joint_3 =  -500 (0xFE0C -> 0C FE)  [sign -, 8192/rev]
  //   roll_joint_2  = +1024 (0x0400 -> 00 04)  [sign +, 8192/rev]
  const std::vector<std::string> g1_names = {
    "pitch_joint_3", "yaw_joint_1", "roll_joint_2",
    "pitch_joint_2", "roll_joint_1", "pitch_joint_1",
  };
  const std::vector<double> g1_positions = {
    kTwoPi * 500.0 / 8192.0,     // pitch_joint_3
    kTwoPi * 1000.0 / 65536.0,   // yaw_joint_1
    kTwoPi * 1024.0 / 8192.0,    // roll_joint_2
    kTwoPi * 3000.0 / 65536.0,   // pitch_joint_2
    -kTwoPi * 4000.0 / 65536.0,  // roll_joint_1
    -kTwoPi * 2000.0 / 65536.0,  // pitch_joint_1
  };
  const std::array<uint8_t, kPacketSize> g1_expected = {
    0xFF,
    0xE8, 0x03,  // yaw_joint_1   = +1000
    0x30, 0xF8,  // pitch_joint_1 = -2000
    0x48, 0xF4,  // pitch_joint_2 = -3000
    0xA0, 0x0F,  // roll_joint_1  = +4000
    0x0C, 0xFE,  // pitch_joint_3 = -500
    0x00, 0x04,  // roll_joint_2  = +1024
    0xFE,
  };
  joint_states_for_send tx_g1{};
  std::string err;
  assert(encodeJointStatePacket(g1_names, g1_positions, tx_g1, &err));
  assert(serializePacket(tx_g1) == g1_expected);

  // 2. Golden TX Packet Test #2 (quarter-turn angles in canonical order)
  constexpr double kPi = kTwoPi / 2.0;
  const std::vector<std::string> canonical(
    kCanonicalJointNames.begin(), kCanonicalJointNames.end());
  const std::vector<double> g2_positions = {
    kPi / 4.0, -kPi / 4.0, kPi / 2.0, -kPi / 2.0, kPi / 2.0, -kPi / 2.0,
  };
  const std::array<uint8_t, kPacketSize> g2_expected = {
    0xFF,
    0x00, 0x20,  // yaw_joint_1   = +8192
    0x00, 0xE0,  // pitch_joint_1 = -8192
    0x00, 0xC0,  // pitch_joint_2 = -16384
    0x00, 0x40,  // roll_joint_1  = +16384
    0x00, 0xF8,  // pitch_joint_3 = -2048
    0x00, 0xF8,  // roll_joint_2  = -2048
    0xFE,
  };
  joint_states_for_send tx_g2{};
  assert(encodeJointStatePacket(canonical, g2_positions, tx_g2, &err));
  assert(serializePacket(tx_g2) == g2_expected);

  // 3. Golden RX Payload Test (fixed raw 14-byte MCU payload)
  // mode=2, yaw=+8192, pitch1=-8192, pitch2=-16384, roll1=+16384, pitch3=-2048,
  // roll2=+10240 (10240 % 8192 == 2048 -> +pi/2)
  const std::array<uint8_t, kPayloadSize> rx_golden = {
    0x02, 0x00,  // mode          = 2
    0x00, 0x20,  // yaw_joint_1   = +8192  -> +pi/4
    0x00, 0xE0,  // pitch_joint_1 = -8192  -> -pi/4
    0x00, 0xC0,  // pitch_joint_2 = -16384 -> +pi/2
    0x00, 0x40,  // roll_joint_1  = +16384 -> -pi/2
    0x00, 0xF8,  // pitch_joint_3 = -2048  -> +pi/2
    0x00, 0x28,  // roll_joint_2  = +10240 -> (10240 % 8192) -> +pi/2
  };
  std::vector<std::string> out_names;
  std::vector<double> out_pos;
  int16_t mode = 0;
  decodeJointStatePayload(rx_golden, out_names, out_pos, &mode);
  assert(mode == 2);
  assert(out_names == canonical);
  assert(near(out_pos[0], kPi / 4.0));
  assert(near(out_pos[1], -kPi / 4.0));
  assert(near(out_pos[2], kPi / 2.0));
  assert(near(out_pos[3], -kPi / 2.0));
  assert(near(out_pos[4], kPi / 2.0));
  assert(near(out_pos[5], kPi / 2.0));

  // 4. Round-trip with shuffled input joint names
  std::vector<std::string> shuffled_names = {
    "roll_joint_2", "pitch_joint_3", "yaw_joint_1",
    "roll_joint_1", "pitch_joint_2", "pitch_joint_1",
  };
  std::vector<double> shuffled_positions = {
    0.5, -0.4, 0.25, -0.3, 0.8, -0.2,
  };
  joint_states_for_send tx{};
  assert(encodeJointStatePacket(shuffled_names, shuffled_positions, tx, &err));
  assert(tx.header == kPacketHeader);
  assert(tx.tail == kPacketTail);

  joint_states_ rx{};
  rx.mode = 3;
  rx.yaw_joint_1 = tx.yaw_joint_1;
  rx.pitch_joint_1 = tx.pitch_joint_1;
  rx.pitch_joint_2 = tx.pitch_joint_2;
  rx.roll_joint_1 = tx.roll_joint_1;
  rx.pitch_joint_3 = tx.pitch_joint_3;
  rx.roll_joint_2 = tx.roll_joint_2;
  std::array<uint8_t, kPayloadSize> raw{};
  std::memcpy(raw.data(), &rx, kPayloadSize);

  decodeJointStatePayload(raw, out_names, out_pos, &mode);
  assert(mode == 3);
  assert(near(out_pos[0], 0.25, 1e-3));
  assert(near(out_pos[1], -0.2, 1e-3));
  assert(near(out_pos[2], 0.8, 1e-3));
  assert(near(out_pos[3], -0.3, 1e-3));
  assert(near(out_pos[4], -0.4, 1e-3));
  assert(near(out_pos[5], 0.5, 1e-3));

  // 5. Reject missing joint / length mismatch / duplicate / NaN
  assert(!encodeJointStatePacket({"yaw_joint_1"}, {0.1, 0.2}, tx, &err));
  assert(!encodeJointStatePacket({"yaw_joint_1"}, {0.1}, tx, &err));
  assert(!encodeJointStatePacket(
    {"yaw_joint_1", "yaw_joint_1", "pitch_joint_2", "roll_joint_1", "pitch_joint_3", "roll_joint_2"},
    {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}, tx, &err));
  assert(!encodeJointStatePacket(
    shuffled_names, {0.1, 0.2, std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 0.0}, tx, &err));

  // 6. Verify clamping does not overflow int16_t
  assert(encodeJointStatePacket(
    shuffled_names, {100.0, -100.0, 100.0, -100.0, 100.0, -100.0}, tx, &err));
  assert(tx.yaw_joint_1 == std::numeric_limits<int16_t>::max());
  assert(tx.pitch_joint_2 == std::numeric_limits<int16_t>::min());

  std::cout << "test_serial_protocol PASSED\n";
  return 0;
}
