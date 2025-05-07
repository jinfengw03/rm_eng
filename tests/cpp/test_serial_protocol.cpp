#include "serial_port/serial_protocol.hpp"

#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace {
bool near(double a, double b, double tol = 1e-3) {
  return std::abs(a - b) <= tol;
}
}  // namespace

int main() {
  using serial_protocol::decodeJointStatePayload;
  using serial_protocol::encodeJointStatePacket;
  using serial_protocol::kCanonicalJointNames;
  using serial_protocol::kPacketHeader;
  using serial_protocol::kPacketTail;
  using serial_protocol::kPayloadSize;
  using serial_protocol::serializePacket;

  // 1. Round-trip with shuffled input joint names (verifies name-based mapping)
  std::vector<std::string> shuffled_names = {
    "roll_joint_2", "pitch_joint_3", "yaw_joint_1",
    "roll_joint_1", "pitch_joint_2", "pitch_joint_1",
  };
  std::vector<double> shuffled_positions = {
    0.5, -0.4, 0.25, -0.3, 0.8, -0.2,
  };
  joint_states_for_send tx{};
  std::string err;
  assert(encodeJointStatePacket(shuffled_names, shuffled_positions, tx, &err));
  assert(tx.header == kPacketHeader);
  assert(tx.tail == kPacketTail);

  const auto bytes = serializePacket(tx);
  assert(bytes.size() == 14);
  assert(bytes.front() == kPacketHeader);
  assert(bytes.back() == kPacketTail);

  // Build matching MCU feedback payload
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

  std::vector<std::string> out_names;
  std::vector<double> out_pos;
  int16_t mode = 0;
  decodeJointStatePayload(raw, out_names, out_pos, &mode);
  assert(mode == 3);
  assert(out_names.size() == 6);
  for (std::size_t i = 0; i < 6; ++i) {
    assert(out_names[i] == kCanonicalJointNames[i]);
  }
  assert(near(out_pos[0], 0.25));   // yaw_joint_1
  assert(near(out_pos[1], -0.2));   // pitch_joint_1
  assert(near(out_pos[2], 0.8));    // pitch_joint_2
  assert(near(out_pos[3], -0.3));   // roll_joint_1
  assert(near(out_pos[4], -0.4));   // pitch_joint_3
  assert(near(out_pos[5], 0.5));    // roll_joint_2

  // 2. Reject missing joint / length mismatch / duplicate / NaN
  assert(!encodeJointStatePacket({"yaw_joint_1"}, {0.1, 0.2}, tx, &err));
  assert(!encodeJointStatePacket({"yaw_joint_1"}, {0.1}, tx, &err));
  assert(!encodeJointStatePacket(
    {"yaw_joint_1", "yaw_joint_1", "pitch_joint_2", "roll_joint_1", "pitch_joint_3", "roll_joint_2"},
    {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}, tx, &err));
  assert(!encodeJointStatePacket(
    shuffled_names, {0.1, 0.2, std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 0.0}, tx, &err));

  // 3. Verify clamping does not overflow int16_t
  assert(encodeJointStatePacket(
    shuffled_names, {100.0, -100.0, 100.0, -100.0, 100.0, -100.0}, tx, &err));
  assert(tx.yaw_joint_1 == std::numeric_limits<int16_t>::max());
  assert(tx.pitch_joint_2 == std::numeric_limits<int16_t>::min());

  std::cout << "test_serial_protocol PASSED\n";
  return 0;
}
