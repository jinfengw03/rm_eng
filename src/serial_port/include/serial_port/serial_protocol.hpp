#ifndef SERIAL_PORT_SERIAL_PROTOCOL_HPP
#define SERIAL_PORT_SERIAL_PROTOCOL_HPP

#include "serial_port/RMEngJointState.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

namespace serial_protocol {

inline constexpr uint8_t kPacketHeader = 0xFF;
inline constexpr uint8_t kPacketTail = 0xFE;
inline constexpr std::size_t kPacketSize = sizeof(joint_states_for_send);
inline constexpr std::size_t kPayloadSize = sizeof(joint_states_);
inline constexpr double kTwoPi = 6.28318530717958647692;

inline constexpr std::array<const char*, 6> kCanonicalJointNames = {
  "yaw_joint_1",
  "pitch_joint_1",
  "pitch_joint_2",
  "roll_joint_1",
  "pitch_joint_3",
  "roll_joint_2",
};

inline int16_t angleToInt16(double radians, double counts_per_rev, double sign) {
  const double raw = sign * (radians / kTwoPi) * counts_per_rev;
  const double rounded = std::llround(raw);
  const double clamped = std::clamp(
    rounded,
    static_cast<double>(std::numeric_limits<int16_t>::min()),
    static_cast<double>(std::numeric_limits<int16_t>::max()));
  return static_cast<int16_t>(clamped);
}

inline bool encodeJointStatePacket(
  const std::vector<std::string>& names,
  const std::vector<double>& positions,
  joint_states_for_send& out_packet,
  std::string* err_msg = nullptr)
{
  if (names.size() != positions.size()) {
    if (err_msg) {
      *err_msg = "JointState name/position length mismatch";
    }
    return false;
  }

  std::unordered_map<std::string, double> lookup;
  lookup.reserve(names.size());
  for (std::size_t i = 0; i < names.size(); ++i) {
    if (!std::isfinite(positions[i])) {
      if (err_msg) {
        *err_msg = "Non-finite position for joint '" + names[i] + "'";
      }
      return false;
    }
    if (lookup.find(names[i]) != lookup.end()) {
      if (err_msg) {
        *err_msg = "Duplicate joint name '" + names[i] + "'";
      }
      return false;
    }
    lookup.emplace(names[i], positions[i]);
  }

  auto get_joint = [&](const char* name, double& value) -> bool {
    const auto it = lookup.find(name);
    if (it == lookup.end()) {
      if (err_msg) {
        *err_msg = std::string("Missing required joint '") + name + "'";
      }
      return false;
    }
    value = it->second;
    return true;
  };

  double yaw1 = 0.0, pitch1 = 0.0, pitch2 = 0.0;
  double roll1 = 0.0, pitch3 = 0.0, roll2 = 0.0;
  if (!get_joint("yaw_joint_1", yaw1) ||
      !get_joint("pitch_joint_1", pitch1) ||
      !get_joint("pitch_joint_2", pitch2) ||
      !get_joint("roll_joint_1", roll1) ||
      !get_joint("pitch_joint_3", pitch3) ||
      !get_joint("roll_joint_2", roll2))
  {
    return false;
  }

  out_packet.header = kPacketHeader;
  out_packet.yaw_joint_1 = angleToInt16(yaw1, 65536.0, 1.0);
  out_packet.pitch_joint_1 = angleToInt16(pitch1, 65536.0, 1.0);
  out_packet.pitch_joint_2 = angleToInt16(pitch2, 65536.0, -1.0);
  out_packet.roll_joint_1 = angleToInt16(roll1, 65536.0, -1.0);
  out_packet.pitch_joint_3 = angleToInt16(pitch3, 8192.0, -1.0);
  out_packet.roll_joint_2 = angleToInt16(roll2, 8192.0, 1.0);
  out_packet.tail = kPacketTail;
  return true;
}

inline std::array<uint8_t, kPacketSize> serializePacket(const joint_states_for_send& packet) {
  std::array<uint8_t, kPacketSize> bytes{};
  std::memcpy(bytes.data(), &packet, kPacketSize);
  return bytes;
}

inline void decodeJointStatePayload(
  const std::array<uint8_t, kPayloadSize>& raw,
  std::vector<std::string>& out_names,
  std::vector<double>& out_positions,
  int16_t* out_mode = nullptr)
{
  joint_states_ state{};
  std::memcpy(&state, raw.data(), kPayloadSize);

  if (out_mode) {
    *out_mode = state.mode;
  }

  out_names.assign(kCanonicalJointNames.begin(), kCanonicalJointNames.end());
  out_positions.resize(kCanonicalJointNames.size());
  out_positions[0] = static_cast<double>(state.yaw_joint_1) / 65536.0 * kTwoPi;
  out_positions[1] = static_cast<double>(state.pitch_joint_1) / 65536.0 * kTwoPi;
  out_positions[2] = -static_cast<double>(state.pitch_joint_2) / 65536.0 * kTwoPi;
  out_positions[3] = -static_cast<double>(state.roll_joint_1) / 65536.0 * kTwoPi;
  out_positions[4] = -static_cast<double>(state.pitch_joint_3) / 8192.0 * kTwoPi;
  out_positions[5] = static_cast<double>(state.roll_joint_2 % 8192) / 8192.0 * kTwoPi;
}

}  // namespace serial_protocol

#endif  // SERIAL_PORT_SERIAL_PROTOCOL_HPP
