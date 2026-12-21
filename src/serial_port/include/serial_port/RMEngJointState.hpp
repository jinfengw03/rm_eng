#ifndef RM_ENG_JOINT_STATE_HPP
#define RM_ENG_JOINT_STATE_HPP

#include <cstdint>

struct __attribute__((packed)) joint_states_for_send {
  uint8_t header;
  int16_t yaw_joint_1;
  int16_t pitch_joint_1;
  int16_t pitch_joint_2;
  int16_t roll_joint_1;
  int16_t pitch_joint_3;
  int16_t roll_joint_2;
  uint8_t tail;
};

struct __attribute__((packed)) joint_states_ {
  int16_t mode;
  int16_t yaw_joint_1;
  int16_t pitch_joint_1;
  int16_t pitch_joint_2;
  int16_t roll_joint_1;
  int16_t pitch_joint_3;
  int16_t roll_joint_2;
};

static_assert(sizeof(joint_states_for_send) == 14, "joint_states_for_send must be 14 bytes");
static_assert(sizeof(joint_states_) == 14, "joint_states_ must be 14 bytes");

#endif  // RM_ENG_JOINT_STATE_HPP
