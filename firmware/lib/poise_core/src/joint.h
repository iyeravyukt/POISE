// Joint identifiers shared by firmware and the laptop-side software.
#pragma once

#include <stdint.h>

namespace poise {

enum class JointId : uint8_t {
  Rail = 0,      // linear, metres
  Turret = 1,    // J0, yaw, radians
  Shoulder = 2,  // J1, radians
  Elbow = 3,     // J2 (belt driven from the shoulder), radians
  Wrist = 4,     // J3 (belt driven from the elbow), radians
};

constexpr uint8_t kNumJoints = 5;

inline constexpr uint8_t index(JointId id) { return static_cast<uint8_t>(id); }

// Converts between moteus output units (revolutions at the gearbox output)
// and joint units (radians). sign and offset come from the joint's zeroing
// procedure (docs/firmware-bringup.md).
//
// Not handled here: the belt coupling of the elbow and wrist. Those drives
// sit on the shoulder/elbow axes, so the joint angle also depends on the
// joint before it and the pulley ratio. That correction belongs with the
// kinematics once the pulley ratios and encoder placement are final.
struct MoteusJointMap {
  float sign = 1.0f;        // +1 or -1
  float offset_rad = 0.0f;  // joint angle when moteus reads 0 rev

  static constexpr float kTwoPi = 6.28318530717958647692f;

  float toJointRad(float rev) const { return sign * kTwoPi * rev + offset_rad; }
  float toRev(float joint_rad) const { return (joint_rad - offset_rad) / (sign * kTwoPi); }
  float toJointRadPerS(float hz) const { return sign * kTwoPi * hz; }
  float toJointTorque(float moteus_nm) const { return sign * moteus_nm; }
  float toMoteusTorque(float joint_nm) const { return sign * joint_nm; }
};

}  // namespace poise
