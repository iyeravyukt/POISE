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

}  // namespace poise
