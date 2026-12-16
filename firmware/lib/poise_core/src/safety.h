// Software safety layer. The hardware emergency stop cuts motor power on its
// own; this is the second layer, never the only one.
#pragma once

#include <stdint.h>

namespace poise {

// Trips if the laptop link goes quiet for longer than timeout_ms.
class Watchdog {
 public:
  explicit Watchdog(uint32_t timeout_ms) : timeout_ms_(timeout_ms) {}
  void feed(uint32_t now_ms) {
    last_ms_ = now_ms;
    fed_ = true;
  }
  // Unsigned subtraction handles millis() rollover.
  bool expired(uint32_t now_ms) const { return !fed_ || (now_ms - last_ms_) > timeout_ms_; }

 private:
  uint32_t timeout_ms_;
  uint32_t last_ms_ = 0;
  bool fed_ = false;
};

// Soft position limits for one joint. Limits come from CAD and are TBD.
struct JointLimits {
  float min_pos;
  float max_pos;
  // Allow commands that move the joint back toward its range even when it is
  // already outside (so it can be driven off a limit).
  float limitCommand(float position, float command) const {
    if (position <= min_pos && command < 0.0f) return 0.0f;
    if (position >= max_pos && command > 0.0f) return 0.0f;
    return command;
  }
  bool inRange(float position) const { return position >= min_pos && position <= max_pos; }
};

// Latching fault flags. Once set, a fault stays until clear() is called.
enum Fault : uint16_t {
  kFaultNone = 0,
  kFaultWatchdog = 1u << 0,
  kFaultRailLimitLow = 1u << 1,
  kFaultRailLimitHigh = 1u << 2,
  kFaultOverForce = 1u << 3,
  kFaultEncoder = 1u << 4,
  kFaultDriver = 1u << 5,     // a moteus reported mode 1 (fault)
  kFaultEStop = 1u << 6,      // e-stop pressed or K1 contactor open
  kFaultCanTimeout = 1u << 7, // a moteus stopped replying
  kFaultLoadCell = 1u << 8,   // load cell missing, stale or uncalibrated while needed
  kFaultRailDriver = 1u << 9, // rail stepper driver alarm (closed-loop position error)
  kFaultRailHoming = 1u << 10, // rail homing failed (switch not found, stuck, or misplaced)
};

class FaultLatch {
 public:
  void raise(uint16_t fault) { faults_ |= fault; }
  void clear() { faults_ = kFaultNone; }
  bool active() const { return faults_ != kFaultNone; }
  uint16_t faults() const { return faults_; }

 private:
  uint16_t faults_ = kFaultNone;
};

}  // namespace poise
