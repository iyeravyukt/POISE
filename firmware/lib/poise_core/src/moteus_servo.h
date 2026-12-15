// One mjbots moteus controller on the CAN-FD bus.
//
// MoteusServo builds command frames, sends them through a CanFdBus, and keeps
// the latest state decoded from the servo's replies. It does no timing of its
// own: the caller sends one command (with a query) per control cycle and
// feeds every received frame to handle().
//
// Reference: moteus docs/protocol/can.md and docs/protocol/registers.md.
// Every command frame asks for the same reply registers (see kQuery* below)
// so state() always has a full set from the same instant.
#pragma once

#include <math.h>
#include <stdint.h>

#include "can_fd.h"
#include "motor.h"
#include "moteus_protocol.h"

namespace poise {

struct MoteusState {
  moteus::Mode mode = moteus::Mode::Stopped;
  float position_rev = NAN;     // 0x001, output revolutions
  float velocity_hz = NAN;      // 0x002, output revolutions/s
  float torque_nm = NAN;        // 0x003, estimated from current, at the output
  float q_current_a = NAN;      // 0x004
  float voltage_v = NAN;        // 0x00d, bus voltage
  float temperature_c = NAN;    // 0x00e, board temperature
  uint8_t fault = 0;            // 0x00f, see registers.md for codes
  float encoder1_rev = NAN;     // 0x052, source 1 = the output MA600 on AUX2
  uint8_t encoder_validity = 0; // 0x058 bit field
  uint32_t last_reply_ms = 0;
  uint32_t replies = 0;         // count of replies decoded
  uint32_t errors = 0;          // count of read/write error subframes received
};

// Fields of a position-mode command (registers 0x020 to 0x02b). Units are
// moteus output units: revolutions, revolutions/s, N*m.
struct MoteusPositionCommand {
  float position_rev = NAN;     // NaN: hold the current position
  float velocity_hz = 0.0f;
  float feedforward_nm = 0.0f;
  float kp_scale = 1.0f;
  float kd_scale = 1.0f;
  float max_torque_nm = NAN;    // NaN: the servo's configured maximum
  // Only written if > 0. Otherwise servo.default_timeout_s applies. This
  // driver never sends NaN here, which moteus treats as "no watchdog".
  float watchdog_timeout_s = 0.0f;
  float velocity_limit_hz = NAN;  // NaN: servo.default_velocity_limit
  float accel_limit_hz_s = NAN;   // NaN: servo.default_accel_limit
  float ki_limit_scale = NAN;     // NaN: leave at 1 (written only if finite)
};

class MoteusServo {
 public:
  // servo_id: moteus id.id (1-127). host_id: our 7-bit source id.
  MoteusServo(CanFdBus& bus, uint8_t servo_id, uint8_t host_id = 0, uint16_t can_prefix = 0);

  uint8_t id() const { return servo_id_; }

  // Mode 0: disengage the bridge and clear any latched fault.
  bool stop(bool query = true);
  // Mode 10 position command (the general command; see torque()).
  bool position(const MoteusPositionCommand& cmd, bool query = true);
  // Pure torque: position mode with kp = kd = 0, integrator disabled and a
  // torque cap. torque_nm is clamped to +/- max_torque_nm.
  bool torque(float torque_nm, float max_torque_nm, float watchdog_timeout_s, bool query = true);
  // Mode 15: short the motor phases (dynamic braking).
  bool brake(bool query = true);
  // Read the state registers without changing the mode.
  bool query();

  // Feed a received frame. Returns true if it came from this servo.
  bool handle(const CanFdFrame& frame, uint32_t now_ms);

  const MoteusState& state() const { return state_; }
  bool hasReply() const { return state_.replies > 0; }
  bool replyOlderThan(uint32_t now_ms, uint32_t max_age_ms) const {
    return !hasReply() || (now_ms - state_.last_reply_ms) > max_age_ms;
  }
  bool faulted() const { return state_.mode == moteus::Mode::Fault; }

  // Frame most recently passed to the bus (for tests and logging).
  const CanFdFrame& lastSent() const { return last_; }

  // Appends the standard state query to a frame under construction.
  static bool appendQuery(moteus::FrameWriter& w);

 private:
  bool send(moteus::FrameWriter& w, bool query);

  CanFdBus& bus_;
  uint8_t servo_id_;
  uint8_t host_id_;
  uint16_t prefix_;
  MoteusState state_;
  CanFdFrame last_;
};

// MotorDriver backend so a moteus joint plugs into MotorChannel. The
// normalised command in [-1, 1] is a fraction of max_torque_nm, sent as a
// pure torque command each time write() is called.
class MoteusTorqueDriver : public MotorDriver {
 public:
  MoteusTorqueDriver(MoteusServo& servo, float max_torque_nm, float watchdog_timeout_s)
      : servo_(servo), max_torque_(max_torque_nm), timeout_(watchdog_timeout_s) {}

  void write(float command) override;
  void setEnabled(bool enabled) override;
  float current() const override { return servo_.state().q_current_a; }

  bool enabled() const { return enabled_; }

 private:
  MoteusServo& servo_;
  float max_torque_;
  float timeout_;
  bool enabled_ = false;
};

// Human-readable name of a moteus fault code (registers.md, 0x00f).
const char* moteusFaultName(uint8_t code);

}  // namespace poise
