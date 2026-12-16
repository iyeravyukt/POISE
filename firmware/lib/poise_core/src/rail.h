// Wall rail axis: closed-loop NEMA 23 stepper on a CL57T driver, belt drive,
// a homing switch at the low end and a limit switch at the high end.
//
// Hardware-independent. The Teensy side (src/hw/teensy_stepper.h) turns the
// requested step rate into step/dir pulses and counts the steps it issued;
// the host tests use a fake that integrates the rate.
//
// Units: metres and metres per second along the rail. Position 0 is the point
// where the low (home) switch trips during the slow homing pass; + is away
// from the home end.
//
// Safety layering (docs/rail-and-carriage.md):
//   1. Overtravel switches beyond each limit switch sit in the e-stop loop and
//      cut motor power in hardware. No software involved.
//   2. This class: the limit switches stop the rail and latch a fault, moves
//      are refused before homing and outside the soft limits, and a driver
//      alarm (closed-loop position error) latches a fault and forgets home.
#pragma once

#include <stdint.h>

namespace poise {

// Step pulse generator, implemented in hardware code.
class StepOutput {
 public:
  virtual ~StepOutput() = default;
  // Drive enable (CL57T ENA). Off = motor current off, carriage free.
  virtual void setEnabled(bool on) = 0;
  // Signed step rate in steps/s; + = away from home. 0 = hold.
  virtual void setRate(float steps_per_s) = 0;
  // Steps issued since the counter was last set (signed).
  virtual int32_t steps() const = 0;
  virtual void setSteps(int32_t steps) = 0;
};

struct RailConfig {
  float steps_per_m = 16000.0f;    // 1600 steps/rev on a 20T HTD 5M pulley (100 mm/rev)
  float max_speed_mps = 0.25f;     // same as the torque sizing
  float accel_mps2 = 1.0f;         // same as the torque sizing
  float home_fast_mps = 0.02f;     // first search for the home switch
  float home_slow_mps = 0.004f;    // second, slow pass that sets zero
  float home_backoff_m = 0.005f;   // back off between the two passes
  float home_clearance_m = 0.010f; // park here after homing, off the switch
  float home_max_travel_m = 1.10f; // give up if no switch within this distance
  float soft_min_m = 0.005f;       // moves are refused outside [soft_min, soft_max]
  float soft_max_m = 0.60f;        // from the travel in docs/rail-and-carriage.md, 1 m rails
  float position_tolerance_m = 0.0001f;
  uint32_t enable_settle_ms = 200; // CL57T manual: ENA must lead DIR by >= 200 ms
};

enum class RailState : uint8_t { Disabled, Idle, Homing, Moving, Stopping, Fault };
enum class HomePhase : uint8_t { None, Release, FastSeek, BackOff, SlowSeek, Clear };

// Fault bits, the same values as poise::Fault in safety.h.
constexpr uint16_t kRailFaultLimitLow = 1u << 1;
constexpr uint16_t kRailFaultLimitHigh = 1u << 2;
constexpr uint16_t kRailFaultDriver = 1u << 9;
constexpr uint16_t kRailFaultHoming = 1u << 10;

class RailAxis {
 public:
  RailAxis(StepOutput& out, const RailConfig& cfg) : out_(out), cfg_(cfg) {}

  // Turns the driver on. Motion waits enable_settle_ms after this.
  void enable(uint32_t now_ms);
  // Stops at once and turns the driver off. Home is kept only if the rail was
  // standing still (a moving carriage coasts when the current goes off).
  void disable();
  // Forget the home position (after a power cut, a driver alarm, or anything
  // that might have let the carriage move without the step count knowing).
  void invalidateHome() { homed_ = false; }

  // Starts the homing sequence. False if disabled or faulted.
  bool startHoming();
  // Moves to an absolute position (m). False if not homed, disabled, faulted,
  // or outside the soft limits.
  bool moveTo(float position_m);
  // Decelerates to a stop and holds.
  void stop();

  // Call every control tick. Limit inputs are debounced "triggered" states
  // (LimitSwitch::triggered()); driver_alarm is the CL57T ALM output.
  void update(uint32_t now_ms, float dt_s, bool low_limit, bool high_limit, bool driver_alarm);

  float position() const;  // m; only meaningful when homed()
  float velocity() const { return v_; }
  float target() const { return target_; }
  bool homed() const { return homed_; }
  bool enabled() const { return enabled_; }
  bool busy() const {
    return state_ == RailState::Homing || state_ == RailState::Moving ||
           state_ == RailState::Stopping;
  }
  RailState state() const { return state_; }
  HomePhase homePhase() const { return phase_; }
  uint16_t faults() const { return faults_; }
  // Clears latched faults. The rail stays unhomed if a fault cleared home.
  void clearFaults();

  static const char* stateName(RailState s);

 private:
  void fault(uint16_t bits);
  void hardStop();
  void output();
  // Velocity that brings the rail to rest at target_, ramped from v_.
  // Returns true once it has arrived (and sets v_ = 0).
  bool approachTarget(float dt_s, float v_max);
  void rampTo(float v_des, float dt_s);
  void homingStep(float dt_s, bool low_limit);

  StepOutput& out_;
  RailConfig cfg_;
  RailState state_ = RailState::Disabled;
  HomePhase phase_ = HomePhase::None;
  bool enabled_ = false;
  bool settled_ = false;
  bool homed_ = false;
  uint32_t enabled_at_ms_ = 0;
  float v_ = 0.0f;
  float target_ = 0.0f;
  float phase_start_m_ = 0.0f;
  uint16_t faults_ = 0;
};

}  // namespace poise
