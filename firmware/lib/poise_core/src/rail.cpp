#include "rail.h"

#include <math.h>

#include "safety.h"

namespace poise {

static_assert(kRailFaultLimitLow == kFaultRailLimitLow, "rail fault bits must match safety.h");
static_assert(kRailFaultLimitHigh == kFaultRailLimitHigh, "rail fault bits must match safety.h");
static_assert(kRailFaultDriver == kFaultRailDriver, "rail fault bits must match safety.h");
static_assert(kRailFaultHoming == kFaultRailHoming, "rail fault bits must match safety.h");

namespace {

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

}  // namespace

const char* RailAxis::stateName(RailState s) {
  switch (s) {
    case RailState::Disabled:
      return "off";
    case RailState::Idle:
      return "idle";
    case RailState::Homing:
      return "homing";
    case RailState::Moving:
      return "moving";
    case RailState::Stopping:
      return "stopping";
    case RailState::Fault:
      return "fault";
  }
  return "?";
}

float RailAxis::position() const {
  return static_cast<float>(out_.steps()) / cfg_.steps_per_m;
}

void RailAxis::enable(uint32_t now_ms) {
  if (enabled_) return;
  enabled_ = true;
  settled_ = false;
  enabled_at_ms_ = now_ms;
  v_ = 0.0f;
  out_.setRate(0.0f);
  out_.setEnabled(true);
  if (state_ != RailState::Fault) state_ = RailState::Idle;
}

void RailAxis::disable() {
  if (fabsf(v_) > 0.0f) homed_ = false;
  hardStop();
  out_.setEnabled(false);
  enabled_ = false;
  settled_ = false;
  phase_ = HomePhase::None;
  if (state_ != RailState::Fault) state_ = RailState::Disabled;
}

void RailAxis::clearFaults() {
  faults_ = 0;
  if (state_ == RailState::Fault) state_ = enabled_ ? RailState::Idle : RailState::Disabled;
}

void RailAxis::fault(uint16_t bits) {
  faults_ |= bits;
  hardStop();
  phase_ = HomePhase::None;
  state_ = RailState::Fault;
}

void RailAxis::hardStop() {
  v_ = 0.0f;
  out_.setRate(0.0f);
}

void RailAxis::output() { out_.setRate(v_ * cfg_.steps_per_m); }

bool RailAxis::startHoming() {
  if (!enabled_ || state_ == RailState::Fault) return false;
  homed_ = false;
  state_ = RailState::Homing;
  phase_ = HomePhase::Release;  // update() skips straight to FastSeek if the switch is clear
  phase_start_m_ = position();
  return true;
}

bool RailAxis::moveTo(float position_m) {
  if (!enabled_ || !homed_ || state_ == RailState::Fault || state_ == RailState::Homing) {
    return false;
  }
  if (!(position_m >= cfg_.soft_min_m && position_m <= cfg_.soft_max_m)) return false;  // NaN too
  target_ = position_m;
  state_ = RailState::Moving;
  return true;
}

void RailAxis::stop() {
  if (state_ == RailState::Moving || state_ == RailState::Homing) {
    phase_ = HomePhase::None;
    state_ = RailState::Stopping;
  }
}

void RailAxis::rampTo(float v_des, float dt_s) {
  // Speed up at accel; slow down a little harder so a sqrt(2 a d) profile
  // sampled at the tick rate never runs past its target.
  const bool slowing = fabsf(v_des) < fabsf(v_) || v_des * v_ < 0.0f;
  const float dv = cfg_.accel_mps2 * dt_s * (slowing ? 1.5f : 1.0f);
  v_ += clampf(v_des - v_, -dv, dv);
}

bool RailAxis::approachTarget(float dt_s, float v_max) {
  const float rem = target_ - position();
  if (fabsf(rem) <= cfg_.position_tolerance_m) {
    v_ = 0.0f;
    return true;
  }
  const float dist = fabsf(rem) - cfg_.position_tolerance_m;
  float speed = sqrtf(2.0f * cfg_.accel_mps2 * (dist > 0.0f ? dist : 0.0f));
  if (speed > v_max) speed = v_max;
  rampTo(rem > 0.0f ? speed : -speed, dt_s);
  return false;
}

void RailAxis::homingStep(float dt_s, bool low_limit) {
  const float travelled = fabsf(position() - phase_start_m_);
  switch (phase_) {
    case HomePhase::Release:
      // Parked on the home switch: drive off it first.
      if (!low_limit) {
        phase_ = HomePhase::FastSeek;
        phase_start_m_ = position();
        return;
      }
      if (travelled > cfg_.home_backoff_m * 10.0f) {
        fault(kRailFaultHoming);  // switch stuck or wired wrong
        return;
      }
      rampTo(cfg_.home_fast_mps, dt_s);
      break;
    case HomePhase::FastSeek:
      if (low_limit) {
        hardStop();  // slow enough to stop dead; the closed-loop driver holds it
        phase_ = HomePhase::BackOff;
        target_ = position() + cfg_.home_backoff_m;
        return;
      }
      if (travelled > cfg_.home_max_travel_m) {
        fault(kRailFaultHoming);  // never found the switch
        return;
      }
      rampTo(-cfg_.home_fast_mps, dt_s);
      break;
    case HomePhase::BackOff:
      if (approachTarget(dt_s, cfg_.home_fast_mps)) {
        if (low_limit) {
          fault(kRailFaultHoming);  // still on the switch after backing off
          return;
        }
        phase_ = HomePhase::SlowSeek;
        phase_start_m_ = position();
      }
      break;
    case HomePhase::SlowSeek:
      if (low_limit) {
        hardStop();
        out_.setSteps(0);  // this is zero
        homed_ = true;
        phase_ = HomePhase::Clear;
        target_ = cfg_.home_clearance_m;
        return;
      }
      if (travelled > cfg_.home_backoff_m * 3.0f) {
        fault(kRailFaultHoming);  // switch did not trip again where it did before
        return;
      }
      rampTo(-cfg_.home_slow_mps, dt_s);
      break;
    case HomePhase::Clear:
      if (approachTarget(dt_s, cfg_.home_fast_mps)) {
        if (low_limit) {
          homed_ = false;
          fault(kRailFaultHoming);  // home_clearance_m is inside the switch's travel
          return;
        }
        phase_ = HomePhase::None;
        state_ = RailState::Idle;
      }
      break;
    case HomePhase::None:
      state_ = RailState::Idle;
      break;
  }
}

void RailAxis::update(uint32_t now_ms, float dt_s, bool low_limit, bool high_limit,
                      bool driver_alarm) {
  if (!(dt_s > 0.0f)) dt_s = 0.0f;
  if (dt_s > 0.05f) dt_s = 0.05f;  // a stalled loop must not produce a huge step

  if (!enabled_) {
    hardStop();
    return;
  }
  if (driver_alarm) {
    homed_ = false;
    if (!(faults_ & kRailFaultDriver)) fault(kRailFaultDriver);
    return;
  }
  if (state_ == RailState::Fault) {
    hardStop();
    return;
  }

  // Limit switches. Outside homing a switch should never trip once homed (the
  // soft limits keep the carriage off them); when unhomed only motion *into*
  // a switch is a fault, so a carriage parked on one can still be homed.
  // During homing the home (low) switch is the thing being searched for, so
  // homingStep() handles it.
  const bool homing = state_ == RailState::Homing;
  if (low_limit && !homing && (homed_ || v_ < 0.0f)) {
    homed_ = false;
    fault(kRailFaultLimitLow);
    return;
  }
  if (high_limit && (homed_ || v_ > 0.0f)) {
    homed_ = false;
    fault(kRailFaultLimitHigh | (homing ? kRailFaultHoming : 0));
    return;
  }

  if (!settled_) {
    if ((now_ms - enabled_at_ms_) < cfg_.enable_settle_ms) {
      hardStop();
      return;
    }
    settled_ = true;
  }

  switch (state_) {
    case RailState::Homing:
      homingStep(dt_s, low_limit);
      break;
    case RailState::Moving:
      if (approachTarget(dt_s, cfg_.max_speed_mps)) state_ = RailState::Idle;
      break;
    case RailState::Stopping:
      rampTo(0.0f, dt_s);
      if (fabsf(v_) < 1e-6f) {
        v_ = 0.0f;
        state_ = RailState::Idle;
      }
      break;
    case RailState::Idle:
    case RailState::Disabled:
    case RailState::Fault:
      v_ = 0.0f;
      break;
  }
  if (state_ != RailState::Fault) output();
}

}  // namespace poise
