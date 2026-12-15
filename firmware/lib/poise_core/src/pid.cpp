#include "pid.h"

namespace poise {

namespace {
float clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
}  // namespace

Pid::Pid(PidGains gains, float out_min, float out_max)
    : gains_(gains), out_min_(out_min), out_max_(out_max) {}

void Pid::reset() {
  integral_ = 0.0f;
  last_output_ = 0.0f;
  first_ = true;
}

float Pid::update(float setpoint, float measurement, float dt_s) {
  if (!(dt_s > 0.0f)) return last_output_;
  const float error = setpoint - measurement;
  const float d_meas = first_ ? 0.0f : (measurement - last_measurement_) / dt_s;
  first_ = false;
  last_measurement_ = measurement;

  const float p = gains_.kp * error;
  const float d = -gains_.kd * d_meas;

  // Only integrate if that doesn't push an already saturated output further.
  float candidate = integral_ + gains_.ki * error * dt_s;
  const float unsat = p + candidate + d;
  if ((unsat > out_max_ && error > 0.0f) || (unsat < out_min_ && error < 0.0f)) {
    candidate = integral_;
  }
  integral_ = clamp(candidate, out_min_, out_max_);

  last_output_ = clamp(p + integral_ + d, out_min_, out_max_);
  return last_output_;
}

}  // namespace poise
