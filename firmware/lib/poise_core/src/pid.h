// PID controller with output limits, integrator clamping (anti-windup) and
// derivative on measurement (no derivative kick on setpoint steps).
#pragma once

namespace poise {

struct PidGains {
  float kp = 0.0f;
  float ki = 0.0f;
  float kd = 0.0f;
};

class Pid {
 public:
  Pid(PidGains gains, float out_min, float out_max);

  void setGains(PidGains gains) { gains_ = gains; }
  void reset();

  // dt_s must be > 0; returns the last output otherwise.
  float update(float setpoint, float measurement, float dt_s);

  float integral() const { return integral_; }

 private:
  PidGains gains_;
  float out_min_;
  float out_max_;
  float integral_ = 0.0f;
  float last_measurement_ = 0.0f;
  float last_output_ = 0.0f;
  bool first_ = true;
};

}  // namespace poise
