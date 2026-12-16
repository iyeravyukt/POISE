#include "motor.h"

namespace poise {

namespace {
float clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
}  // namespace

MotorChannel::MotorChannel(MotorDriver& driver, float max_command, float max_slew_per_s)
    : driver_(driver), max_command_(clamp(max_command, 0.0f, 1.0f)), max_slew_(max_slew_per_s) {}

void MotorChannel::enable() {
  applied_ = 0.0f;
  driver_.write(0.0f);
  driver_.setEnabled(true);
  enabled_ = true;
}

void MotorChannel::disable() {
  applied_ = 0.0f;
  driver_.write(0.0f);
  driver_.setEnabled(false);
  enabled_ = false;
}

float MotorChannel::command(float requested, float dt_s) {
  if (!enabled_) return 0.0f;
  // NaN guard: a NaN request is treated as zero.
  if (requested != requested) requested = 0.0f;
  float target = clamp(requested, -max_command_, max_command_);
  if (max_slew_ > 0.0f && dt_s > 0.0f) {
    const float step = max_slew_ * dt_s;
    target = clamp(target, applied_ - step, applied_ + step);
  }
  applied_ = target;
  driver_.write(applied_);
  return applied_;
}

}  // namespace poise
