#include "teensy_stepper.h"

namespace poise {

TeensyStepper* TeensyStepper::instance_ = nullptr;

bool TeensyStepper::begin() {
  if (instance_ != nullptr && instance_ != this) return false;
  instance_ = this;
  pinMode(step_pin_, OUTPUT);
  pinMode(dir_pin_, OUTPUT);
  pinMode(ena_pin_, OUTPUT);
  digitalWriteFast(step_pin_, LOW);
  digitalWriteFast(dir_pin_, dir_invert_ ? LOW : HIGH);  // "positive"
  dir_positive_ = true;
  setEnabled(false);
  return timer_.begin(isrTrampoline, 1000000.0f / kTickHz);
}

void TeensyStepper::setEnabled(bool on) {
  if (!on) setRate(0.0f);
  enabled_ = on;
  const bool ena_level = ena_high_disables_ ? !on : on;
  digitalWriteFast(ena_pin_, ena_level ? HIGH : LOW);
}

void TeensyStepper::setRate(float steps_per_s) {
  float r = steps_per_s;
  if (!(r == r)) r = 0.0f;  // NaN
  if (r > kMaxRate) r = kMaxRate;
  if (r < -kMaxRate) r = -kMaxRate;
  const float mag = r < 0.0f ? -r : r;
  // increment = rate / tick rate x 2^32
  const uint32_t inc = static_cast<uint32_t>(mag / kTickHz * 4294967296.0f);
  noInterrupts();
  increment_ = inc;
  if (inc != 0) want_positive_ = r > 0.0f;
  interrupts();
}

int32_t TeensyStepper::steps() const {
  noInterrupts();
  const int32_t s = steps_;
  interrupts();
  return s;
}

void TeensyStepper::setSteps(int32_t steps) {
  noInterrupts();
  steps_ = steps;
  interrupts();
}

void TeensyStepper::isrTrampoline() {
  if (instance_ != nullptr) instance_->isr();
}

void TeensyStepper::isr() {
  if (pulse_high_) {
    digitalWriteFast(step_pin_, LOW);
    pulse_high_ = false;
    return;
  }
  if (!enabled_) return;
  const bool want = want_positive_;
  if (want != dir_positive_) {
    // Change DIR on its own tick so it leads the next STEP edge by >= 25 us.
    dir_positive_ = want;
    digitalWriteFast(dir_pin_, (want != dir_invert_) ? HIGH : LOW);
    return;
  }
  const uint32_t inc = increment_;
  if (inc == 0) return;
  const uint32_t before = phase_;
  phase_ = before + inc;
  if (phase_ < before) {  // overflow: one step
    digitalWriteFast(step_pin_, HIGH);
    pulse_high_ = true;
    steps_ = steps_ + (dir_positive_ ? 1 : -1);
  }
}

}  // namespace poise
