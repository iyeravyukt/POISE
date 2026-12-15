#include "estop.h"

namespace poise {

void EStopMonitor::Debounced::update(bool raw, uint32_t now, uint32_t debounce) {
  if (raw != candidate) {
    candidate = raw;
    since_ms = now;
  }
  if (candidate != stable && (now - since_ms) >= debounce) stable = candidate;
}

void EStopMonitor::update(bool estop_pressed, bool contactor_open, uint32_t now_ms) {
  if (!initialized_) {
    // First sample: start the debounce timers from now, in the safe state.
    pressed_.since_ms = now_ms;
    open_.since_ms = now_ms;
    pressed_.candidate = estop_pressed;
    open_.candidate = contactor_open;
    initialized_ = true;
  }
  pressed_.update(estop_pressed, now_ms, debounce_ms_);
  open_.update(contactor_open, now_ms, debounce_ms_);
  const bool on = motorPowerOn();
  lost_event_ = was_on_ && !on;
  was_on_ = on;
}

}  // namespace poise
