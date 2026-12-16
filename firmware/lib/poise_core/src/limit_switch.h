// Debounced limit switch input, fail-safe.
//
// Wire each switch normally closed (NC) between the Teensy pin and GND, with
// INPUT_PULLUP. Then:
//   pin LOW  = contact closed = not triggered
//   pin HIGH = contact open   = triggered, OR a broken wire / unplugged switch
// so a wiring fault reads as "at the limit" and stops the rail instead of
// letting it run past the end.
//
// The trip is reported on the first sample that reads open (a switch that
// starts to bounce while opening is already at the limit). The release is
// only accepted after the input has read closed for debounce_ms, so contact
// bounce cannot flicker the state back to "clear".
#pragma once

#include <stdint.h>

namespace poise {

class LimitSwitch {
 public:
  explicit LimitSwitch(uint32_t debounce_ms = 5) : debounce_ms_(debounce_ms) {}

  // contact_open: true when the NC contact reads open (pin HIGH with a pull-up).
  void update(bool contact_open, uint32_t now_ms) {
    if (contact_open) {
      triggered_ = true;
      closed_since_valid_ = false;
      return;
    }
    if (!closed_since_valid_) {
      closed_since_valid_ = true;
      closed_since_ms_ = now_ms;
    }
    if (triggered_ && (now_ms - closed_since_ms_) >= debounce_ms_) triggered_ = false;
  }

  // Starts triggered: nothing is assumed clear until it has been seen clear.
  bool triggered() const { return triggered_; }

 private:
  uint32_t debounce_ms_;
  bool triggered_ = true;
  bool closed_since_valid_ = false;
  uint32_t closed_since_ms_ = 0;
};

}  // namespace poise
