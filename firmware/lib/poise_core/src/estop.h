// E-stop and contactor status monitor.
//
// The e-stop itself is hardware: it opens the K1 contactor coil loop and cuts
// the 24 V motor bus with no software in the path (docs/electronics-
// architecture.md, "Power and e-stop circuit"). This class only *watches* two
// status contacts so firmware knows motor power is gone and stops commanding:
//   - the e-stop's spare NO contact: closed while the button is pressed
//   - K1's auxiliary NC contact: closed while the contactor is open (no power)
// Both are wired to Teensy inputs with pull-ups, so "closed" reads LOW.
//
// Inputs are debounced: a change is accepted only after it has been stable
// for debounce_ms. A power cut is reported the moment it is seen on either
// contact for debounce_ms; power is reported back only when *both* contacts
// say so, so a single broken wire fails safe.
#pragma once

#include <stdint.h>

namespace poise {

class EStopMonitor {
 public:
  explicit EStopMonitor(uint32_t debounce_ms = 5) : debounce_ms_(debounce_ms) {}

  // estop_pressed: e-stop NO status contact closed.
  // contactor_open: K1 aux NC contact closed (K1 de-energized).
  void update(bool estop_pressed, bool contactor_open, uint32_t now_ms);

  bool estopPressed() const { return pressed_.stable; }
  bool contactorOpen() const { return open_.stable; }
  // True only when the button is released AND the contactor reports closed.
  bool motorPowerOn() const { return initialized_ && !pressed_.stable && !open_.stable; }

  // True once, on the update where motor power went from on to off.
  bool powerLostEvent() const { return lost_event_; }

 private:
  struct Debounced {
    bool stable = true;  // start in the safe state (power assumed off)
    bool candidate = true;
    uint32_t since_ms = 0;
    void update(bool raw, uint32_t now, uint32_t debounce);
  };

  uint32_t debounce_ms_;
  Debounced pressed_;
  Debounced open_;
  bool initialized_ = false;
  bool was_on_ = false;
  bool lost_event_ = false;
};

}  // namespace poise
