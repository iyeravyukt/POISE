// Step/dir pulse generator for the rail's CL57T closed-loop stepper driver.
//
// A 40 kHz IntervalTimer runs a phase accumulator: each tick adds the
// requested rate, and every overflow is one step pulse. The pulse is held
// high for one tick (25 us; the CL57T needs >= 1 us) and DIR only changes
// while STEP is low, at least one tick (25 us; the CL57T needs >= 2 us)
// before the next pulse. Highest rate is one pulse every two ticks, 20 kHz,
// far above the 4,000 steps/s the rail needs at 0.25 m/s.
//
// The Teensy 4.1 drives 3.3 V. The CL57T's inputs want 3.5 V or more for a
// high level (5 V setting), so STEP, DIR and ENA go through a 5 V buffer
// such as a 74AHCT125 (docs/rail-and-carriage.md, wiring).
//
// NOT YET TESTED ON HARDWARE.
#pragma once

#include <Arduino.h>
#include <IntervalTimer.h>

#include "rail.h"

namespace poise {

class TeensyStepper : public StepOutput {
 public:
  static constexpr uint32_t kTickHz = 40000;
  static constexpr float kMaxRate = 15000.0f;  // steps/s, clamp below the 20 kHz ceiling

  // dir_invert flips which DIR level means "away from home".
  // ena_high_disables: the CL57T's ENA input disables the motor when driven
  // (unconnected = enabled). Check this on the bench before trusting it.
  TeensyStepper(uint8_t step_pin, uint8_t dir_pin, uint8_t ena_pin, bool dir_invert,
                bool ena_high_disables)
      : step_pin_(step_pin),
        dir_pin_(dir_pin),
        ena_pin_(ena_pin),
        dir_invert_(dir_invert),
        ena_high_disables_(ena_high_disables) {}

  // Sets up the pins (driver disabled) and starts the timer. Only one
  // TeensyStepper may exist.
  bool begin();

  void setEnabled(bool on) override;
  void setRate(float steps_per_s) override;
  int32_t steps() const override;
  void setSteps(int32_t steps) override;

 private:
  static void isrTrampoline();
  void isr();

  static TeensyStepper* instance_;

  uint8_t step_pin_, dir_pin_, ena_pin_;
  bool dir_invert_, ena_high_disables_;
  IntervalTimer timer_;

  // Written by setRate() with interrupts off, read by the ISR.
  volatile uint32_t increment_ = 0;
  volatile bool want_positive_ = true;
  volatile bool enabled_ = false;
  // ISR state.
  volatile int32_t steps_ = 0;
  uint32_t phase_ = 0;
  bool pulse_high_ = false;
  bool dir_positive_ = true;
};

}  // namespace poise
