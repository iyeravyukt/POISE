// Output-side absolute encoder: raw counts -> joint angle.
//
// Absolute magnetic encoders (for example 12- or 14-bit parts) report a single
// turn. Joints such as the turret can pass through the wrap point, so this
// class also unwraps successive readings into a continuous multi-turn angle.
// The part number is not chosen yet; only the resolution is needed here.
#pragma once

#include <stdint.h>

namespace poise {

class AbsoluteEncoder {
 public:
  // bits: resolution (counts per turn = 2^bits). direction: +1 or -1.
  // zero_counts: raw reading that corresponds to the joint's zero angle.
  AbsoluteEncoder(uint8_t bits, int8_t direction = 1, uint32_t zero_counts = 0);

  uint32_t countsPerTurn() const { return counts_per_turn_; }

  // Single-turn angle in radians in [-pi, pi), relative to zero_counts.
  float countsToAngle(uint32_t raw) const;

  // Feed a new raw reading. Tracks wraps between calls, so it must be called
  // at least twice per half turn of the encoder shaft.
  void update(uint32_t raw);

  // Continuous angle in radians since the first update(), including wraps.
  float angle() const;

  bool hasReading() const { return has_reading_; }

  // Make the current physical position read as zero_angle (radians).
  void setCurrentAngle(float zero_angle);

 private:
  int32_t signedDelta(uint32_t from, uint32_t to) const;

  uint32_t counts_per_turn_;
  int8_t direction_;
  uint32_t zero_counts_;
  uint32_t last_raw_ = 0;
  int64_t accumulated_ = 0;  // counts relative to zero_counts_, with sign
  float offset_ = 0.0f;      // radians added after conversion
  bool has_reading_ = false;
};

}  // namespace poise
