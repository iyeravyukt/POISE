#include "encoder.h"

#include <math.h>

namespace poise {

namespace {
constexpr float kTwoPi = 6.28318530717958647692f;
}

AbsoluteEncoder::AbsoluteEncoder(uint8_t bits, int8_t direction, uint32_t zero_counts)
    : counts_per_turn_(1u << bits),
      direction_(direction >= 0 ? 1 : -1),
      zero_counts_(zero_counts % (1u << bits)) {}

int32_t AbsoluteEncoder::signedDelta(uint32_t from, uint32_t to) const {
  // Shortest signed distance from -> to on a circle of counts_per_turn_.
  int32_t d = static_cast<int32_t>(to) - static_cast<int32_t>(from);
  const int32_t half = static_cast<int32_t>(counts_per_turn_ / 2);
  const int32_t full = static_cast<int32_t>(counts_per_turn_);
  if (d >= half) d -= full;
  if (d < -half) d += full;
  return d;
}

float AbsoluteEncoder::countsToAngle(uint32_t raw) const {
  const int32_t d = signedDelta(zero_counts_, raw % counts_per_turn_);
  return direction_ * kTwoPi * static_cast<float>(d) / static_cast<float>(counts_per_turn_);
}

void AbsoluteEncoder::update(uint32_t raw) {
  raw %= counts_per_turn_;
  if (!has_reading_) {
    accumulated_ = signedDelta(zero_counts_, raw);
    has_reading_ = true;
  } else {
    accumulated_ += signedDelta(last_raw_, raw);
  }
  last_raw_ = raw;
}

float AbsoluteEncoder::angle() const {
  return direction_ * kTwoPi * static_cast<float>(accumulated_) /
             static_cast<float>(counts_per_turn_) +
         offset_;
}

void AbsoluteEncoder::setCurrentAngle(float zero_angle) {
  offset_ = 0.0f;
  offset_ = zero_angle - angle();
}

}  // namespace poise
