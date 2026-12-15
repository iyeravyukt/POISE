#include "load_cell.h"

#include <math.h>

namespace poise {

LoadCell::LoadCell(float alpha) : alpha_(alpha <= 0.0f || alpha > 1.0f ? 1.0f : alpha) {}

void LoadCell::update(int32_t raw) {
  const float x = static_cast<float>(raw);
  if (!has_reading_) {
    filtered_ = x;
    has_reading_ = true;
  } else {
    filtered_ += alpha_ * (x - filtered_);
  }
}

void LoadCell::tare() { tare_ = filtered_; }

bool LoadCell::calibrate(float raw_at_known, float known_force_n) {
  const float span = raw_at_known - tare_;
  if (span == 0.0f) return false;
  scale_ = known_force_n / span;
  calibrated_ = true;
  return true;
}

void LoadCell::setScale(float newtons_per_count) {
  scale_ = newtons_per_count;
  calibrated_ = newtons_per_count != 0.0f;
}

float LoadCell::force() const {
  if (!calibrated_) return NAN;
  return (filtered_ - tare_) * scale_;
}

}  // namespace poise
