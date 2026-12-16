// Single-axis tip load cell: raw ADC counts -> force in newtons.
//
// Counts come from the NAU7802 driver (nau7802.h). The scale factor must
// come from a calibration with known masses; until calibrate() is called,
// isCalibrated() is false and force() returns NAN so nothing downstream can
// act on an uncalibrated reading.
#pragma once

#include <stdint.h>

namespace poise {

class LoadCell {
 public:
  // alpha: low-pass smoothing factor in (0, 1]; 1 means no filtering.
  explicit LoadCell(float alpha = 1.0f);

  // Record the current filtered reading as zero force.
  void tare();

  // Set the scale from one known-force measurement taken after tare():
  // raw_at_known is the filtered reading with known_force_n applied.
  // Returns false (and stays uncalibrated) if the reading equals the tare.
  bool calibrate(float raw_at_known, float known_force_n);

  // Set the scale directly, in newtons per count (for stored calibrations).
  void setScale(float newtons_per_count);

  void update(int32_t raw);

  float filteredRaw() const { return filtered_; }
  bool isCalibrated() const { return calibrated_; }
  float scale() const { return scale_; }  // newtons per count
  float force() const;  // newtons, NAN until calibrated

 private:
  float alpha_;
  float filtered_ = 0.0f;
  float tare_ = 0.0f;
  float scale_ = 0.0f;
  bool has_reading_ = false;
  bool calibrated_ = false;
};

}  // namespace poise
