// Motor command shaping, independent of the driver hardware.
//
// The motor drivers are not chosen yet. A driver backend implements
// MotorDriver; MotorChannel sits in front of it and enforces enable state,
// command saturation and slew-rate limits so every backend gets the same
// protection.
#pragma once

namespace poise {

class MotorDriver {
 public:
  virtual ~MotorDriver() = default;
  // Normalised command in [-1, 1] (duty cycle or current fraction).
  virtual void write(float command) = 0;
  virtual void setEnabled(bool enabled) = 0;
  // Measured phase/bus current in amps, or NAN if the driver can't report it.
  virtual float current() const = 0;
};

class MotorChannel {
 public:
  // max_command: saturation in [0, 1]. max_slew_per_s: largest change in
  // command per second (<= 0 disables the slew limit).
  MotorChannel(MotorDriver& driver, float max_command, float max_slew_per_s);

  void enable();
  void disable();  // writes zero and disables the driver
  bool enabled() const { return enabled_; }

  // Request a command; the applied value is saturated and slew limited.
  // dt_s is the time since the previous call. Returns the applied command.
  float command(float requested, float dt_s);

  float applied() const { return applied_; }

 private:
  MotorDriver& driver_;
  float max_command_;
  float max_slew_;
  float applied_ = 0.0f;
  bool enabled_ = false;
};

}  // namespace poise
