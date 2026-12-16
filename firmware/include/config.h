// Board-level configuration for the Teensy 4.1 joint controller.
//
// Everything here is a starting value for bring-up, not a measured or design
// value. Torque caps and limits are deliberately low; raise them in steps on
// the test stand (docs/firmware-bringup.md) and record what you used.
#pragma once

#include <stdint.h>

#include "joint.h"

namespace config {

constexpr uint32_t kSerialBaud = 115200;

// Motors are disabled if the laptop sends nothing for this long.
constexpr uint32_t kWatchdogTimeoutMs = 200;

// Control loop: one command + query to every present moteus per tick.
constexpr uint32_t kControlPeriodUs = 2000;  // 500 Hz

// ---------------------------------------------------------------- CAN-FD
// CAN3: pin 30 = CRX3, pin 31 = CTX3, to the TJA1051T/3 transceiver.
constexpr uint8_t kHostCanId = 0;  // our source id on the bus

// moteus id.id for each JointId (index 0 is the rail: no moteus, use 0).
// Set each driver's id with moteus_tool before connecting the chain.
constexpr uint8_t kMoteusId[poise::kNumJoints] = {0, 1, 2, 3, 4};

// Which joints are actually on the bus. The shoulder test stand has only J1
// (JointId::Shoulder). Commands to absent joints are rejected and they are
// not checked for CAN timeouts.
constexpr bool kJointPresent[poise::kNumJoints] = {false, false, true, false, false};

// A present joint that has not replied for this long while enabled faults.
constexpr uint32_t kCanTimeoutMs = 50;

// Sent with every command: moteus stops on its own if the Teensy goes quiet
// for this long (register 0x027). Must be longer than kControlPeriodUs.
constexpr float kMoteusWatchdogS = 0.1f;

// Torque caps in N*m at the gearbox output, per joint. BRING-UP VALUES:
// far below the sizing in docs/torque-sizing.md on purpose.
constexpr float kMaxTorqueNm[poise::kNumJoints] = {0.0f, 3.0f, 5.0f, 3.0f, 0.5f};

// Position moves (POS command): trajectory limits in output rev/s and rev/s^2.
constexpr float kPositionVelocityLimitHz = 0.05f;  // 18 deg/s
constexpr float kPositionAccelLimitHz2 = 0.2f;

// Soft joint limits in radians, applied before any command is sent.
// TBD from CAD; +/-0.5 rad is a safe range for the test stand.
constexpr float kJointMinRad[poise::kNumJoints] = {0.0f, -0.5f, -0.5f, -0.5f, -0.5f};
constexpr float kJointMaxRad[poise::kNumJoints] = {0.0f, 0.5f, 0.5f, 0.5f, 0.5f};

// Joint sign and zero offset (moteus output rev -> joint rad). Set from the
// zeroing step in docs/firmware-bringup.md.
constexpr float kJointSign[poise::kNumJoints] = {1.0f, 1.0f, 1.0f, 1.0f, 1.0f};
constexpr float kJointOffsetRad[poise::kNumJoints] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

// ---------------------------------------------------------------- E-stop
// Status inputs (INPUT_PULLUP, contact closes to GND, so closed = LOW).
constexpr uint8_t kEStopStatusPin = 2;     // e-stop spare NO contact
constexpr uint8_t kContactorAuxPin = 3;    // K1 auxiliary NC contact
constexpr uint32_t kEStopDebounceMs = 5;

// ---------------------------------------------------------------- Load cell
// NAU7802 on Wire (pin 18 = SDA, pin 19 = SCL). 100 kHz suits a long cable.
constexpr uint32_t kI2cClockHz = 100000;
constexpr float kLoadCellFilterAlpha = 0.5f;
// Newtons per count from a calibration with known masses. 0 = uncalibrated
// (force reads NaN until CAL is sent). Store the value printed by CAL here.
constexpr float kLoadCellScaleNPerCount = 0.0f;
// Fault if the tip force exceeds this (N). Placeholder until the phantom
// tests set the real limit.
constexpr float kMaxForceN = 30.0f;
// No new conversion for this long counts as a dead load cell.
constexpr uint32_t kLoadCellStaleMs = 100;
// If true, motors cannot be enabled without a working, calibrated load cell.
// Off for the shoulder stand, which may run before the load cell is wired.
constexpr bool kRequireLoadCell = false;

}  // namespace config
