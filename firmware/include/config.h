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

// ---------------------------------------------------------------- Rail
// Closed-loop NEMA 23 stepper (23HS45-4204D-E1000) on a CL57T driver, belt
// drive on a 20T HTD 5M pulley. See docs/rail-and-carriage.md.
// Off for the shoulder stand: HOME and POS 0 are refused while false.
constexpr bool kRailPresent = false;

// Step/dir/enable through a 5 V buffer (74AHCT125) to the CL57T.
constexpr uint8_t kRailStepPin = 4;
constexpr uint8_t kRailDirPin = 5;
constexpr uint8_t kRailEnablePin = 6;
// CL57T ALM output (optocoupler) to this pin, emitter to GND, INPUT_PULLUP.
constexpr uint8_t kRailAlarmPin = 7;
// LOW = alarm when the ALM transistor conducts on alarm. Check on the bench
// by unplugging the motor encoder cable (the driver should alarm).
constexpr bool kRailAlarmActiveLow = true;
// Limit switches, NORMALLY CLOSED to GND, INPUT_PULLUP: HIGH = triggered or
// broken wire. Low end = home. The overtravel switches beyond them are wired
// into the e-stop loop, not to the Teensy.
constexpr uint8_t kRailLowLimitPin = 8;
constexpr uint8_t kRailHighLimitPin = 9;
constexpr uint32_t kRailSwitchDebounceMs = 5;

constexpr bool kRailDirInvert = false;       // flip if HOME drives away from the home switch
constexpr bool kRailEnaHighDisables = true;  // CL57T: ENA driven = motor off (check)

// Forget the home position whenever the rail driver is disabled. With the
// driver off the carriage can be pushed by hand and the step count would be
// wrong. Set false only if you always re-home after moving it by hand.
constexpr bool kRailForgetHomeOnDisable = true;

// Motion. 1600 steps/rev (CL57T DIP switches) on a 100 mm/rev pulley.
constexpr float kRailStepsPerM = 16000.0f;
constexpr float kRailMaxSpeedMps = 0.10f;  // bring-up value; sizing allows 0.25
constexpr float kRailAccelMps2 = 0.5f;     // bring-up value; sizing allows 1.0
// Soft limits from home (m). Travel on 1 m rails is about 0.64 m; measure
// the real distance to the high switch and set kRailSoftMaxM a little short.
constexpr float kRailSoftMinM = 0.005f;
constexpr float kRailSoftMaxM = 0.30f;  // bring-up value, extend once measured

}  // namespace config
