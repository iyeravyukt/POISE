// POISE firmware entry point (Teensy 4.1).
//
// The laptop sends line commands over USB serial (see firmware/README.md).
// This sketch runs the joint drivers (moteus over CAN-FD), the tip load cell
// (NAU7802), the e-stop status inputs, the rail stepper and its limit
// switches, and the software safety layer.
//
// NOT YET TESTED ON HARDWARE. Bring up one joint first with the
// shoulder_bringup environment and docs/firmware-bringup.md.
//
// Not covered yet: the elbow/wrist belt coupling (see joint.h).
#include <Arduino.h>
#include <Wire.h>

#include "config.h"
#include "hw/teensy_can.h"
#include "hw/teensy_hal.h"
#include "hw/teensy_stepper.h"
#include "poise_core.h"

using namespace poise;

namespace {

enum class JointMode : uint8_t { Off, Torque, Position };

TeensyCanFd can_bus;
ArduinoTime clock_source;
ArduinoI2c i2c(Wire);

MoteusServo servos[kNumJoints] = {
    MoteusServo(can_bus, config::kMoteusId[0], config::kHostCanId),
    MoteusServo(can_bus, config::kMoteusId[1], config::kHostCanId),
    MoteusServo(can_bus, config::kMoteusId[2], config::kHostCanId),
    MoteusServo(can_bus, config::kMoteusId[3], config::kHostCanId),
    MoteusServo(can_bus, config::kMoteusId[4], config::kHostCanId),
};
MoteusTorqueDriver drivers[kNumJoints] = {
    MoteusTorqueDriver(servos[0], config::kMaxTorqueNm[0], config::kMoteusWatchdogS),
    MoteusTorqueDriver(servos[1], config::kMaxTorqueNm[1], config::kMoteusWatchdogS),
    MoteusTorqueDriver(servos[2], config::kMaxTorqueNm[2], config::kMoteusWatchdogS),
    MoteusTorqueDriver(servos[3], config::kMaxTorqueNm[3], config::kMoteusWatchdogS),
    MoteusTorqueDriver(servos[4], config::kMaxTorqueNm[4], config::kMoteusWatchdogS),
};
// Full scale = the joint's torque cap; slew limit 5 full-scale per second.
MotorChannel channels[kNumJoints] = {
    MotorChannel(drivers[0], 1.0f, 5.0f), MotorChannel(drivers[1], 1.0f, 5.0f),
    MotorChannel(drivers[2], 1.0f, 5.0f), MotorChannel(drivers[3], 1.0f, 5.0f),
    MotorChannel(drivers[4], 1.0f, 5.0f),
};

MoteusJointMap joint_map[kNumJoints];
JointLimits limits[kNumJoints];
JointMode mode[kNumJoints] = {};
float torque_cmd[kNumJoints] = {0};   // normalised, joint frame
float position_cmd[kNumJoints] = {0}; // radians, joint frame

Nau7802 adc(i2c, clock_source);
LoadCell load_cell(config::kLoadCellFilterAlpha);
bool adc_ok = false;
uint32_t last_adc_ms = 0;

RailConfig railConfig() {
  RailConfig c;
  c.steps_per_m = config::kRailStepsPerM;
  c.max_speed_mps = config::kRailMaxSpeedMps;
  c.accel_mps2 = config::kRailAccelMps2;
  c.soft_min_m = config::kRailSoftMinM;
  c.soft_max_m = config::kRailSoftMaxM;
  return c;
}
TeensyStepper rail_out(config::kRailStepPin, config::kRailDirPin, config::kRailEnablePin,
                       config::kRailDirInvert, config::kRailEnaHighDisables);
RailAxis rail(rail_out, railConfig());
LimitSwitch rail_low(config::kRailSwitchDebounceMs);
LimitSwitch rail_high(config::kRailSwitchDebounceMs);
bool rail_alarm = false;

EStopMonitor estop(config::kEStopDebounceMs);
Watchdog watchdog(config::kWatchdogTimeoutMs);
FaultLatch faults;
LineBuffer rx;
bool motors_enabled = false;
uint32_t last_tick_us = 0;

bool present(uint8_t j) { return j < kNumJoints && config::kJointPresent[j]; }

float jointPosition(uint8_t j) { return joint_map[j].toJointRad(servos[j].state().position_rev); }

void disableRail() {
  if (!config::kRailPresent) return;
  rail.disable();
  if (config::kRailForgetHomeOnDisable) rail.invalidateHome();
}

void disableAll() {
  motors_enabled = false;
  disableRail();
  for (uint8_t j = 0; j < kNumJoints; ++j) {
    mode[j] = JointMode::Off;
    torque_cmd[j] = 0.0f;
    if (present(j)) {
      channels[j].disable();  // sends a moteus stop
    }
  }
}

void trip(uint16_t fault, const char* why) {
  const bool was_enabled = motors_enabled;
  faults.raise(fault);
  disableAll();
  if (was_enabled) {
    Serial.print("FAULT ");
    Serial.println(why);
  }
}

bool loadCellHealthy(uint32_t now) {
  return adc_ok && load_cell.isCalibrated() && (now - last_adc_ms) <= config::kLoadCellStaleMs;
}

// Why the motors may not be enabled right now, or nullptr if they may.
const char* enableBlocker(uint32_t now) {
  if (faults.active()) return "fault active";
  if (!estop.motorPowerOn()) return "no motor power (e-stop or contactor)";
  if (config::kRequireLoadCell && !loadCellHealthy(now)) return "load cell not ready";
  if (config::kRailPresent && rail_alarm) return "rail driver alarm";
  for (uint8_t j = 0; j < kNumJoints; ++j) {
    if (!present(j)) continue;
    if (servos[j].replyOlderThan(now, config::kCanTimeoutMs)) return "joint not replying";
    if (servos[j].faulted()) return "joint driver fault";
    if (!limits[j].inRange(jointPosition(j))) return "joint outside soft limits";
  }
  return nullptr;
}

void printFloat(float v, int digits) {
  if (isnan(v)) {
    Serial.print("nan");
  } else {
    Serial.print(v, digits);
  }
}

void sendStatus() {
  Serial.print("STATUS en=");
  Serial.print(motors_enabled ? 1 : 0);
  Serial.print(" pwr=");
  Serial.print(estop.motorPowerOn() ? 1 : 0);
  Serial.print(" lc=");
  Serial.print(adc_ok ? 1 : 0);
  Serial.print(" faults=0x");
  Serial.print(faults.faults(), HEX);
  if (config::kRailPresent) {
    Serial.print(" rail=");
    Serial.print(RailAxis::stateName(rail.state()));
    Serial.print(" homed=");
    Serial.print(rail.homed() ? 1 : 0);
  }
  Serial.println();
}

void sendState(uint32_t now) {
  Serial.print("STATE t=");
  Serial.print(now);
  Serial.print(" en=");
  Serial.print(motors_enabled ? 1 : 0);
  Serial.print(" faults=0x");
  Serial.print(faults.faults(), HEX);
  Serial.print(" f=");
  printFloat(load_cell.force(), 3);
  if (config::kRailPresent) {
    // j0=<m>,<m/s>,<homed 0/1>,<state>
    Serial.print(" j0=");
    printFloat(rail.position(), 5);
    Serial.print(',');
    printFloat(rail.velocity(), 4);
    Serial.print(',');
    Serial.print(rail.homed() ? 1 : 0);
    Serial.print(',');
    Serial.print(RailAxis::stateName(rail.state()));
  }
  for (uint8_t j = 0; j < kNumJoints; ++j) {
    if (!present(j)) continue;
    const MoteusState& s = servos[j].state();
    Serial.print(" j");
    Serial.print(j);
    Serial.print('=');
    printFloat(jointPosition(j), 4);
    Serial.print(',');
    printFloat(joint_map[j].toJointRadPerS(s.velocity_hz), 4);
    Serial.print(',');
    printFloat(joint_map[j].toJointTorque(s.torque_nm), 3);
    Serial.print(',');
    Serial.print(static_cast<int>(s.mode));
    Serial.print(',');
    Serial.print(s.fault);
  }
  Serial.println();
}

void handle(const Command& cmd, uint32_t now) {
  switch (cmd.type) {
    case CommandType::Ping:
      Serial.println("PONG");
      break;
    case CommandType::Status:
      sendStatus();
      break;
    case CommandType::State:
      sendState(now);
      break;
    case CommandType::Enable:
      if (cmd.value > 0.5f) {
        const char* why = enableBlocker(now);
        if (why != nullptr) {
          Serial.print("ERR ");
          Serial.println(why);
          return;
        }
        for (uint8_t j = 0; j < kNumJoints; ++j) {
          if (present(j)) channels[j].enable();
        }
        if (config::kRailPresent) rail.enable(now);
        motors_enabled = true;
      } else {
        disableAll();
        faults.clear();  // disabling is how the host acknowledges a fault
        rail.clearFaults();
      }
      Serial.println("OK");
      break;
    case CommandType::JointCommand:
      if (!motors_enabled) {
        Serial.println("ERR disabled");
        return;
      }
      if (cmd.joint == poise::index(JointId::Rail)) {
        Serial.println("ERR rail is position only (POS 0 <m>)");
        return;
      }
      if (!present(cmd.joint)) {
        Serial.println("ERR joint not present");
        return;
      }
      mode[cmd.joint] = JointMode::Torque;
      torque_cmd[cmd.joint] = cmd.value;
      Serial.println("OK");
      break;
    case CommandType::Position:
      if (!motors_enabled) {
        Serial.println("ERR disabled");
        return;
      }
      if (cmd.joint == poise::index(JointId::Rail)) {
        if (!config::kRailPresent) {
          Serial.println("ERR rail not present");
        } else if (!rail.homed()) {
          Serial.println("ERR rail not homed (HOME)");
        } else if (!rail.moveTo(cmd.value)) {
          Serial.println("ERR rail outside soft limits or busy homing");
        } else {
          Serial.println("OK");
        }
        return;
      }
      if (!present(cmd.joint)) {
        Serial.println("ERR joint not present");
        return;
      }
      if (!limits[cmd.joint].inRange(cmd.value)) {
        Serial.println("ERR outside soft limits");
        return;
      }
      mode[cmd.joint] = JointMode::Position;
      position_cmd[cmd.joint] = cmd.value;
      Serial.println("OK");
      break;
    case CommandType::Tare:
      if (!adc_ok) {
        Serial.println("ERR no load cell");
        return;
      }
      load_cell.tare();
      Serial.println("OK");
      break;
    case CommandType::Calibrate:
      if (!adc_ok) {
        Serial.println("ERR no load cell");
        return;
      }
      if (!load_cell.calibrate(load_cell.filteredRaw(), cmd.value)) {
        Serial.println("ERR reading equals tare");
        return;
      }
      Serial.print("OK scale_n_per_count=");
      Serial.println(load_cell.scale(), 9);
      break;
    case CommandType::Home:
      if (!config::kRailPresent) {
        Serial.println("ERR rail not present");
      } else if (!motors_enabled) {
        Serial.println("ERR disabled");
      } else if (!rail.startHoming()) {
        Serial.println("ERR rail fault");
      } else {
        Serial.println("OK");
      }
      break;
    case CommandType::Stop:
      if (config::kRailPresent) rail.stop();
      Serial.println("OK");
      break;
    case CommandType::Invalid:
      Serial.println("ERR parse");
      break;
  }
}

void railTick(uint32_t now, float dt_s) {
  if (!config::kRailPresent) return;
  rail.update(now, dt_s, rail_low.triggered(), rail_high.triggered(), rail_alarm);
  const uint16_t rf = rail.faults();
  if (rf != 0 && (faults.faults() & rf) != rf) {
    // A rail fault stops the whole arm: it may mean the carriage hit something.
    if (rf & kFaultRailDriver) {
      trip(rf, "rail driver alarm");
    } else if (rf & kFaultRailHoming) {
      trip(rf, "rail homing failed");
    } else {
      trip(rf, "rail limit switch");
    }
  }
}

void controlTick(uint32_t now, float dt_s) {
  railTick(now, dt_s);
  for (uint8_t j = 0; j < kNumJoints; ++j) {
    if (!present(j)) continue;
    MoteusServo& s = servos[j];
    if (!motors_enabled || mode[j] == JointMode::Off) {
      s.query();  // keep state fresh; the servo stays stopped
      continue;
    }
    if (mode[j] == JointMode::Torque) {
      // Soft limits: only allow torque that drives the joint back into range.
      const float limited = limits[j].limitCommand(jointPosition(j), torque_cmd[j]);
      channels[j].command(joint_map[j].sign * limited, dt_s);
    } else {
      MoteusPositionCommand c;
      c.position_rev = joint_map[j].toRev(position_cmd[j]);
      c.max_torque_nm = config::kMaxTorqueNm[j];
      c.watchdog_timeout_s = config::kMoteusWatchdogS;
      c.velocity_limit_hz = config::kPositionVelocityLimitHz;
      c.accel_limit_hz_s = config::kPositionAccelLimitHz2;
      s.position(c);
    }
  }

  if (!motors_enabled) return;
  for (uint8_t j = 0; j < kNumJoints; ++j) {
    if (!present(j)) continue;
    if (servos[j].replyOlderThan(now, config::kCanTimeoutMs)) {
      trip(kFaultCanTimeout, "can timeout");
      return;
    }
    if (servos[j].faulted()) {
      trip(kFaultDriver, moteusFaultName(servos[j].state().fault));
      return;
    }
  }
  const float f = load_cell.force();
  if (!isnan(f) && fabsf(f) > config::kMaxForceN) {
    trip(kFaultOverForce, "over force");
    return;
  }
  if (config::kRequireLoadCell && !loadCellHealthy(now)) {
    trip(kFaultLoadCell, "load cell");
  }
}

}  // namespace

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(config::kEStopStatusPin, INPUT_PULLUP);
  pinMode(config::kContactorAuxPin, INPUT_PULLUP);
  pinMode(config::kRailLowLimitPin, INPUT_PULLUP);
  pinMode(config::kRailHighLimitPin, INPUT_PULLUP);
  pinMode(config::kRailAlarmPin, INPUT_PULLUP);
  if (config::kRailPresent) rail_out.begin();
  Serial.begin(config::kSerialBaud);

  for (uint8_t j = 0; j < kNumJoints; ++j) {
    joint_map[j].sign = config::kJointSign[j];
    joint_map[j].offset_rad = config::kJointOffsetRad[j];
    limits[j] = JointLimits{config::kJointMinRad[j], config::kJointMaxRad[j]};
  }

  if (!can_bus.begin()) faults.raise(kFaultDriver);

  Wire.begin();
  Wire.setClock(config::kI2cClockHz);
  adc_ok = adc.begin() == Nau7802::Status::Ok;
  if (config::kLoadCellScaleNPerCount != 0.0f) load_cell.setScale(config::kLoadCellScaleNPerCount);

  // Make sure every driver starts stopped.
  for (uint8_t j = 0; j < kNumJoints; ++j) {
    if (present(j)) servos[j].stop();
  }
  last_tick_us = micros();
}

void loop() {
  const uint32_t now = millis();

  while (Serial.available() > 0) {
    if (rx.push(static_cast<char>(Serial.read()))) {
      watchdog.feed(now);
      handle(parseCommand(rx.line()), now);
    }
  }

  CanFdFrame frame;
  while (can_bus.receive(frame)) {
    for (uint8_t j = 0; j < kNumJoints; ++j) {
      if (present(j) && servos[j].handle(frame, now)) break;
    }
  }

  estop.update(digitalRead(config::kEStopStatusPin) == LOW,
               digitalRead(config::kContactorAuxPin) == LOW, now);
  if (motors_enabled && !estop.motorPowerOn()) trip(kFaultEStop, "e-stop");
  // Without motor power the carriage can coast or be pushed: home is gone.
  if (!estop.motorPowerOn()) rail.invalidateHome();

  rail_low.update(digitalRead(config::kRailLowLimitPin) == HIGH, now);
  rail_high.update(digitalRead(config::kRailHighLimitPin) == HIGH, now);
  rail_alarm = (digitalRead(config::kRailAlarmPin) == LOW) == config::kRailAlarmActiveLow;

  int32_t counts;
  if (adc_ok && adc.poll(counts)) {
    load_cell.update(counts);
    last_adc_ms = now;
  }

  if (motors_enabled && watchdog.expired(now)) trip(kFaultWatchdog, "watchdog");

  const uint32_t now_us = micros();
  if (now_us - last_tick_us >= config::kControlPeriodUs) {
    const float dt = static_cast<float>(now_us - last_tick_us) * 1e-6f;
    last_tick_us = now_us;
    controlTick(now, dt);
  }

  digitalWrite(LED_BUILTIN, motors_enabled ? HIGH : LOW);
}
