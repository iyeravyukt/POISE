// Single-joint bring-up for the J1 shoulder test stand.
//
// Build and flash:  pio run -e shoulder_bringup -t upload
// Then open a serial monitor (115200 baud) and type "help".
//
// Talks to ONE moteus (the shoulder, id kServoId) and, if fitted, the
// NAU7802 load cell. It is a tool for the checklist in
// docs/firmware-bringup.md: check the CAN link, read the output encoder,
// hold and jog the joint slowly, apply small torques, and stream CSV for
// analysis/ (torque vs. current, stiffness, backlash).
//
// NOT YET TESTED ON HARDWARE. Keep a hand on the e-stop.
//
// Safety in this sketch, on top of the hardware e-stop:
//   - torque is capped at kHardMaxTorqueNm (and a lower runtime cap, "limit")
//   - moves are limited to +/- kTravelDeg around the moteus zero, at low speed
//   - every command carries a 0.1 s moteus watchdog, re-sent at 100 Hz, so
//     the driver stops on its own if this sketch hangs
//   - an active mode stops by itself after kDeadmanMs without a new command
//   - loss of replies, a moteus fault or loss of motor power stops everything
#include <Arduino.h>
#include <Wire.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "../hw/teensy_can.h"
#include "../hw/teensy_hal.h"
#include "poise_core.h"

using namespace poise;

namespace {

// ---- settings for the test stand (change here, not in the loop) ----
constexpr uint8_t kServoId = config::kMoteusId[index(JointId::Shoulder)];
constexpr float kHardMaxTorqueNm = 8.0f;   // never exceeded, whatever is typed
constexpr float kDefaultTorqueCapNm = 2.0f;
constexpr float kTravelDeg = 30.0f;        // move limit around moteus zero
constexpr float kMoveVelocityHz = 0.03f;   // ~11 deg/s at the output
constexpr float kMoveAccelHz2 = 0.1f;
constexpr float kWatchdogS = 0.1f;
constexpr uint32_t kCommandPeriodMs = 10;  // 100 Hz
constexpr uint32_t kReplyTimeoutMs = 100;
constexpr uint32_t kDeadmanMs = 30000;
constexpr float kGravity = 9.80665f;

enum class Mode : uint8_t { Stopped, Hold, Move, Torque, Ramp };

TeensyCanFd can_bus;
ArduinoTime clock_source;
ArduinoI2c i2c(Wire);
MoteusServo servo(can_bus, kServoId, config::kHostCanId);
Nau7802 adc(i2c, clock_source);
LoadCell load_cell(config::kLoadCellFilterAlpha);
EStopMonitor estop(config::kEStopDebounceMs);
LineBuffer rx;

bool adc_ok = false;
int32_t last_counts = 0;
Mode mode = Mode::Stopped;
float torque_cap = kDefaultTorqueCapNm;
float target_rev = 0.0f;
float torque_nm = 0.0f;
float ramp_peak_nm = 0.0f;
uint32_t ramp_start_ms = 0;
uint32_t ramp_ms = 0;
uint32_t mode_since_ms = 0;
uint32_t last_cmd_ms = 0;
uint32_t log_period_ms = 0;  // 0 = off
uint32_t last_log_ms = 0;
uint8_t last_reported_fault = 0;

const char* modeName(Mode m) {
  switch (m) {
    case Mode::Stopped: return "stopped";
    case Mode::Hold: return "hold";
    case Mode::Move: return "move";
    case Mode::Torque: return "torque";
    case Mode::Ramp: return "ramp";
  }
  return "?";
}

void printF(float v, int digits) {
  if (isnan(v)) Serial.print("nan");
  else Serial.print(v, digits);
}

void stopAll(const char* why) {
  servo.stop();
  if (mode != Mode::Stopped && why != nullptr) {
    Serial.print("# STOP: ");
    Serial.println(why);
  }
  mode = Mode::Stopped;
  torque_nm = 0.0f;
}

bool canStart(uint32_t now) {
  if (!estop.motorPowerOn()) {
    Serial.println("# refused: no motor power (e-stop pressed or contactor open)");
    return false;
  }
  if (servo.replyOlderThan(now, kReplyTimeoutMs)) {
    Serial.println("# refused: no reply from the servo (check CAN wiring, id, power)");
    return false;
  }
  if (servo.faulted()) {
    Serial.print("# refused: servo fault ");
    Serial.print(servo.state().fault);
    Serial.print(" (");
    Serial.print(moteusFaultName(servo.state().fault));
    Serial.println("). Send 'stop' to clear it.");
    return false;
  }
  return true;
}

void enter(Mode m, uint32_t now) {
  mode = m;
  mode_since_ms = now;
  Serial.print("# mode ");
  Serial.println(modeName(m));
}

void printState() {
  const MoteusState& s = servo.state();
  Serial.print("# id=");
  Serial.print(kServoId);
  Serial.print(" replies=");
  Serial.print(s.replies);
  Serial.print(" mode=");
  Serial.print(static_cast<int>(s.mode));
  Serial.print(" fault=");
  Serial.print(s.fault);
  Serial.print(" (");
  Serial.print(moteusFaultName(s.fault));
  Serial.println(")");
  Serial.print("# pos=");
  printF(s.position_rev * 360.0f, 3);
  Serial.print(" deg  vel=");
  printF(s.velocity_hz * 360.0f, 2);
  Serial.print(" deg/s  torque=");
  printF(s.torque_nm, 3);
  Serial.print(" Nm  iq=");
  printF(s.q_current_a, 2);
  Serial.println(" A");
  Serial.print("# bus=");
  printF(s.voltage_v, 1);
  Serial.print(" V  board=");
  printF(s.temperature_c, 0);
  Serial.print(" C  output encoder (source 1)=");
  printF(s.encoder1_rev * 360.0f, 3);
  Serial.print(" deg  encoder valid bits=0x");
  Serial.println(s.encoder_validity, HEX);
  Serial.print("# power=");
  Serial.print(estop.motorPowerOn() ? "on" : "OFF");
  Serial.print(" estop=");
  Serial.print(estop.estopPressed() ? "PRESSED" : "released");
  Serial.print(" contactor=");
  Serial.println(estop.contactorOpen() ? "open" : "closed");
  Serial.print("# load cell: ");
  if (!adc_ok) {
    Serial.println("not found");
  } else {
    Serial.print("raw=");
    Serial.print(last_counts);
    Serial.print(" filtered=");
    printF(load_cell.filteredRaw(), 1);
    Serial.print(" force=");
    printF(load_cell.force(), 3);
    Serial.println(" N");
  }
  Serial.print("# sketch mode=");
  Serial.print(modeName(mode));
  Serial.print(" torque cap=");
  printF(torque_cap, 2);
  Serial.println(" Nm");
}

void printHelp() {
  Serial.println("# POISE shoulder bring-up. Commands:");
  Serial.println("#   q              print servo, e-stop and load cell state");
  Serial.println("#   stop           stop the motor (also clears a moteus fault)");
  Serial.println("#   hold           hold the current position");
  Serial.println("#   move <deg>     go slowly to <deg> (output, from moteus zero)");
  Serial.println("#   torque <Nm>    constant output torque (kp = kd = 0)");
  Serial.println("#   ramp <Nm> <s>  torque 0 -> Nm -> 0 over <s> seconds");
  Serial.println("#   limit <Nm>     set the torque cap");
  Serial.println("#   log <hz>       stream CSV at <hz> (log 0 = off)");
  Serial.println("#   tare           zero the load cell");
  Serial.println("#   cal <kg>       calibrate with a known mass hanging on the load cell");
  Serial.println("# Active modes stop on their own after 30 s; send any command to extend.");
}

void printCsvHeader() {
  Serial.println("t_ms,mode,pos_rev,vel_hz,torque_nm,iq_a,bus_v,temp_c,fault,enc1_rev,"
                 "enc_valid,cmd_torque_nm,load_raw,force_n");
}

void printCsv(uint32_t now) {
  const MoteusState& s = servo.state();
  Serial.print(now);
  Serial.print(',');
  Serial.print(static_cast<int>(s.mode));
  Serial.print(',');
  printF(s.position_rev, 6);
  Serial.print(',');
  printF(s.velocity_hz, 5);
  Serial.print(',');
  printF(s.torque_nm, 4);
  Serial.print(',');
  printF(s.q_current_a, 3);
  Serial.print(',');
  printF(s.voltage_v, 1);
  Serial.print(',');
  printF(s.temperature_c, 0);
  Serial.print(',');
  Serial.print(s.fault);
  Serial.print(',');
  printF(s.encoder1_rev, 6);
  Serial.print(',');
  Serial.print(s.encoder_validity);
  Serial.print(',');
  printF((mode == Mode::Torque || mode == Mode::Ramp) ? torque_nm : NAN, 4);
  Serial.print(',');
  Serial.print(adc_ok ? last_counts : 0);
  Serial.print(',');
  printF(load_cell.force(), 4);
  Serial.println();
}

// Parse "<word> [a] [b]". Returns the number of numbers read.
int parseArgs(const char* line, char* word, size_t word_len, float* a, float* b) {
  while (*line == ' ') ++line;
  size_t n = 0;
  while (line[n] && line[n] != ' ' && n + 1 < word_len) {
    word[n] = line[n];
    ++n;
  }
  word[n] = '\0';
  const char* p = line + n;
  char* end = nullptr;
  int count = 0;
  *a = strtof(p, &end);
  if (end != p) {
    ++count;
    p = end;
    *b = strtof(p, &end);
    if (end != p) ++count;
  }
  return count;
}

void handleLine(const char* line, uint32_t now) {
  char word[16];
  float a = NAN, b = NAN;
  const int nargs = parseArgs(line, word, sizeof(word), &a, &b);
  if (strcmp(word, "help") == 0 || strcmp(word, "?") == 0) {
    printHelp();
    return;
  }
  // Any command (even "q") refreshes the dead-man timer.
  mode_since_ms = now;

  if (strcmp(word, "q") == 0) {
    printState();
  } else if (strcmp(word, "stop") == 0) {
    stopAll(nullptr);
    Serial.println("# stopped");
  } else if (strcmp(word, "hold") == 0) {
    if (!canStart(now)) return;
    target_rev = servo.state().position_rev;
    enter(Mode::Hold, now);
  } else if (strcmp(word, "move") == 0) {
    if (nargs < 1 || !isfinite(a)) {
      Serial.println("# usage: move <deg>");
      return;
    }
    if (fabsf(a) > kTravelDeg) {
      Serial.print("# refused: outside +/-");
      Serial.print(kTravelDeg, 0);
      Serial.println(" deg (change kTravelDeg once the stand is proven)");
      return;
    }
    if (!canStart(now)) return;
    target_rev = a / 360.0f;
    enter(Mode::Move, now);
  } else if (strcmp(word, "torque") == 0) {
    if (nargs < 1 || !isfinite(a)) {
      Serial.println("# usage: torque <Nm>");
      return;
    }
    if (!canStart(now)) return;
    torque_nm = constrain(a, -torque_cap, torque_cap);
    if (torque_nm != a) Serial.println("# clamped to the torque cap");
    enter(Mode::Torque, now);
  } else if (strcmp(word, "ramp") == 0) {
    if (nargs < 2 || !isfinite(a) || !(b > 0.2f) || b > 60.0f) {
      Serial.println("# usage: ramp <Nm> <seconds 0.2-60>");
      return;
    }
    if (!canStart(now)) return;
    ramp_peak_nm = constrain(a, -torque_cap, torque_cap);
    ramp_ms = static_cast<uint32_t>(b * 1000.0f);
    ramp_start_ms = now;
    torque_nm = 0.0f;
    enter(Mode::Ramp, now);
  } else if (strcmp(word, "limit") == 0) {
    if (nargs < 1 || !(a > 0.0f)) {
      Serial.println("# usage: limit <Nm>");
      return;
    }
    torque_cap = a > kHardMaxTorqueNm ? kHardMaxTorqueNm : a;
    Serial.print("# torque cap ");
    Serial.print(torque_cap, 2);
    Serial.println(" Nm");
  } else if (strcmp(word, "log") == 0) {
    if (nargs < 1 || a < 0.0f || a > 500.0f) {
      Serial.println("# usage: log <hz 0-500>");
      return;
    }
    log_period_ms = a > 0.0f ? static_cast<uint32_t>(1000.0f / a) : 0;
    if (log_period_ms > 0) printCsvHeader();
  } else if (strcmp(word, "tare") == 0) {
    if (!adc_ok) {
      Serial.println("# no load cell");
      return;
    }
    load_cell.tare();
    Serial.println("# tared");
  } else if (strcmp(word, "cal") == 0) {
    if (!adc_ok || nargs < 1 || !(a > 0.0f)) {
      Serial.println("# usage: cal <kg> (after tare, with the mass hanging)");
      return;
    }
    if (!load_cell.calibrate(load_cell.filteredRaw(), a * kGravity)) {
      Serial.println("# failed: reading equals tare");
      return;
    }
    Serial.print("# scale = ");
    Serial.print(load_cell.scale(), 9);
    Serial.println(" N/count -> put this in config::kLoadCellScaleNPerCount");
  } else if (word[0] != '\0') {
    Serial.println("# unknown command, type help");
  }
}

void sendCommand(uint32_t now) {
  switch (mode) {
    case Mode::Stopped:
      servo.query();
      break;
    case Mode::Hold:
    case Mode::Move: {
      MoteusPositionCommand c;
      c.position_rev = target_rev;
      c.max_torque_nm = torque_cap;
      c.watchdog_timeout_s = kWatchdogS;
      c.velocity_limit_hz = kMoveVelocityHz;
      c.accel_limit_hz_s = kMoveAccelHz2;
      servo.position(c);
      break;
    }
    case Mode::Ramp: {
      const uint32_t t = now - ramp_start_ms;
      if (t >= ramp_ms) {
        stopAll("ramp done");
        servo.query();
        return;
      }
      // Triangle: up for the first half, down for the second.
      const float x = static_cast<float>(t) / static_cast<float>(ramp_ms);
      torque_nm = ramp_peak_nm * (x < 0.5f ? 2.0f * x : 2.0f * (1.0f - x));
      servo.torque(torque_nm, torque_cap, kWatchdogS);
      break;
    }
    case Mode::Torque:
      servo.torque(torque_nm, torque_cap, kWatchdogS);
      break;
  }
}

}  // namespace

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(config::kEStopStatusPin, INPUT_PULLUP);
  pinMode(config::kContactorAuxPin, INPUT_PULLUP);
  Serial.begin(config::kSerialBaud);
  while (!Serial && millis() < 3000) {
  }

  Serial.println("# POISE shoulder bring-up (untested on hardware: e-stop within reach)");
  if (!can_bus.begin()) Serial.println("# WARNING: CAN-FD bit timing was not accepted");

  Wire.begin();
  Wire.setClock(config::kI2cClockHz);
  const Nau7802::Status st = adc.begin();
  adc_ok = st == Nau7802::Status::Ok;
  Serial.print("# NAU7802: ");
  Serial.println(toString(st));
  if (config::kLoadCellScaleNPerCount != 0.0f) load_cell.setScale(config::kLoadCellScaleNPerCount);

  servo.stop();
  printHelp();
}

void loop() {
  const uint32_t now = millis();

  while (Serial.available() > 0) {
    if (rx.push(static_cast<char>(Serial.read()))) handleLine(rx.line(), now);
  }

  CanFdFrame frame;
  while (can_bus.receive(frame)) servo.handle(frame, now);

  estop.update(digitalRead(config::kEStopStatusPin) == LOW,
               digitalRead(config::kContactorAuxPin) == LOW, now);
  if (estop.powerLostEvent()) Serial.println("# motor power lost (e-stop or contactor)");

  int32_t counts;
  if (adc_ok && adc.poll(counts)) {
    last_counts = counts;
    load_cell.update(counts);
  }

  // Safety checks for active modes.
  if (mode != Mode::Stopped) {
    if (!estop.motorPowerOn()) stopAll("motor power off");
    else if (now - mode_since_ms > kDeadmanMs) stopAll("dead-man timeout (no command for 30 s)");
    else if (servo.replyOlderThan(now, kReplyTimeoutMs)) stopAll("servo stopped replying");
  }
  if (servo.faulted() && servo.state().fault != last_reported_fault) {
    Serial.print("# servo FAULT ");
    Serial.print(servo.state().fault);
    Serial.print(": ");
    Serial.println(moteusFaultName(servo.state().fault));
    stopAll("servo fault");
  }
  last_reported_fault = servo.faulted() ? servo.state().fault : 0;

  if (now - last_cmd_ms >= kCommandPeriodMs) {
    last_cmd_ms = now;
    sendCommand(now);
  }

  if (log_period_ms > 0 && now - last_log_ms >= log_period_ms) {
    last_log_ms = now;
    printCsv(now);
  }

  digitalWrite(LED_BUILTIN, mode != Mode::Stopped ? HIGH : LOW);
}
