// POISE firmware entry point.
//
// Hardware drivers (motor drivers, encoder interface, load cell amplifier) are
// not chosen yet, so this sketch only runs the serial protocol, watchdog and
// fault handling. Each TODO(hw) marks where a real driver plugs in.
#include <Arduino.h>

#include "config.h"
#include "poise_core.h"

using namespace poise;

namespace {

Watchdog watchdog(config::kWatchdogTimeoutMs);
FaultLatch faults;
LineBuffer rx;
bool motors_enabled = false;
float joint_command[kNumJoints] = {0};

void disableAll() {
  motors_enabled = false;
  for (float& c : joint_command) c = 0.0f;
  // TODO(hw): MotorChannel::disable() for every joint.
}

void sendStatus() {
  Serial.print("STATUS en=");
  Serial.print(motors_enabled ? 1 : 0);
  Serial.print(" faults=0x");
  Serial.println(faults.faults(), HEX);
}

void handle(const Command& cmd) {
  switch (cmd.type) {
    case CommandType::Ping:
      Serial.println("PONG");
      break;
    case CommandType::Status:
      sendStatus();
      break;
    case CommandType::Enable:
      if (cmd.value > 0.5f) {
        if (faults.active()) {
          Serial.println("ERR fault active");
          return;
        }
        motors_enabled = true;
        // TODO(hw): MotorChannel::enable() for every joint.
      } else {
        disableAll();
        faults.clear();  // disabling is how the host acknowledges a fault
      }
      Serial.println("OK");
      break;
    case CommandType::JointCommand:
      if (!motors_enabled) {
        Serial.println("ERR disabled");
        return;
      }
      joint_command[cmd.joint] = cmd.value;
      Serial.println("OK");
      break;
    case CommandType::Tare:
      // TODO(hw): load_cell.tare() once the amplifier is wired.
      Serial.println("OK");
      break;
    case CommandType::Invalid:
      Serial.println("ERR parse");
      break;
  }
}

}  // namespace

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(config::kSerialBaud);
  // TODO(hw): set up encoder bus, motor drivers, load cell amplifier and the
  // rail limit switch inputs.
}

void loop() {
  const uint32_t now = millis();

  while (Serial.available() > 0) {
    if (rx.push(static_cast<char>(Serial.read()))) {
      watchdog.feed(now);
      handle(parseCommand(rx.line()));
    }
  }

  if (motors_enabled && watchdog.expired(now)) {
    faults.raise(kFaultWatchdog);
    disableAll();
    Serial.println("FAULT watchdog");
  }

  // TODO(hw): read encoders, rail limit switches and load cell; apply
  // JointLimits and MotorChannel::command() at a fixed control rate.

  digitalWrite(LED_BUILTIN, motors_enabled ? HIGH : LOW);
}
