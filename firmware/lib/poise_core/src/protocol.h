// Line-based ASCII protocol between the laptop and the microcontroller.
//
// One command per line, fields separated by spaces, e.g.
//   PING
//   EN 1            enable motors (EN 0 disables)
//   CMD 2 0.125     joint 2 (shoulder) command, normalised [-1, 1]
//   TARE            tare the load cell
//   CAL 9.81        calibrate the load cell with a known force in newtons
//   POS 2 0.5       joint 2 position hold at 0.5 rad (moteus position loop)
//   POS 0 0.3       rail: move to 0.3 m from home (needs HOME first)
//   HOME            home the rail on its low-end switch
//   STOP            decelerate the rail to a stop
//   STATE           one line with every joint's state and the tip force
// Text keeps it easy to debug with a serial monitor. It can move to a binary
// format later if bandwidth requires it.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace poise {

enum class CommandType : uint8_t {
  Invalid,
  Ping,
  Enable,
  JointCommand,
  Tare,
  Status,
  Calibrate,
  Position,
  State,
  Home,
  Stop,
};

struct Command {
  CommandType type = CommandType::Invalid;
  uint8_t joint = 0;
  float value = 0.0f;
};

// Parses one line (without the trailing newline). Never throws or allocates.
Command parseCommand(const char* line);

// Accumulates bytes from the serial port into lines.
class LineBuffer {
 public:
  static constexpr size_t kMaxLine = 64;
  // Returns true when a complete line is ready in line(). Over-long lines are
  // discarded up to the next newline.
  bool push(char c);
  const char* line() const { return buf_; }

 private:
  char buf_[kMaxLine + 1] = {0};
  size_t len_ = 0;
  bool overflow_ = false;
};

}  // namespace poise
