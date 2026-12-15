// mjbots moteus CAN-FD register protocol: frame encoding and reply decoding.
//
// Written from the mjbots documentation (moteus repository, docs/):
//   protocol/can.md        CAN ID layout, subframe types, varuint, NOP padding
//   protocol/registers.md  register numbers, integer scalings, fault codes
//   integration/can-fd.md  1 Mbit/s nominal, 5 Mbit/s data, sample point 0.666
// https://github.com/mjbots/moteus/tree/main/docs
//
// The unit tests check the encoder and decoder against the example frames
// printed in those documents, byte for byte.
//
// Units follow moteus: positions in revolutions, velocities in revolutions/s,
// torques in N*m, all measured at the *output* of the configured
// motor_position.rotor_to_output_ratio (i.e. after the cycloidal gearbox).
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace poise {
namespace moteus {

// Register 0x000 values (registers.md, "0x000 - Mode").
enum class Mode : uint8_t {
  Stopped = 0,
  Fault = 1,
  Preparing1 = 2,
  Preparing2 = 3,
  Preparing3 = 4,
  Pwm = 5,
  Voltage = 6,
  VoltageFoc = 7,
  VoltageDq = 8,
  Current = 9,
  Position = 10,
  Timeout = 11,
  ZeroVelocity = 12,
  StayWithin = 13,
  MeasureInductance = 14,
  Brake = 15,
};

// Register numbers used by POISE (registers.md).
namespace reg {
constexpr uint16_t kMode = 0x000;
constexpr uint16_t kPosition = 0x001;
constexpr uint16_t kVelocity = 0x002;
constexpr uint16_t kTorque = 0x003;
constexpr uint16_t kQCurrent = 0x004;
constexpr uint16_t kDCurrent = 0x005;
constexpr uint16_t kAbsPosition = 0x006;
constexpr uint16_t kPower = 0x007;
constexpr uint16_t kMotorTemperature = 0x00a;
constexpr uint16_t kTrajectoryComplete = 0x00b;
constexpr uint16_t kHomeState = 0x00c;
constexpr uint16_t kVoltage = 0x00d;
constexpr uint16_t kTemperature = 0x00e;
constexpr uint16_t kFault = 0x00f;
constexpr uint16_t kCommandPosition = 0x020;
constexpr uint16_t kCommandVelocity = 0x021;
constexpr uint16_t kCommandFeedforwardTorque = 0x022;
constexpr uint16_t kCommandKpScale = 0x023;
constexpr uint16_t kCommandKdScale = 0x024;
constexpr uint16_t kCommandMaxTorque = 0x025;
constexpr uint16_t kCommandStopPosition = 0x026;  // deprecated, never written
constexpr uint16_t kCommandWatchdogTimeout = 0x027;
constexpr uint16_t kCommandVelocityLimit = 0x028;
constexpr uint16_t kCommandAccelLimit = 0x029;
constexpr uint16_t kCommandKiLimitScale = 0x02b;
constexpr uint16_t kControlPosition = 0x038;
constexpr uint16_t kControlVelocity = 0x039;
constexpr uint16_t kControlTorque = 0x03a;
constexpr uint16_t kPositionError = 0x03b;
constexpr uint16_t kEncoder0Position = 0x050;
constexpr uint16_t kEncoder0Velocity = 0x051;
constexpr uint16_t kEncoder1Position = 0x052;
constexpr uint16_t kEncoder1Velocity = 0x053;
constexpr uint16_t kEncoderValidity = 0x058;
constexpr uint16_t kSetOutputNearest = 0x130;
constexpr uint16_t kSetOutputExact = 0x131;
}  // namespace reg

// Value resolution of a subframe (the 2-bit field in the subframe type).
enum class Res : uint8_t { Int8 = 0, Int16 = 1, Int32 = 2, F32 = 3 };

// Physical quantity of a register, which selects the integer scaling.
enum class Quantity : uint8_t {
  Raw,  // mode, fault code, bit fields: integer value as-is
  Position,
  Velocity,
  Acceleration,
  Torque,
  Current,
  Voltage,
  Temperature,
  Time,
  Power,
  Pwm,  // also kp/kd scale
};

Quantity quantityOf(uint16_t reg);

// Size of one value in bytes for a resolution.
inline size_t resBytes(Res r) {
  return r == Res::Int8 ? 1 : (r == Res::Int16 ? 2 : 4);
}

// Integer -> physical value using the mappings in registers.md. The most
// negative integer is the documented "unset" value and decodes to NaN for
// every scaled quantity.
float decodeInt(Quantity q, Res r, int32_t raw);

// Subframe type bytes (can.md, "Subframes").
constexpr uint8_t kWriteBase = 0x00;
constexpr uint8_t kReadBase = 0x10;
constexpr uint8_t kReplyBase = 0x20;
constexpr uint8_t kWriteError = 0x30;
constexpr uint8_t kReadError = 0x31;
constexpr uint8_t kNop = 0x50;

// CAN arbitration id: bits 0-6 destination, bits 8-14 source, bit 15 asks
// the servo to reply, bits 16-28 the can.prefix (default 0).
inline uint32_t arbitrationId(uint8_t source, uint8_t dest, bool reply_requested,
                              uint16_t prefix = 0) {
  return (static_cast<uint32_t>(prefix & 0x1fff) << 16) | (reply_requested ? 0x8000u : 0u) |
         (static_cast<uint32_t>(source & 0x7f) << 8) | (dest & 0x7f);
}

// Builds the payload of one CAN-FD frame from subframes. Every method returns
// false (and leaves ok() false) if the 64-byte frame would overflow.
class FrameWriter {
 public:
  FrameWriter(uint8_t* buf, size_t capacity) : buf_(buf), cap_(capacity) {}

  bool writeInt8(uint16_t start, const int8_t* values, size_t n);
  bool writeInt16(uint16_t start, const int16_t* values, size_t n);
  bool writeInt32(uint16_t start, const int32_t* values, size_t n);
  bool writeF32(uint16_t start, const float* values, size_t n);
  bool writeF32(uint16_t start, float value) { return writeF32(start, &value, 1); }
  bool writeMode(Mode mode);

  // Ask for n consecutive registers starting at start, at resolution r.
  bool read(Res r, uint16_t start, size_t n);

  // Pad with NOP (0x50) up to the next valid CAN-FD length.
  // Returns the padded size (0 on overflow).
  size_t finish();

  size_t size() const { return len_; }
  bool ok() const { return ok_; }

 private:
  bool header(uint8_t base, Res r, size_t n, uint16_t start);
  bool put(uint8_t b);
  bool putVaruint(uint32_t v);

  uint8_t* buf_;
  size_t cap_;
  size_t len_ = 0;
  bool ok_ = true;
};

// One decoded register value from a reply subframe.
struct RegisterValue {
  uint16_t reg;
  float value;  // physical units (see Quantity); raw integer for Quantity::Raw
};

// One error subframe (0x30 write error / 0x31 read error).
struct RegisterError {
  uint16_t reg;
  uint32_t code;
  bool write;
};

struct ParseResult {
  size_t values = 0;  // entries written to the values array
  size_t errors = 0;  // entries written to the errors array
  bool ok = false;    // false on a malformed frame or a full output array
};

// Decode a reply payload (reply, error and NOP subframes).
ParseResult parseReply(const uint8_t* data, size_t len, RegisterValue* values,
                       size_t max_values, RegisterError* errors, size_t max_errors);

}  // namespace moteus
}  // namespace poise
