// Nuvoton NAU7802 24-bit bridge ADC (load cell amplifier), over I2C.
//
// References:
//   Nuvoton NAU7802 datasheet: register map (section 11) and the power-on
//   sequence in section 9.1, which this driver follows.
//   SparkFun Qwiic Scale NAU7802 Arduino library (MIT), used as a
//   cross-check of register addresses and bit positions:
//   https://github.com/sparkfun/SparkFun_Qwiic_Scale_NAU7802_Arduino_Library
//
// The driver only talks to the chip. Turning counts into newtons (tare,
// calibration, filtering) is LoadCell's job (load_cell.h).
#pragma once

#include <stdint.h>

#include "hal.h"

namespace poise {

class Nau7802 {
 public:
  static constexpr uint8_t kAddress = 0x2A;  // fixed 7-bit address

  // Register addresses.
  enum Reg : uint8_t {
    kPuCtrl = 0x00,
    kCtrl1 = 0x01,
    kCtrl2 = 0x02,
    kAdcoB2 = 0x12,  // conversion result, MSB first, 3 bytes
    kAdc = 0x15,
    kPga = 0x1B,
    kPgaPwr = 0x1C,
    kDeviceRev = 0x1F,
  };

  // PU_CTRL bits.
  enum PuCtrlBit : uint8_t {
    kRR = 0,     // register reset
    kPUD = 1,    // power up digital
    kPUA = 2,    // power up analog
    kPUR = 3,    // power up ready (read only)
    kCS = 4,     // cycle start
    kCR = 5,     // cycle ready: a new conversion is available (read only)
    kAVDDS = 7,  // use the internal LDO for AVDD
  };

  // CTRL2 bits.
  enum Ctrl2Bit : uint8_t { kCALS = 2, kCalError = 3 };

  enum class Gain : uint8_t { x1 = 0, x2, x4, x8, x16, x32, x64, x128 };
  enum class Rate : uint8_t { sps10 = 0, sps20 = 1, sps40 = 2, sps80 = 3, sps320 = 7 };
  // Internal LDO voltage, CTRL1 bits 5:3.
  enum class Ldo : uint8_t { v4_5 = 0, v4_2, v3_9, v3_6, v3_3, v3_0, v2_7, v2_4 };

  struct Config {
    Gain gain = Gain::x128;
    Rate rate = Rate::sps80;  // 320 sps is available but noisier
    Ldo ldo = Ldo::v3_3;      // must stay below the supply minus ~0.3 V
    uint32_t ldo_settle_ms = 250;
  };

  enum class Status : uint8_t {
    Ok,
    NotFound,        // no ACK at 0x2A
    BadRevision,     // device revision nibble is not 0xF
    PowerUpTimeout,  // PUR never set
    I2cError,
    CalibrationFailed,
    CalibrationTimeout,
  };

  Nau7802(I2cBus& bus, TimeSource& time) : bus_(bus), time_(time) {}

  // Reset and configure the chip, then run the internal offset calibration.
  Status begin(const Config& config);
  Status begin() { return begin(Config()); }

  // True when a new conversion is ready (PU_CTRL.CR).
  bool dataReady();
  // Read the latest 24-bit signed conversion. Returns false on I2C error.
  bool read(int32_t& counts);
  // If a conversion is ready, read it into counts and return true.
  bool poll(int32_t& counts) { return dataReady() && read(counts); }

  // Run the internal AFE offset calibration (needed after changing gain,
  // rate or channel). Blocks up to timeout_ms.
  Status calibrateAfe(uint32_t timeout_ms = 1000);

  bool readReg(uint8_t reg, uint8_t& value);
  bool writeReg(uint8_t reg, uint8_t value);
  bool setBit(uint8_t reg, uint8_t bit, bool on);
  bool getBit(uint8_t reg, uint8_t bit, bool& on);

  // Sign-extend a 24-bit two's complement value (MSB first bytes).
  static int32_t fromBytes(const uint8_t b[3]);

 private:
  I2cBus& bus_;
  TimeSource& time_;
};

const char* toString(Nau7802::Status s);

}  // namespace poise
