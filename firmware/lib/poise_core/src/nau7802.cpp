#include "nau7802.h"

namespace poise {

bool Nau7802::readReg(uint8_t reg, uint8_t& value) {
  return bus_.readRegs(kAddress, reg, &value, 1);
}

bool Nau7802::writeReg(uint8_t reg, uint8_t value) {
  return bus_.writeRegs(kAddress, reg, &value, 1);
}

bool Nau7802::setBit(uint8_t reg, uint8_t bit, bool on) {
  uint8_t v;
  if (!readReg(reg, v)) return false;
  v = on ? static_cast<uint8_t>(v | (1u << bit)) : static_cast<uint8_t>(v & ~(1u << bit));
  return writeReg(reg, v);
}

bool Nau7802::getBit(uint8_t reg, uint8_t bit, bool& on) {
  uint8_t v;
  if (!readReg(reg, v)) return false;
  on = (v >> bit) & 1u;
  return true;
}

int32_t Nau7802::fromBytes(const uint8_t b[3]) {
  uint32_t u = (static_cast<uint32_t>(b[0]) << 16) | (static_cast<uint32_t>(b[1]) << 8) | b[2];
  if (u & 0x800000u) u |= 0xFF000000u;  // sign extend bit 23
  return static_cast<int32_t>(u);
}

Nau7802::Status Nau7802::begin(const Config& config) {
  if (!bus_.probe(kAddress) && !bus_.probe(kAddress)) return Status::NotFound;

  // 9.1 step 1: register reset (set RR, then clear it).
  if (!setBit(kPuCtrl, kRR, true)) return Status::I2cError;
  time_.delayMs(1);
  if (!setBit(kPuCtrl, kRR, false)) return Status::I2cError;

  // 9.1 step 2-3: power up digital and analog, wait for PUR.
  if (!setBit(kPuCtrl, kPUD, true) || !setBit(kPuCtrl, kPUA, true)) return Status::I2cError;
  bool ready = false;
  for (int i = 0; i < 100 && !ready; ++i) {
    if (!getBit(kPuCtrl, kPUR, ready)) return Status::I2cError;
    if (!ready) time_.delayMs(1);
  }
  if (!ready) return Status::PowerUpTimeout;

  uint8_t rev;
  if (!readReg(kDeviceRev, rev)) return Status::I2cError;
  if ((rev & 0x0F) != 0x0F) return Status::BadRevision;

  // LDO voltage (CTRL1[5:3]) and internal LDO enable (PU_CTRL.AVDDS).
  uint8_t ctrl1;
  if (!readReg(kCtrl1, ctrl1)) return Status::I2cError;
  ctrl1 = static_cast<uint8_t>((ctrl1 & 0b11000111) | (static_cast<uint8_t>(config.ldo) << 3));
  // Gain (CTRL1[2:0]).
  ctrl1 = static_cast<uint8_t>((ctrl1 & 0b11111000) | static_cast<uint8_t>(config.gain));
  if (!writeReg(kCtrl1, ctrl1)) return Status::I2cError;
  if (!setBit(kPuCtrl, kAVDDS, true)) return Status::I2cError;

  // Conversion rate (CTRL2[6:4]).
  uint8_t ctrl2;
  if (!readReg(kCtrl2, ctrl2)) return Status::I2cError;
  ctrl2 = static_cast<uint8_t>((ctrl2 & 0b10001111) | (static_cast<uint8_t>(config.rate) << 4));
  if (!writeReg(kCtrl2, ctrl2)) return Status::I2cError;

  // Turn off the ADC clock chopper: REG 0x15 bits 5:4 = 11 (datasheet 9.1,
  // same as the SparkFun library).
  uint8_t adc;
  if (!readReg(kAdc, adc)) return Status::I2cError;
  if (!writeReg(kAdc, static_cast<uint8_t>(adc | 0x30))) return Status::I2cError;

  // Enable the PGA output bypass capacitor (PGA_PWR bit 7) and keep
  // PGA.LDOMODE (bit 6) clear for the better-accuracy mode.
  if (!setBit(kPgaPwr, 7, true)) return Status::I2cError;
  if (!setBit(kPga, 6, false)) return Status::I2cError;

  // Let AVDD settle, start conversions, then calibrate the analog front end.
  time_.delayMs(config.ldo_settle_ms);
  if (!setBit(kPuCtrl, kCS, true)) return Status::I2cError;
  return calibrateAfe();
}

Nau7802::Status Nau7802::calibrateAfe(uint32_t timeout_ms) {
  uint8_t ctrl2;
  if (!readReg(kCtrl2, ctrl2)) return Status::I2cError;
  ctrl2 = static_cast<uint8_t>(ctrl2 & 0xFC);  // CALMOD = 00: internal offset
  if (!writeReg(kCtrl2, ctrl2)) return Status::I2cError;
  if (!setBit(kCtrl2, kCALS, true)) return Status::I2cError;

  const uint32_t start = time_.millis();
  while (true) {
    bool busy;
    if (!getBit(kCtrl2, kCALS, busy)) return Status::I2cError;
    if (!busy) break;
    if (time_.millis() - start > timeout_ms) return Status::CalibrationTimeout;
    time_.delayMs(1);
  }
  bool err;
  if (!getBit(kCtrl2, kCalError, err)) return Status::I2cError;
  return err ? Status::CalibrationFailed : Status::Ok;
}

bool Nau7802::dataReady() {
  bool cr = false;
  return getBit(kPuCtrl, kCR, cr) && cr;
}

bool Nau7802::read(int32_t& counts) {
  uint8_t b[3];
  if (!bus_.readRegs(kAddress, kAdcoB2, b, 3)) return false;
  counts = fromBytes(b);
  return true;
}

const char* toString(Nau7802::Status s) {
  switch (s) {
    case Nau7802::Status::Ok: return "ok";
    case Nau7802::Status::NotFound: return "not found at 0x2A";
    case Nau7802::Status::BadRevision: return "unexpected revision id";
    case Nau7802::Status::PowerUpTimeout: return "power-up timeout";
    case Nau7802::Status::I2cError: return "I2C error";
    case Nau7802::Status::CalibrationFailed: return "AFE calibration failed";
    case Nau7802::Status::CalibrationTimeout: return "AFE calibration timeout";
  }
  return "?";
}

}  // namespace poise
