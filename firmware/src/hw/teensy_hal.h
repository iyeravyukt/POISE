// Arduino implementations of the poise_core HAL interfaces (hal.h).
#pragma once

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>

#include "hal.h"

namespace poise {

class ArduinoTime : public TimeSource {
 public:
  uint32_t millis() const override { return ::millis(); }
  void delayMs(uint32_t ms) override { ::delay(ms); }
  void delayUs(uint32_t us) override { ::delayMicroseconds(us); }
};

class ArduinoI2c : public I2cBus {
 public:
  explicit ArduinoI2c(TwoWire& wire) : wire_(wire) {}

  bool probe(uint8_t addr) override {
    wire_.beginTransmission(addr);
    return wire_.endTransmission() == 0;
  }

  bool writeRegs(uint8_t addr, uint8_t reg, const uint8_t* data, size_t n) override {
    wire_.beginTransmission(addr);
    wire_.write(reg);
    for (size_t i = 0; i < n; ++i) wire_.write(data[i]);
    return wire_.endTransmission() == 0;
  }

  bool readRegs(uint8_t addr, uint8_t reg, uint8_t* data, size_t n) override {
    wire_.beginTransmission(addr);
    wire_.write(reg);
    if (wire_.endTransmission(false) != 0) return false;  // repeated start
    if (wire_.requestFrom(addr, static_cast<uint8_t>(n)) != n) return false;
    for (size_t i = 0; i < n; ++i) data[i] = static_cast<uint8_t>(wire_.read());
    return true;
  }

 private:
  TwoWire& wire_;
};

// One SPI device with its own chip-select pin, SPI mode 0 (MA600).
class ArduinoSpiDevice : public SpiDevice {
 public:
  ArduinoSpiDevice(SPIClass& spi, uint8_t cs_pin, uint32_t clock_hz)
      : spi_(spi), cs_(cs_pin), settings_(clock_hz, MSBFIRST, SPI_MODE0) {}

  void begin() {
    pinMode(cs_, OUTPUT);
    digitalWrite(cs_, HIGH);
    spi_.begin();
  }

  uint16_t transfer16(uint16_t out) override {
    spi_.beginTransaction(settings_);
    digitalWrite(cs_, LOW);
    const uint16_t in = spi_.transfer16(out);
    digitalWrite(cs_, HIGH);
    spi_.endTransaction();
    return in;
  }

 private:
  SPIClass& spi_;
  uint8_t cs_;
  SPISettings settings_;
};

}  // namespace poise
