// Small hardware abstraction interfaces used by the sensor drivers.
//
// Each has a Teensy/Arduino implementation in src/hw/ and a fake in the host
// unit tests. Keep these tiny: only what the drivers actually need.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace poise {

class TimeSource {
 public:
  virtual ~TimeSource() = default;
  virtual uint32_t millis() const = 0;
  virtual void delayMs(uint32_t ms) = 0;
  virtual void delayUs(uint32_t us) = 0;
};

// Register-style I2C access (7-bit addresses).
class I2cBus {
 public:
  virtual ~I2cBus() = default;
  // True if a device acknowledges at addr.
  virtual bool probe(uint8_t addr) = 0;
  virtual bool writeRegs(uint8_t addr, uint8_t reg, const uint8_t* data, size_t n) = 0;
  virtual bool readRegs(uint8_t addr, uint8_t reg, uint8_t* data, size_t n) = 0;
};

// One SPI device: chip select is handled by the implementation.
class SpiDevice {
 public:
  virtual ~SpiDevice() = default;
  // One 16-bit full-duplex transfer with chip select asserted around it.
  virtual uint16_t transfer16(uint16_t out) = 0;
};

}  // namespace poise
