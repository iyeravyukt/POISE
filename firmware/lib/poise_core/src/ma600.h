// MPS MA600 magnetic angle sensor, read directly over SPI.
//
// In the POISE architecture the output-side MA600 on each joint plugs into
// the moteus AUX2 port and moteus reads it (see moteus
// docs/guides/dual-encoders.md); the Teensy then gets the angle from
// register 0x052 in MoteusState::encoder1_rev. This class is for the cases
// where the Teensy has to read an MA600 itself, for example a reference
// encoder on the test stand or a joint without a moteus.
//
// Protocol, as implemented in moteus fw/ma732.h (Apache-2.0, mjbots):
//   SPI mode 0, 16-bit words.
//   Angle:         send 0x0000, the reply is the 16-bit angle (65536 counts/turn).
//   Read register: send 0xD200 | reg, wait ~2 us, send 0x0000; value = reply & 0xFF.
// Register writes go to non-volatile memory with a limited number of write
// cycles, so this driver deliberately has no write function. Configure the
// filter/BCT through moteus or a one-off sketch if ever needed.
#pragma once

#include <stdint.h>

#include "hal.h"

namespace poise {

class Ma600 {
 public:
  static constexpr uint32_t kCountsPerTurn = 65536;

  Ma600(SpiDevice& spi, TimeSource& time) : spi_(spi), time_(time) {}

  // Raw 16-bit angle, 0 to 65535 for one turn.
  uint16_t readAngle() { return spi_.transfer16(0x0000); }

  // Read one 8-bit configuration register.
  uint8_t readRegister(uint8_t reg);

  // Two consecutive identical angle reads with the magnet held still are a
  // cheap wiring check: all-zeros or all-ones usually means MISO is floating
  // or the chip is unpowered.
  static bool looksDisconnected(uint16_t raw) { return raw == 0x0000 || raw == 0xFFFF; }

 private:
  SpiDevice& spi_;
  TimeSource& time_;
};

}  // namespace poise
