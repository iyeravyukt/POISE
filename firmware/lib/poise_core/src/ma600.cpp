#include "ma600.h"

namespace poise {

uint8_t Ma600::readRegister(uint8_t reg) {
  spi_.transfer16(static_cast<uint16_t>(0xD200u | reg));
  time_.delayUs(2);
  const uint16_t raw = spi_.transfer16(0x0000);
  time_.delayUs(2);
  return static_cast<uint8_t>(raw & 0xFF);
}

}  // namespace poise
