// Minimal CAN-FD frame type and bus interface.
//
// Drivers in poise_core talk to this interface, never to a specific CAN
// controller, so they can be unit tested on the host with a fake bus. The
// Teensy 4.1 implementation (FlexCAN_T4 on CAN3) lives in src/hw/.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace poise {

struct CanFdFrame {
  uint32_t id = 0;        // arbitration id (11-bit or 29-bit)
  bool extended = false;  // 29-bit id
  bool brs = true;        // bit-rate switch: send the data phase at the fast rate
  uint8_t size = 0;       // payload bytes, a valid CAN-FD length (see fdLength)
  uint8_t data[64] = {0};
};

class CanFdBus {
 public:
  virtual ~CanFdBus() = default;
  // Queue a frame for transmission. Returns false if it could not be queued.
  virtual bool send(const CanFdFrame& frame) = 0;
  // Pop one received frame if available. Returns false if none is waiting.
  virtual bool receive(CanFdFrame& frame) = 0;
};

// CAN-FD payloads can only be 0-8, 12, 16, 20, 24, 32, 48 or 64 bytes.
// Returns the smallest valid length >= n, or 0 if n > 64.
inline uint8_t fdLength(size_t n) {
  if (n <= 8) return static_cast<uint8_t>(n);
  if (n <= 12) return 12;
  if (n <= 16) return 16;
  if (n <= 20) return 20;
  if (n <= 24) return 24;
  if (n <= 32) return 32;
  if (n <= 48) return 48;
  if (n <= 64) return 64;
  return 0;
}

}  // namespace poise
