// CAN-FD on the Teensy 4.1's CAN3 controller (the only FD-capable one), via
// the FlexCAN_T4 library bundled with Teensyduino.
//   Pins: 30 = CRX3, 31 = CTX3, to a TJA1051T/3 transceiver.
//   Timing: 1 Mbit/s nominal, 5 Mbit/s data, sample point ~0.667, as moteus
//   requires (moteus docs/integration/can-fd.md).
//
// The FlexCAN_T4 object lives in teensy_can.cpp so its header is only
// included once.
#pragma once

#include "can_fd.h"

namespace poise {

class TeensyCanFd : public CanFdBus {
 public:
  // Returns false if the bit timing could not be set.
  bool begin();
  bool send(const CanFdFrame& frame) override;
  bool receive(CanFdFrame& frame) override;

  uint32_t sendFailures() const { return send_failures_; }

 private:
  uint32_t send_failures_ = 0;
};

}  // namespace poise
