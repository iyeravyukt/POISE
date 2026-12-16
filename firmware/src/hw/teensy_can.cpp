#include "teensy_can.h"

#include <FlexCAN_T4.h>
#include <string.h>

namespace poise {

namespace {
// 14 mailboxes of 64 bytes: MB0-MB9 receive, MB10-MB13 transmit.
FlexCAN_T4FD<CAN3, RX_SIZE_256, TX_SIZE_16> can3;
constexpr int kMailboxes = 14;
constexpr int kRxMailboxes = 10;
}  // namespace

bool TeensyCanFd::begin() {
  can3.begin();
  CANFD_timings_t t;
  // 60 MHz gives a whole number of time quanta per bit at both rates
  // (60 per nominal bit, 12 per data bit), so a 2/3 sample point is exact.
  t.clock = CLK_60MHz;
  t.baudrate = 1000000;
  t.baudrateFD = 5000000;
  t.propdelay = 190;
  t.bus_length = 1;
  t.sample = 66.7;
  const bool ok = can3.setBaudRate(t);
  can3.setRegions(64);
  for (int i = 0; i < kMailboxes; ++i) {
    // moteus replies use standard ids when can.prefix is 0.
    can3.setMB(static_cast<FLEXCAN_MAILBOX>(i), i < kRxMailboxes ? RX : TX, STD);
  }
  can3.setMBFilter(ACCEPT_ALL);
  return ok;
}

bool TeensyCanFd::send(const CanFdFrame& f) {
  CANFD_message_t m;
  m.id = f.id;
  m.flags.extended = f.extended;
  m.brs = f.brs;
  m.edl = 1;
  m.len = f.size;
  memcpy(m.buf, f.data, f.size);
  if (can3.write(m) > 0) return true;
  ++send_failures_;
  return false;
}

bool TeensyCanFd::receive(CanFdFrame& f) {
  CANFD_message_t m;
  if (can3.read(m) <= 0) return false;
  f.id = m.id;
  f.extended = m.flags.extended;
  f.brs = m.brs;
  f.size = m.len > 64 ? 64 : m.len;
  memcpy(f.data, m.buf, f.size);
  return true;
}

}  // namespace poise
