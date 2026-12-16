// Host-side tests for the hardware drivers in lib/poise_core, run against
// fake buses. Run with: pio test -e native
//
// The moteus frame tests use the example frames printed in the mjbots
// documentation (moteus docs/protocol/can.md and docs/integration/can-fd.md),
// so they check this encoder/decoder against the vendor's own bytes.
#include <math.h>
#include <string.h>
#include <unity.h>

#include "poise_core.h"

using namespace poise;
using namespace poise::moteus;

namespace {

size_t fromHex(const char* hex, uint8_t* out) {
  size_t n = 0;
  auto nib = [](char c) -> uint8_t {
    if (c >= '0' && c <= '9') return static_cast<uint8_t>(c - '0');
    if (c >= 'a' && c <= 'f') return static_cast<uint8_t>(c - 'a' + 10);
    return static_cast<uint8_t>(c - 'A' + 10);
  };
  for (; hex[0] && hex[1]; hex += 2) out[n++] = static_cast<uint8_t>((nib(hex[0]) << 4) | nib(hex[1]));
  return n;
}

float floatAt(const uint8_t* p) {
  float f;
  uint32_t u = p[0] | (p[1] << 8) | (p[2] << 16) | (static_cast<uint32_t>(p[3]) << 24);
  memcpy(&f, &u, 4);
  return f;
}

void putFloat(uint8_t* p, float f) {
  uint32_t u;
  memcpy(&u, &f, 4);
  for (int i = 0; i < 4; ++i) p[i] = (u >> (8 * i)) & 0xff;
}

class FakeCanBus : public CanFdBus {
 public:
  bool send(const CanFdFrame& f) override {
    sent[count % 8] = f;
    ++count;
    return accept;
  }
  bool receive(CanFdFrame&) override { return false; }
  CanFdFrame sent[8];
  int count = 0;
  bool accept = true;
  const CanFdFrame& last() const { return sent[(count - 1) % 8]; }
};

class FakeTime : public TimeSource {
 public:
  uint32_t millis() const override { return now; }
  void delayMs(uint32_t ms) override { now += ms; }
  void delayUs(uint32_t) override {}
  uint32_t now = 0;
};

// Register-level model of the NAU7802, enough to exercise the driver.
class FakeNau : public I2cBus {
 public:
  FakeNau() {
    regs[Nau7802::kDeviceRev] = 0x0F;
  }
  bool probe(uint8_t addr) override { return present && addr == Nau7802::kAddress; }
  bool writeRegs(uint8_t addr, uint8_t reg, const uint8_t* d, size_t n) override {
    if (!probe(addr)) return false;
    for (size_t i = 0; i < n; ++i) {
      uint8_t v = d[i];
      const uint8_t r = static_cast<uint8_t>(reg + i);
      if (r == Nau7802::kPuCtrl) {
        // PUR follows PUD & PUA; CR is read-only.
        const bool up = (v & 0x02) && (v & 0x04);
        v = static_cast<uint8_t>((v & ~0x28) | (up ? 0x08 : 0) | (regs[r] & 0x20));
      }
      if (r == Nau7802::kCtrl2 && (v & 0x04)) cal_started++;
      regs[r] = v;
    }
    return true;
  }
  bool readRegs(uint8_t addr, uint8_t reg, uint8_t* d, size_t n) override {
    if (!probe(addr)) return false;
    for (size_t i = 0; i < n; ++i) d[i] = regs[reg + i];
    // A calibration "finishes" after it has been polled once.
    if (reg == Nau7802::kCtrl2 && (regs[reg] & 0x04)) {
      regs[reg] = static_cast<uint8_t>((regs[reg] & ~0x04) | (cal_error ? 0x08 : 0));
    }
    return true;
  }
  uint8_t regs[32] = {0};
  bool present = true;
  bool cal_error = false;
  int cal_started = 0;
};

class FakeSpi : public SpiDevice {
 public:
  uint16_t transfer16(uint16_t out) override {
    sent[n % 4] = out;
    return replies[n++ % 4];
  }
  uint16_t sent[4] = {0};
  uint16_t replies[4] = {0};
  int n = 0;
};

}  // namespace

void setUp() {}
void tearDown() {}

// ---------- moteus protocol ----------

void test_moteus_arbitration_id() {
  // can.md: 0x8001 = from 0 to 1, reply requested; 0x100 = from 1 to 0.
  TEST_ASSERT_EQUAL_HEX32(0x8001, arbitrationId(0, 1, true));
  TEST_ASSERT_EQUAL_HEX32(0x0100, arbitrationId(1, 0, false));
  TEST_ASSERT_EQUAL_HEX32(0x00058002, arbitrationId(0, 2, true, 5));
}

void test_moteus_encodes_can_md_example() {
  // can.md "Example": position mode, int16 position/velocity/torque, then
  // int16 query of 4 registers and int8 query of 3.
  uint8_t expected[64];
  const size_t n = fromHex("01000a07206000200150ff140400130d", expected);
  uint8_t buf[64];
  FrameWriter w(buf, sizeof(buf));
  w.writeMode(Mode::Position);
  const int16_t v[3] = {0x0060, 0x0120, static_cast<int16_t>(0xff50)};
  w.writeInt16(reg::kCommandPosition, v, 3);
  w.read(Res::Int16, reg::kMode, 4);
  w.read(Res::Int8, reg::kVoltage, 3);
  TEST_ASSERT_TRUE(w.ok());
  TEST_ASSERT_EQUAL(n, w.finish());  // 16 bytes is a valid FD length: no padding
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, buf, n);
}

void test_moteus_encodes_can_fd_md_example() {
  // integration/can-fd.md: make_position(position=1, velocity=2, query=True)
  uint8_t expected[64];
  const size_t n = fromHex("01000a0e200000803f0000004011001f01130d", expected);
  uint8_t buf[64];
  FrameWriter w(buf, sizeof(buf));
  w.writeMode(Mode::Position);
  const float pv[2] = {1.0f, 2.0f};
  w.writeF32(reg::kCommandPosition, pv, 2);
  w.read(Res::Int8, reg::kMode, 1);
  w.read(Res::F32, reg::kPosition, 3);
  w.read(Res::Int8, reg::kVoltage, 3);
  TEST_ASSERT_EQUAL(n, w.size());
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, buf, n);
  // 19 bytes pads to 20 with NOP (0x50).
  TEST_ASSERT_EQUAL(20, w.finish());
  TEST_ASSERT_EQUAL_HEX8(0x50, buf[19]);
}

void test_moteus_varuint_counts_and_registers() {
  uint8_t buf[64];
  FrameWriter w(buf, sizeof(buf));
  w.read(Res::F32, reg::kSetOutputNearest, 5);  // count > 3, register > 127
  TEST_ASSERT_EQUAL(4, w.size());
  TEST_ASSERT_EQUAL_HEX8(0x1c, buf[0]);
  TEST_ASSERT_EQUAL_HEX8(0x05, buf[1]);
  TEST_ASSERT_EQUAL_HEX8(0xb0, buf[2]);  // 0x130 = 0b10_0110000 -> b0 02
  TEST_ASSERT_EQUAL_HEX8(0x02, buf[3]);
}

void test_moteus_writer_overflow() {
  uint8_t buf[64];
  FrameWriter w(buf, sizeof(buf));
  float vals[16] = {0};
  TEST_ASSERT_FALSE(w.writeF32(0x020, vals, 16));  // 3 + 64 bytes > 64
  TEST_ASSERT_FALSE(w.ok());
  TEST_ASSERT_EQUAL(0, w.finish());
}

void test_moteus_parses_can_md_reply() {
  // can.md: "rcv 100 2404000a005000000170ff230d181400"
  uint8_t data[64];
  const size_t n = fromHex("2404000a005000000170ff230d181400", data);
  RegisterValue v[16];
  RegisterError e[2];
  const ParseResult r = parseReply(data, n, v, 16, e, 2);
  TEST_ASSERT_TRUE(r.ok);
  TEST_ASSERT_EQUAL(7, r.values);
  TEST_ASSERT_EQUAL_HEX16(reg::kMode, v[0].reg);
  TEST_ASSERT_EQUAL_FLOAT(10.0f, v[0].value);              // position mode
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.008f, v[1].value);     // 80 * 0.0001 rev = 2.88 deg
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.064f, v[2].value);     // 256 * 0.00025 Hz = 23.04 dps
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -1.44f, v[3].value);     // N*m
  TEST_ASSERT_EQUAL_HEX16(reg::kVoltage, v[4].reg);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 12.0f, v[4].value);      // 0x18 * 0.5 V
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 20.0f, v[5].value);      // C
  TEST_ASSERT_EQUAL_FLOAT(0.0f, v[6].value);               // no fault
}

void test_moteus_parses_errors_and_nops() {
  uint8_t data[64];
  const size_t n = fromHex("210000310f235050", data);
  RegisterValue v[4];
  RegisterError e[2];
  const ParseResult r = parseReply(data, n, v, 4, e, 2);
  TEST_ASSERT_TRUE(r.ok);
  TEST_ASSERT_EQUAL(1, r.values);
  TEST_ASSERT_EQUAL(1, r.errors);
  TEST_ASSERT_EQUAL_HEX16(0x0f, e[0].reg);
  TEST_ASSERT_EQUAL(0x23, e[0].code);
  TEST_ASSERT_FALSE(e[0].write);
}

void test_moteus_rejects_truncated_reply() {
  uint8_t data[64];
  const size_t n = fromHex("2404000a0050", data);  // 4 int16 promised, 2 present
  RegisterValue v[8];
  RegisterError e[1];
  TEST_ASSERT_FALSE(parseReply(data, n, v, 8, e, 1).ok);
}

void test_moteus_int_unset_is_nan() {
  TEST_ASSERT_TRUE(isnan(decodeInt(Quantity::Position, Res::Int16, -32768)));
  TEST_ASSERT_FALSE(isnan(decodeInt(Quantity::Raw, Res::Int8, -128)));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, decodeInt(Quantity::Torque, Res::Int8, 1));
}

// ---------- MoteusServo ----------

void test_servo_query_frame() {
  FakeCanBus bus;
  MoteusServo s(bus, 2);
  TEST_ASSERT_TRUE(s.query());
  const CanFdFrame& f = bus.last();
  TEST_ASSERT_EQUAL_HEX32(0x8002, f.id);
  TEST_ASSERT_TRUE(f.extended);  // above 0x7ff
  uint8_t expected[64];
  const size_t n = fromHex("11001c0401130d1d52115850", expected);
  TEST_ASSERT_EQUAL(n, f.size);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, f.data, n);
}

void test_servo_stop_frame_without_query() {
  FakeCanBus bus;
  MoteusServo s(bus, 3);
  TEST_ASSERT_TRUE(s.stop(false));
  const CanFdFrame& f = bus.last();
  TEST_ASSERT_EQUAL_HEX32(0x0003, f.id);  // no reply bit
  TEST_ASSERT_FALSE(f.extended);
  TEST_ASSERT_EQUAL(3, f.size);
  TEST_ASSERT_EQUAL_HEX8(0x01, f.data[0]);
  TEST_ASSERT_EQUAL_HEX8(0x00, f.data[1]);
  TEST_ASSERT_EQUAL_HEX8(0x00, f.data[2]);  // mode 0 = stopped
}

void test_servo_torque_frame() {
  FakeCanBus bus;
  MoteusServo s(bus, 2);
  TEST_ASSERT_TRUE(s.torque(5.0f, 2.0f, 0.1f));  // clamps to the 2 N*m cap
  const CanFdFrame& f = bus.last();
  TEST_ASSERT_EQUAL(64, f.size);
  TEST_ASSERT_EQUAL_HEX8(0x0a, f.data[2]);  // position mode
  TEST_ASSERT_EQUAL_HEX8(0x0c, f.data[3]);  // write f32, count follows
  TEST_ASSERT_EQUAL_HEX8(0x06, f.data[4]);
  TEST_ASSERT_EQUAL_HEX8(0x20, f.data[5]);
  TEST_ASSERT_TRUE(isnan(floatAt(f.data + 6)));               // position: hold
  TEST_ASSERT_EQUAL_FLOAT(0.0f, floatAt(f.data + 10));        // velocity
  TEST_ASSERT_EQUAL_FLOAT(2.0f, floatAt(f.data + 14));        // feedforward
  TEST_ASSERT_EQUAL_FLOAT(0.0f, floatAt(f.data + 18));        // kp scale
  TEST_ASSERT_EQUAL_FLOAT(0.0f, floatAt(f.data + 22));        // kd scale
  TEST_ASSERT_EQUAL_FLOAT(2.0f, floatAt(f.data + 26));        // max torque
  TEST_ASSERT_EQUAL_HEX8(0x0d, f.data[30]);                   // 1 x f32
  TEST_ASSERT_EQUAL_HEX8(0x27, f.data[31]);                   // watchdog
  TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.1f, floatAt(f.data + 32));
  TEST_ASSERT_EQUAL_HEX8(0x2b, f.data[37]);                   // ki limit scale
  TEST_ASSERT_EQUAL_FLOAT(0.0f, floatAt(f.data + 38));
  TEST_ASSERT_EQUAL_HEX8(0x11, f.data[42]);                   // query starts
  TEST_ASSERT_EQUAL_HEX8(0x50, f.data[63]);                   // NOP padding
}

void test_servo_position_never_disables_watchdog() {
  FakeCanBus bus;
  MoteusServo s(bus, 1);
  MoteusPositionCommand c;
  c.position_rev = 0.25f;
  c.watchdog_timeout_s = NAN;  // must not be sent (NaN would mean "no watchdog")
  s.position(c, false);
  // mode (3) + 6 floats (3 + 24) = 30 bytes -> padded to 32, no 0x27 register.
  TEST_ASSERT_EQUAL(32, bus.last().size);
  TEST_ASSERT_EQUAL_FLOAT(0.25f, floatAt(bus.last().data + 6));
  TEST_ASSERT_EQUAL_HEX8(0x50, bus.last().data[30]);
}

void test_servo_position_with_limits() {
  FakeCanBus bus;
  MoteusServo s(bus, 1);
  MoteusPositionCommand c;
  c.position_rev = 0.1f;
  c.watchdog_timeout_s = 0.1f;
  c.velocity_limit_hz = 0.05f;
  c.accel_limit_hz_s = 0.2f;
  TEST_ASSERT_TRUE(s.position(c, true));
  const CanFdFrame& f = bus.last();
  TEST_ASSERT_EQUAL_HEX8(0x0e, f.data[36]);  // 2 x f32
  TEST_ASSERT_EQUAL_HEX8(0x28, f.data[37]);
  TEST_ASSERT_EQUAL_FLOAT(0.05f, floatAt(f.data + 38));
  TEST_ASSERT_EQUAL_FLOAT(0.2f, floatAt(f.data + 42));
}

void test_servo_decodes_reply() {
  FakeCanBus bus;
  MoteusServo s(bus, 2);
  CanFdFrame f;
  f.id = 0x0200;  // from servo 2 to host 0
  uint8_t* d = f.data;
  size_t i = 0;
  d[i++] = 0x21; d[i++] = 0x00; d[i++] = 0x0a;                    // mode = 10
  d[i++] = 0x2c; d[i++] = 0x04; d[i++] = 0x01;                    // 4 x f32 from 0x001
  putFloat(d + i, 0.125f); i += 4;
  putFloat(d + i, -0.5f); i += 4;
  putFloat(d + i, 1.25f); i += 4;
  putFloat(d + i, 3.0f); i += 4;
  d[i++] = 0x23; d[i++] = 0x0d; d[i++] = 48; d[i++] = 31; d[i++] = 0;  // 24 V, 31 C, fault 0
  d[i++] = 0x2d; d[i++] = 0x52; putFloat(d + i, 0.124f); i += 4;
  d[i++] = 0x21; d[i++] = 0x58; d[i++] = 0x0f;
  f.size = fdLength(i);
  for (size_t k = i; k < f.size; ++k) d[k] = 0x50;

  TEST_ASSERT_TRUE(s.replyOlderThan(0, 10));
  TEST_ASSERT_TRUE(s.handle(f, 1000));
  const MoteusState& st = s.state();
  TEST_ASSERT_EQUAL(static_cast<int>(Mode::Position), static_cast<int>(st.mode));
  TEST_ASSERT_EQUAL_FLOAT(0.125f, st.position_rev);
  TEST_ASSERT_EQUAL_FLOAT(-0.5f, st.velocity_hz);
  TEST_ASSERT_EQUAL_FLOAT(1.25f, st.torque_nm);
  TEST_ASSERT_EQUAL_FLOAT(3.0f, st.q_current_a);
  TEST_ASSERT_EQUAL_FLOAT(24.0f, st.voltage_v);
  TEST_ASSERT_EQUAL_FLOAT(31.0f, st.temperature_c);
  TEST_ASSERT_EQUAL(0, st.fault);
  TEST_ASSERT_EQUAL_FLOAT(0.124f, st.encoder1_rev);
  TEST_ASSERT_EQUAL_HEX8(0x0f, st.encoder_validity);
  TEST_ASSERT_FALSE(s.replyOlderThan(1005, 10));
  TEST_ASSERT_TRUE(s.replyOlderThan(1011, 10));

  // A frame from servo 3 is not ours.
  f.id = 0x0300;
  TEST_ASSERT_FALSE(s.handle(f, 1001));
}

void test_servo_fault_reply() {
  FakeCanBus bus;
  MoteusServo s(bus, 1);
  CanFdFrame f;
  f.id = 0x0100;
  // mode = 1 (fault), fault code = 33
  uint8_t d[8] = {0x21, 0x00, 0x01, 0x21, 0x0f, 33, 0x50, 0x50};
  memcpy(f.data, d, 8);
  f.size = 8;
  s.handle(f, 5);
  TEST_ASSERT_TRUE(s.faulted());
  TEST_ASSERT_EQUAL(33, s.state().fault);
  TEST_ASSERT_EQUAL_STRING("motor driver fault", moteusFaultName(s.state().fault));
}

void test_torque_driver_with_motor_channel() {
  FakeCanBus bus;
  MoteusServo s(bus, 2);
  MoteusTorqueDriver drv(s, 4.0f, 0.05f);
  MotorChannel ch(drv, 0.5f, 0.0f);  // saturate at 50 % of 4 N*m
  ch.enable();
  const int before = bus.count;  // enabling sends nothing
  TEST_ASSERT_EQUAL(0, before);
  ch.command(1.0f, 0.002f);
  TEST_ASSERT_EQUAL(1, bus.count);
  TEST_ASSERT_EQUAL_FLOAT(2.0f, floatAt(bus.last().data + 14));  // 0.5 * 4 N*m
  ch.disable();
  TEST_ASSERT_EQUAL_HEX8(0x00, bus.last().data[2]);  // stop
}

// ---------- NAU7802 ----------

void test_nau7802_begin_configures_chip() {
  FakeNau i2c;
  FakeTime t;
  Nau7802 adc(i2c, t);
  Nau7802::Config cfg;
  cfg.rate = Nau7802::Rate::sps320;
  TEST_ASSERT_EQUAL(static_cast<int>(Nau7802::Status::Ok), static_cast<int>(adc.begin(cfg)));
  const uint8_t pu = i2c.regs[Nau7802::kPuCtrl];
  TEST_ASSERT_TRUE(pu & (1 << Nau7802::kPUD));
  TEST_ASSERT_TRUE(pu & (1 << Nau7802::kPUA));
  TEST_ASSERT_TRUE(pu & (1 << Nau7802::kCS));
  TEST_ASSERT_TRUE(pu & (1 << Nau7802::kAVDDS));
  TEST_ASSERT_FALSE(pu & (1 << Nau7802::kRR));
  TEST_ASSERT_EQUAL_HEX8(0b00100111, i2c.regs[Nau7802::kCtrl1]);  // LDO 3.3 V, gain 128
  TEST_ASSERT_EQUAL_HEX8(0b111, (i2c.regs[Nau7802::kCtrl2] >> 4) & 0x7);  // 320 sps
  TEST_ASSERT_EQUAL_HEX8(0x30, i2c.regs[Nau7802::kAdc] & 0x30);
  TEST_ASSERT_TRUE(i2c.regs[Nau7802::kPgaPwr] & 0x80);
  TEST_ASSERT_EQUAL(1, i2c.cal_started);
  TEST_ASSERT_TRUE(t.now >= 250);  // waited for the LDO
}

void test_nau7802_not_found() {
  FakeNau i2c;
  i2c.present = false;
  FakeTime t;
  Nau7802 adc(i2c, t);
  TEST_ASSERT_EQUAL(static_cast<int>(Nau7802::Status::NotFound), static_cast<int>(adc.begin()));
}

void test_nau7802_bad_revision() {
  FakeNau i2c;
  i2c.regs[Nau7802::kDeviceRev] = 0x00;
  FakeTime t;
  Nau7802 adc(i2c, t);
  TEST_ASSERT_EQUAL(static_cast<int>(Nau7802::Status::BadRevision), static_cast<int>(adc.begin()));
}

void test_nau7802_calibration_error() {
  FakeNau i2c;
  i2c.cal_error = true;
  FakeTime t;
  Nau7802 adc(i2c, t);
  TEST_ASSERT_EQUAL(static_cast<int>(Nau7802::Status::CalibrationFailed),
                    static_cast<int>(adc.begin()));
}

void test_nau7802_reads_signed_24_bit() {
  FakeNau i2c;
  FakeTime t;
  Nau7802 adc(i2c, t);
  int32_t c = 0;
  TEST_ASSERT_FALSE(adc.poll(c));  // CR clear: nothing ready
  i2c.regs[Nau7802::kPuCtrl] |= 1 << Nau7802::kCR;
  i2c.regs[0x12] = 0xFF; i2c.regs[0x13] = 0xFF; i2c.regs[0x14] = 0xFE;
  TEST_ASSERT_TRUE(adc.poll(c));
  TEST_ASSERT_EQUAL_INT32(-2, c);
  i2c.regs[0x12] = 0x7F; i2c.regs[0x13] = 0xFF; i2c.regs[0x14] = 0xFF;
  TEST_ASSERT_TRUE(adc.read(c));
  TEST_ASSERT_EQUAL_INT32(8388607, c);
  i2c.regs[0x12] = 0x80; i2c.regs[0x13] = 0x00; i2c.regs[0x14] = 0x00;
  TEST_ASSERT_TRUE(adc.read(c));
  TEST_ASSERT_EQUAL_INT32(-8388608, c);
}

// ---------- MA600 ----------

void test_ma600_angle_and_register_read() {
  FakeSpi spi;
  FakeTime t;
  Ma600 enc(spi, t);
  spi.replies[0] = 0x4000;
  TEST_ASSERT_EQUAL_HEX16(0x4000, enc.readAngle());
  TEST_ASSERT_EQUAL_HEX16(0x0000, spi.sent[0]);
  spi.replies[2] = 0x12AB;  // second word of the register read
  TEST_ASSERT_EQUAL_HEX8(0xAB, enc.readRegister(0x0d));
  TEST_ASSERT_EQUAL_HEX16(0xD20D, spi.sent[1]);
  TEST_ASSERT_EQUAL_HEX16(0x0000, spi.sent[2]);
  // 16-bit counts feed the existing unwrapping encoder model.
  AbsoluteEncoder a(16);
  a.update(0x4000);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 3.14159265f / 2, a.angle());
  TEST_ASSERT_TRUE(Ma600::looksDisconnected(0xFFFF));
}

// ---------- e-stop ----------

void test_estop_starts_safe_and_debounces() {
  EStopMonitor m(5);
  m.update(false, false, 0);
  TEST_ASSERT_FALSE(m.motorPowerOn());  // not yet debounced
  m.update(false, false, 4);
  TEST_ASSERT_FALSE(m.motorPowerOn());
  m.update(false, false, 5);
  TEST_ASSERT_TRUE(m.motorPowerOn());
  TEST_ASSERT_FALSE(m.powerLostEvent());

  // A 3 ms glitch on the e-stop contact is ignored.
  m.update(true, false, 10);
  m.update(false, false, 13);
  m.update(false, false, 20);
  TEST_ASSERT_TRUE(m.motorPowerOn());

  // A real press: power off after the debounce time, event fires once.
  m.update(true, false, 30);
  TEST_ASSERT_TRUE(m.motorPowerOn());
  m.update(true, false, 35);
  TEST_ASSERT_FALSE(m.motorPowerOn());
  TEST_ASSERT_TRUE(m.estopPressed());
  TEST_ASSERT_TRUE(m.powerLostEvent());
  m.update(true, false, 36);
  TEST_ASSERT_FALSE(m.powerLostEvent());
}

void test_estop_contactor_alone_cuts_power() {
  EStopMonitor m(5);
  m.update(false, false, 0);
  m.update(false, false, 10);
  TEST_ASSERT_TRUE(m.motorPowerOn());
  // Overtravel switch or a broken coil wire opens K1 without the button.
  m.update(false, true, 20);
  m.update(false, true, 26);
  TEST_ASSERT_FALSE(m.motorPowerOn());
  TEST_ASSERT_TRUE(m.contactorOpen());
  TEST_ASSERT_FALSE(m.estopPressed());
}

// ---------- protocol additions and joint map ----------

void test_protocol_new_commands() {
  Command c = parseCommand("POS 2 0.5");
  TEST_ASSERT_EQUAL(static_cast<int>(CommandType::Position), static_cast<int>(c.type));
  TEST_ASSERT_EQUAL(2, c.joint);
  TEST_ASSERT_EQUAL_FLOAT(0.5f, c.value);
  TEST_ASSERT_EQUAL(static_cast<int>(CommandType::Invalid),
                    static_cast<int>(parseCommand("POS 5 0.5").type));  // no joint 5
  TEST_ASSERT_EQUAL(static_cast<int>(CommandType::Invalid),
                    static_cast<int>(parseCommand("POS 2 nan").type));
  TEST_ASSERT_EQUAL(static_cast<int>(CommandType::State),
                    static_cast<int>(parseCommand("STATE").type));
  TEST_ASSERT_EQUAL(static_cast<int>(CommandType::Status),
                    static_cast<int>(parseCommand("STATUS").type));
  c = parseCommand("CAL 9.81");
  TEST_ASSERT_EQUAL(static_cast<int>(CommandType::Calibrate), static_cast<int>(c.type));
  TEST_ASSERT_EQUAL_FLOAT(9.81f, c.value);
  TEST_ASSERT_EQUAL(static_cast<int>(CommandType::Invalid),
                    static_cast<int>(parseCommand("CAL -1").type));
}

void test_joint_map_round_trip() {
  MoteusJointMap m;
  m.sign = -1.0f;
  m.offset_rad = 0.3f;
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.3f - 3.14159265f / 2, m.toJointRad(0.25f));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.25f, m.toRev(m.toJointRad(0.25f)));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -2.0f, m.toJointTorque(2.0f));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_moteus_arbitration_id);
  RUN_TEST(test_moteus_encodes_can_md_example);
  RUN_TEST(test_moteus_encodes_can_fd_md_example);
  RUN_TEST(test_moteus_varuint_counts_and_registers);
  RUN_TEST(test_moteus_writer_overflow);
  RUN_TEST(test_moteus_parses_can_md_reply);
  RUN_TEST(test_moteus_parses_errors_and_nops);
  RUN_TEST(test_moteus_rejects_truncated_reply);
  RUN_TEST(test_moteus_int_unset_is_nan);
  RUN_TEST(test_servo_query_frame);
  RUN_TEST(test_servo_stop_frame_without_query);
  RUN_TEST(test_servo_torque_frame);
  RUN_TEST(test_servo_position_never_disables_watchdog);
  RUN_TEST(test_servo_position_with_limits);
  RUN_TEST(test_servo_decodes_reply);
  RUN_TEST(test_servo_fault_reply);
  RUN_TEST(test_torque_driver_with_motor_channel);
  RUN_TEST(test_nau7802_begin_configures_chip);
  RUN_TEST(test_nau7802_not_found);
  RUN_TEST(test_nau7802_bad_revision);
  RUN_TEST(test_nau7802_calibration_error);
  RUN_TEST(test_nau7802_reads_signed_24_bit);
  RUN_TEST(test_ma600_angle_and_register_read);
  RUN_TEST(test_estop_starts_safe_and_debounces);
  RUN_TEST(test_estop_contactor_alone_cuts_power);
  RUN_TEST(test_protocol_new_commands);
  RUN_TEST(test_joint_map_round_trip);
  return UNITY_END();
}
