// Host-side unit tests for lib/poise_core. Run with: pio test -e native
#include <math.h>
#include <unity.h>

#include "poise_core.h"

using namespace poise;

namespace {
constexpr float kPi = 3.14159265358979f;
}

void setUp() {}
void tearDown() {}

// ---------- encoder ----------
void test_encoder_counts_to_angle() {
  AbsoluteEncoder enc(14);  // 16384 counts per turn
  TEST_ASSERT_EQUAL_UINT32(16384, enc.countsPerTurn());
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, enc.countsToAngle(0));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, kPi / 2, enc.countsToAngle(4096));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -kPi / 2, enc.countsToAngle(12288));
}

void test_encoder_zero_and_direction() {
  AbsoluteEncoder enc(12, -1, 1000);  // 4096 counts per turn
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, enc.countsToAngle(1000));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -kPi / 2, enc.countsToAngle(1000 + 1024));
}

void test_encoder_unwraps_across_rollover() {
  AbsoluteEncoder enc(12);
  // Walk forward 1.5 turns in steps smaller than half a turn.
  uint32_t raw = 0;
  enc.update(raw);
  for (int i = 0; i < 6; ++i) {
    raw = (raw + 1024) % 4096;
    enc.update(raw);
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 3.0f * kPi, enc.angle());
  // And back again past zero.
  for (int i = 0; i < 8; ++i) {
    raw = (raw + 4096 - 1024) % 4096;
    enc.update(raw);
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -kPi, enc.angle());
}

void test_encoder_set_current_angle() {
  AbsoluteEncoder enc(12);
  enc.update(500);
  enc.setCurrentAngle(1.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, enc.angle());
  enc.update(500 + 1024);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f + kPi / 2, enc.angle());
}

// ---------- load cell ----------
void test_load_cell_uncalibrated_is_nan() {
  LoadCell lc;
  lc.update(1234);
  TEST_ASSERT_FALSE(lc.isCalibrated());
  TEST_ASSERT_TRUE(isnan(lc.force()));
}

void test_load_cell_tare_and_calibrate() {
  LoadCell lc;
  lc.update(1000);
  lc.tare();
  lc.update(3000);
  TEST_ASSERT_TRUE(lc.calibrate(lc.filteredRaw(), 10.0f));  // 10 N over 2000 counts
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 10.0f, lc.force());
  lc.update(2000);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 5.0f, lc.force());
}

void test_load_cell_rejects_zero_span() {
  LoadCell lc;
  lc.update(500);
  lc.tare();
  TEST_ASSERT_FALSE(lc.calibrate(500.0f, 10.0f));
  TEST_ASSERT_FALSE(lc.isCalibrated());
}

void test_load_cell_filter() {
  LoadCell lc(0.5f);
  lc.update(0);
  lc.update(100);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 50.0f, lc.filteredRaw());
}

// ---------- motor ----------
class FakeDriver : public MotorDriver {
 public:
  void write(float c) override { last = c; }
  void setEnabled(bool e) override { enabled = e; }
  float current() const override { return NAN; }
  float last = 99.0f;
  bool enabled = false;
};

void test_motor_disabled_outputs_zero() {
  FakeDriver d;
  MotorChannel m(d, 0.5f, 0.0f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, m.command(0.3f, 0.01f));
  m.enable();
  TEST_ASSERT_TRUE(d.enabled);
  m.command(0.3f, 0.01f);
  m.disable();
  TEST_ASSERT_FALSE(d.enabled);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, d.last);
}

void test_motor_saturates() {
  FakeDriver d;
  MotorChannel m(d, 0.5f, 0.0f);
  m.enable();
  TEST_ASSERT_EQUAL_FLOAT(0.5f, m.command(2.0f, 0.01f));
  TEST_ASSERT_EQUAL_FLOAT(-0.5f, m.command(-2.0f, 0.01f));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, m.command(NAN, 0.01f));
}

void test_motor_slew_limit() {
  FakeDriver d;
  MotorChannel m(d, 1.0f, 10.0f);  // 10 per second
  m.enable();
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.1f, m.command(1.0f, 0.01f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.2f, m.command(1.0f, 0.01f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.2f, d.last);
}

// ---------- pid ----------
void test_pid_proportional() {
  Pid pid({2.0f, 0.0f, 0.0f}, -10.0f, 10.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 2.0f, pid.update(1.0f, 0.0f, 0.01f));
}

void test_pid_integral_and_antiwindup() {
  Pid pid({0.0f, 1.0f, 0.0f}, -1.0f, 1.0f);
  for (int i = 0; i < 1000; ++i) pid.update(1.0f, 0.0f, 0.01f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, pid.integral());  // clamped, not 10
  // Error reverses: output must come off the limit immediately.
  TEST_ASSERT_TRUE(pid.update(-1.0f, 0.0f, 0.01f) < 1.0f);
}

void test_pid_derivative_on_measurement() {
  Pid pid({0.0f, 0.0f, 1.0f}, -100.0f, 100.0f);
  pid.update(0.0f, 0.0f, 0.1f);
  // Setpoint step alone gives no derivative kick.
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, pid.update(5.0f, 0.0f, 0.1f));
  // Measurement rising at 1 unit/s gives -kd * 1.
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -1.0f, pid.update(5.0f, 0.1f, 0.1f));
}

void test_pid_rejects_bad_dt() {
  Pid pid({1.0f, 0.0f, 0.0f}, -10.0f, 10.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, pid.update(1.0f, 0.0f, 0.0f));
}

// ---------- safety ----------
void test_watchdog() {
  Watchdog w(200);
  TEST_ASSERT_TRUE(w.expired(0));  // never fed
  w.feed(1000);
  TEST_ASSERT_FALSE(w.expired(1200));
  TEST_ASSERT_TRUE(w.expired(1201));
  w.feed(0xFFFFFFF0u);  // millis() rollover
  TEST_ASSERT_FALSE(w.expired(0x00000010u));
}

void test_joint_limits() {
  JointLimits lim{-1.0f, 1.0f};
  TEST_ASSERT_EQUAL_FLOAT(0.5f, lim.limitCommand(0.0f, 0.5f));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, lim.limitCommand(1.0f, 0.5f));
  TEST_ASSERT_EQUAL_FLOAT(-0.5f, lim.limitCommand(1.0f, -0.5f));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, lim.limitCommand(-1.2f, -0.5f));
}

void test_fault_latch() {
  FaultLatch f;
  TEST_ASSERT_FALSE(f.active());
  f.raise(kFaultWatchdog);
  f.raise(kFaultOverForce);
  TEST_ASSERT_EQUAL_UINT16(kFaultWatchdog | kFaultOverForce, f.faults());
  f.clear();
  TEST_ASSERT_FALSE(f.active());
}

// ---------- protocol ----------
void test_protocol_simple_commands() {
  TEST_ASSERT_TRUE(parseCommand("PING").type == CommandType::Ping);
  TEST_ASSERT_TRUE(parseCommand("  STATUS ").type == CommandType::Status);
  TEST_ASSERT_TRUE(parseCommand("TARE").type == CommandType::Tare);
  TEST_ASSERT_TRUE(parseCommand("PINGX").type == CommandType::Invalid);
  TEST_ASSERT_TRUE(parseCommand("").type == CommandType::Invalid);
  TEST_ASSERT_TRUE(parseCommand(nullptr).type == CommandType::Invalid);
}

void test_protocol_enable() {
  Command c = parseCommand("EN 1");
  TEST_ASSERT_TRUE(c.type == CommandType::Enable);
  TEST_ASSERT_EQUAL_FLOAT(1.0f, c.value);
  TEST_ASSERT_TRUE(parseCommand("EN 2").type == CommandType::Invalid);
  TEST_ASSERT_TRUE(parseCommand("EN").type == CommandType::Invalid);
}

void test_protocol_joint_command() {
  Command c = parseCommand("CMD 2 -0.25");
  TEST_ASSERT_TRUE(c.type == CommandType::JointCommand);
  TEST_ASSERT_EQUAL_UINT8(2, c.joint);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.25f, c.value);
  TEST_ASSERT_TRUE(parseCommand("CMD 5 0.1").type == CommandType::Invalid);  // bad joint
  TEST_ASSERT_TRUE(parseCommand("CMD 1 1.5").type == CommandType::Invalid);  // out of range
  TEST_ASSERT_TRUE(parseCommand("CMD 1 0.1 x").type == CommandType::Invalid);
  TEST_ASSERT_TRUE(parseCommand("CMD 1").type == CommandType::Invalid);
}

void test_line_buffer() {
  LineBuffer b;
  const char* in = "PING\r\n";
  bool ready = false;
  for (const char* p = in; *p; ++p) ready = b.push(*p);
  TEST_ASSERT_TRUE(ready);
  TEST_ASSERT_EQUAL_STRING("PING", b.line());
  // Over-long line is dropped, the next one still works.
  for (int i = 0; i < 100; ++i) TEST_ASSERT_FALSE(b.push('A'));
  TEST_ASSERT_FALSE(b.push('\n'));
  for (const char* p = "EN 0\n"; *p; ++p) ready = b.push(*p);
  TEST_ASSERT_TRUE(ready);
  TEST_ASSERT_EQUAL_STRING("EN 0", b.line());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_encoder_counts_to_angle);
  RUN_TEST(test_encoder_zero_and_direction);
  RUN_TEST(test_encoder_unwraps_across_rollover);
  RUN_TEST(test_encoder_set_current_angle);
  RUN_TEST(test_load_cell_uncalibrated_is_nan);
  RUN_TEST(test_load_cell_tare_and_calibrate);
  RUN_TEST(test_load_cell_rejects_zero_span);
  RUN_TEST(test_load_cell_filter);
  RUN_TEST(test_motor_disabled_outputs_zero);
  RUN_TEST(test_motor_saturates);
  RUN_TEST(test_motor_slew_limit);
  RUN_TEST(test_pid_proportional);
  RUN_TEST(test_pid_integral_and_antiwindup);
  RUN_TEST(test_pid_derivative_on_measurement);
  RUN_TEST(test_pid_rejects_bad_dt);
  RUN_TEST(test_watchdog);
  RUN_TEST(test_joint_limits);
  RUN_TEST(test_fault_latch);
  RUN_TEST(test_protocol_simple_commands);
  RUN_TEST(test_protocol_enable);
  RUN_TEST(test_protocol_joint_command);
  RUN_TEST(test_line_buffer);
  return UNITY_END();
}
