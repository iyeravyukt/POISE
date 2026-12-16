// Host tests for the rail axis and limit switches. Run with: pio test -e native
//
// A small simulation stands in for the hardware: the fake step generator
// integrates the requested rate into steps, the carriage's true position is
// that plus an unknown offset (the rail does not know where it is until it
// homes), and the switches trip at fixed true positions.
#include <math.h>
#include <unity.h>

#include "poise_core.h"

using namespace poise;

namespace {

class FakeStepper : public StepOutput {
 public:
  void setEnabled(bool on) override { enabled = on; }
  void setRate(float r) override { rate = r; }
  int32_t steps() const override { return static_cast<int32_t>(lround(accum)); }
  void setSteps(int32_t s) override {
    offset_steps += accum - s;  // keep the true position continuous
    accum = s;
  }
  void advance(float dt) {
    if (enabled) accum += static_cast<double>(rate) * dt;
  }
  bool enabled = false;
  float rate = 0.0f;
  double accum = 0.0;
  double offset_steps = 0.0;  // true position (steps) = accum + offset_steps
};

constexpr float kDt = 0.002f;  // 500 Hz, as in config.h

struct Sim {
  RailConfig cfg;
  FakeStepper out;
  RailAxis rail;
  LimitSwitch low_sw{5};
  LimitSwitch high_sw{5};
  // True positions (m) measured from the low end of the rail.
  float low_trip_m = 0.0f;     // the home switch reads open at or below this
  float high_trip_m = 0.70f;   // the high limit switch reads open at or above this
  bool low_broken = false;     // wire cut: always reads open
  bool low_missing = false;    // switch never trips
  bool alarm = false;
  uint32_t now_ms = 0;
  uint32_t tick_count = 0;
  float max_speed_seen = 0.0f;
  float max_dv_seen = 0.0f;

  explicit Sim(float start_true_m) : rail(out, cfg) {
    out.offset_steps = start_true_m * cfg.steps_per_m;
  }

  float truePos() const { return static_cast<float>((out.accum + out.offset_steps) / cfg.steps_per_m); }

  void tick() {
    const float x = truePos();
    const bool low_open = low_broken || (!low_missing && x <= low_trip_m);
    low_sw.update(low_open, now_ms);
    high_sw.update(x >= high_trip_m, now_ms);
    const float v_before = rail.velocity();
    rail.update(now_ms, kDt, low_sw.triggered(), high_sw.triggered(), alarm);
    const float dv = fabsf(rail.velocity() - v_before);
    if (dv > max_dv_seen) max_dv_seen = dv;
    if (fabsf(rail.velocity()) > max_speed_seen) max_speed_seen = fabsf(rail.velocity());
    out.advance(kDt);
    ++tick_count;
    now_ms += 2;  // 2 ms per tick
  }

  void run(float seconds) {
    const int n = static_cast<int>(seconds / kDt);
    for (int i = 0; i < n; ++i) tick();
  }

  // Runs until the rail is no longer busy, or the time runs out.
  void runUntilIdle(float max_s) {
    const int n = static_cast<int>(max_s / kDt);
    for (int i = 0; i < n && rail.busy(); ++i) tick();
  }

  void enableAndSettle() {
    rail.enable(now_ms);
    run(0.3f);
  }

  void home() {
    enableAndSettle();
    TEST_ASSERT_TRUE(rail.startHoming());
    runUntilIdle(120.0f);
  }
};

}  // namespace

void setUp() {}
void tearDown() {}

// ---------- limit switch ----------
void test_limit_switch_starts_triggered_and_is_fail_safe() {
  LimitSwitch s(5);
  TEST_ASSERT_TRUE(s.triggered());
  s.update(false, 0);
  TEST_ASSERT_TRUE(s.triggered());  // not yet stable
  s.update(false, 5);
  TEST_ASSERT_FALSE(s.triggered());
  s.update(true, 6);  // trips at once
  TEST_ASSERT_TRUE(s.triggered());
}

void test_limit_switch_bounce_does_not_release() {
  LimitSwitch s(5);
  s.update(false, 0);
  s.update(false, 10);
  TEST_ASSERT_FALSE(s.triggered());
  s.update(true, 11);
  s.update(false, 12);
  s.update(true, 13);
  s.update(false, 14);
  s.update(false, 18);
  TEST_ASSERT_TRUE(s.triggered());  // only 4 ms closed
  s.update(false, 19);
  TEST_ASSERT_FALSE(s.triggered());
}

// ---------- enable / refusals ----------
void test_rail_refuses_motion_until_enabled_and_homed() {
  Sim sim(0.3f);
  TEST_ASSERT_FALSE(sim.rail.startHoming());
  TEST_ASSERT_FALSE(sim.rail.moveTo(0.2f));
  sim.enableAndSettle();
  TEST_ASSERT_TRUE(sim.out.enabled);
  TEST_ASSERT_FALSE(sim.rail.moveTo(0.2f));  // not homed
  TEST_ASSERT_TRUE(sim.rail.state() == RailState::Idle);
}

void test_rail_waits_for_driver_settle_after_enable() {
  Sim sim(0.3f);
  sim.rail.enable(sim.now_ms);
  TEST_ASSERT_TRUE(sim.rail.startHoming());
  sim.run(0.15f);  // under 200 ms
  TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.out.rate);
  sim.run(0.1f);
  TEST_ASSERT_TRUE(sim.out.rate < 0.0f);  // now seeking home
}

// ---------- homing ----------
void test_rail_homes_from_mid_travel() {
  Sim sim(0.35f);
  sim.home();
  TEST_ASSERT_TRUE(sim.rail.homed());
  TEST_ASSERT_TRUE(sim.rail.state() == RailState::Idle);
  TEST_ASSERT_EQUAL_UINT16(0, sim.rail.faults());
  // Parked at the clearance position, measured from the switch trip point.
  TEST_ASSERT_FLOAT_WITHIN(0.0002f, sim.cfg.home_clearance_m, sim.rail.position());
  // Zero lands on the true trip point to within the slow pass's step per tick.
  const float zero_error = sim.truePos() - sim.rail.position() - sim.low_trip_m;
  TEST_ASSERT_FLOAT_WITHIN(sim.cfg.home_slow_mps * kDt * 2 + 1.0f / sim.cfg.steps_per_m,
                           0.0f, zero_error);
  TEST_ASSERT_FALSE(sim.low_sw.triggered());
}

void test_rail_homes_when_parked_on_the_switch() {
  Sim sim(-0.002f);  // sitting on the home switch at power-up
  sim.home();
  TEST_ASSERT_TRUE(sim.rail.homed());
  TEST_ASSERT_EQUAL_UINT16(0, sim.rail.faults());
}

void test_rail_homing_fails_if_switch_never_trips() {
  Sim sim(0.35f);
  sim.low_missing = true;
  sim.low_trip_m = -10.0f;  // nothing in the way in the simulation
  sim.home();
  TEST_ASSERT_FALSE(sim.rail.homed());
  TEST_ASSERT_TRUE(sim.rail.state() == RailState::Fault);
  TEST_ASSERT_TRUE(sim.rail.faults() & kFaultRailHoming);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.out.rate);
}

void test_rail_homing_fails_on_cut_switch_wire() {
  Sim sim(0.35f);
  sim.low_broken = true;  // reads "at the limit" everywhere
  sim.home();
  TEST_ASSERT_FALSE(sim.rail.homed());
  TEST_ASSERT_TRUE(sim.rail.faults() & kFaultRailHoming);
  // It only ever moved away from home, and not far.
  TEST_ASSERT_TRUE(sim.truePos() > 0.35f && sim.truePos() < 0.35f + 0.06f);
}

void test_rail_homing_seeks_slowly() {
  Sim sim(0.10f);
  sim.home();
  TEST_ASSERT_TRUE(sim.max_speed_seen <= sim.cfg.home_fast_mps + 1e-6f);
}

// ---------- moves ----------
void test_rail_move_reaches_target_without_overshoot() {
  Sim sim(0.2f);
  sim.home();
  const float target = 0.45f;
  sim.max_dv_seen = 0.0f;
  sim.max_speed_seen = 0.0f;
  TEST_ASSERT_TRUE(sim.rail.moveTo(target));
  float max_pos = 0.0f;
  for (int i = 0; i < 5000 && sim.rail.busy(); ++i) {
    sim.tick();
    if (sim.rail.position() > max_pos) max_pos = sim.rail.position();
  }
  TEST_ASSERT_TRUE(sim.rail.state() == RailState::Idle);
  TEST_ASSERT_FLOAT_WITHIN(0.0002f, target, sim.rail.position());
  TEST_ASSERT_TRUE(max_pos < target + 0.0005f);
  TEST_ASSERT_TRUE(sim.max_speed_seen <= sim.cfg.max_speed_mps + 1e-6f);
  // Speed changes per tick stay within 1.5 x accel (the harder braking
  // allowance), except the final snap to rest inside the position tolerance,
  // which is from at most sqrt(2 a 2 tol): about 20 mm/s, 320 steps/s.
  const float snap = sqrtf(4.0f * sim.cfg.accel_mps2 * sim.cfg.position_tolerance_m);
  const float dv_bound = fmaxf(1.5f * sim.cfg.accel_mps2 * kDt, snap);
  TEST_ASSERT_TRUE(sim.max_dv_seen <= dv_bound + 1e-6f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.out.rate);
}

void test_rail_move_back_toward_home() {
  Sim sim(0.2f);
  sim.home();
  TEST_ASSERT_TRUE(sim.rail.moveTo(0.5f));
  sim.runUntilIdle(10.0f);
  TEST_ASSERT_TRUE(sim.rail.moveTo(0.05f));
  sim.runUntilIdle(10.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.0002f, 0.05f, sim.rail.position());
  TEST_ASSERT_EQUAL_UINT16(0, sim.rail.faults());
}

void test_rail_soft_limits_refuse_targets() {
  Sim sim(0.2f);
  sim.home();
  TEST_ASSERT_FALSE(sim.rail.moveTo(0.0f));
  TEST_ASSERT_FALSE(sim.rail.moveTo(sim.cfg.soft_max_m + 0.01f));
  TEST_ASSERT_FALSE(sim.rail.moveTo(NAN));
  TEST_ASSERT_TRUE(sim.rail.moveTo(sim.cfg.soft_max_m));
}

void test_rail_stop_decelerates() {
  Sim sim(0.2f);
  sim.home();
  TEST_ASSERT_TRUE(sim.rail.moveTo(0.55f));
  sim.run(0.3f);
  TEST_ASSERT_TRUE(sim.rail.velocity() > 0.1f);
  sim.rail.stop();
  sim.runUntilIdle(2.0f);
  TEST_ASSERT_TRUE(sim.rail.state() == RailState::Idle);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.rail.velocity());
  TEST_ASSERT_TRUE(sim.rail.homed());
}

// ---------- faults ----------
void test_rail_high_switch_trips_and_forgets_home() {
  Sim sim(0.2f);
  sim.high_trip_m = 0.40f;  // switch mounted inside the soft range by mistake
  sim.home();
  TEST_ASSERT_TRUE(sim.rail.moveTo(0.55f));
  sim.runUntilIdle(10.0f);
  TEST_ASSERT_TRUE(sim.rail.state() == RailState::Fault);
  TEST_ASSERT_TRUE(sim.rail.faults() & kFaultRailLimitHigh);
  TEST_ASSERT_FALSE(sim.rail.homed());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.out.rate);
  TEST_ASSERT_TRUE(sim.truePos() < 0.41f);  // stopped at the switch, not at the target
  // Clearing the fault does not bring home back.
  sim.rail.clearFaults();
  TEST_ASSERT_TRUE(sim.rail.state() == RailState::Idle);
  TEST_ASSERT_FALSE(sim.rail.moveTo(0.2f));
}

void test_rail_driver_alarm_faults() {
  Sim sim(0.2f);
  sim.home();
  TEST_ASSERT_TRUE(sim.rail.moveTo(0.5f));
  sim.run(0.2f);
  sim.alarm = true;
  sim.tick();
  TEST_ASSERT_TRUE(sim.rail.faults() & kFaultRailDriver);
  TEST_ASSERT_FALSE(sim.rail.homed());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.out.rate);
}

void test_rail_disable_while_moving_forgets_home() {
  Sim sim(0.2f);
  sim.home();
  TEST_ASSERT_TRUE(sim.rail.moveTo(0.5f));
  sim.run(0.2f);
  sim.rail.disable();
  TEST_ASSERT_FALSE(sim.out.enabled);
  TEST_ASSERT_FALSE(sim.rail.homed());
}

void test_rail_disable_at_rest_keeps_home() {
  Sim sim(0.2f);
  sim.home();
  sim.rail.disable();
  TEST_ASSERT_TRUE(sim.rail.homed());
  sim.rail.enable(sim.now_ms);
  sim.run(0.3f);
  TEST_ASSERT_TRUE(sim.rail.moveTo(0.3f));
}

void test_rail_low_switch_while_homed_faults() {
  Sim sim(0.2f);
  sim.home();
  sim.low_trip_m = 1.0f;  // e.g. carriage pushed by hand onto the switch, or a wire cut
  sim.run(0.01f);
  TEST_ASSERT_TRUE(sim.rail.faults() & kFaultRailLimitLow);
  TEST_ASSERT_FALSE(sim.rail.homed());
}

// ---------- protocol ----------
void test_protocol_rail_commands() {
  Command c = parseCommand("HOME");
  TEST_ASSERT_TRUE(c.type == CommandType::Home);
  TEST_ASSERT_TRUE(parseCommand("HOME 1").type == CommandType::Invalid);
  c = parseCommand("POS 0 0.25");
  TEST_ASSERT_TRUE(c.type == CommandType::Position);
  TEST_ASSERT_EQUAL_UINT8(0, c.joint);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.25f, c.value);
  TEST_ASSERT_TRUE(parseCommand("POS 0 nan").type == CommandType::Invalid);
  TEST_ASSERT_TRUE(parseCommand("POS 0 5").type == CommandType::Invalid);  // > 2 m rail
  TEST_ASSERT_TRUE(parseCommand("STOP").type == CommandType::Stop);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_limit_switch_starts_triggered_and_is_fail_safe);
  RUN_TEST(test_limit_switch_bounce_does_not_release);
  RUN_TEST(test_rail_refuses_motion_until_enabled_and_homed);
  RUN_TEST(test_rail_waits_for_driver_settle_after_enable);
  RUN_TEST(test_rail_homes_from_mid_travel);
  RUN_TEST(test_rail_homes_when_parked_on_the_switch);
  RUN_TEST(test_rail_homing_fails_if_switch_never_trips);
  RUN_TEST(test_rail_homing_fails_on_cut_switch_wire);
  RUN_TEST(test_rail_homing_seeks_slowly);
  RUN_TEST(test_rail_move_reaches_target_without_overshoot);
  RUN_TEST(test_rail_move_back_toward_home);
  RUN_TEST(test_rail_soft_limits_refuse_targets);
  RUN_TEST(test_rail_stop_decelerates);
  RUN_TEST(test_rail_high_switch_trips_and_forgets_home);
  RUN_TEST(test_rail_driver_alarm_faults);
  RUN_TEST(test_rail_disable_while_moving_forgets_home);
  RUN_TEST(test_rail_disable_at_rest_keeps_home);
  RUN_TEST(test_rail_low_switch_while_homed_faults);
  RUN_TEST(test_protocol_rail_commands);
  return UNITY_END();
}
