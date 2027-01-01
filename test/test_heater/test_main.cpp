// Tests for the heater control logic: pio test -e native
#include <math.h>
#include <string.h>
#include <unity.h>

#include <initializer_list>

#include "heater_control.h"

void setUp() {}
void tearDown() {}

constexpr uint32_t SEC = 1000;
constexpr uint32_t MIN = 60 * SEC;

// Runs the control every 100 ms and checks the rules that must always hold.
struct Garage {
  HeaterInputs in;
  HeaterControl heat;
  uint32_t now;
  uint32_t gasSince = 0;
  uint32_t longestGas = 0;

  explicit Garage(float roomF = 40, uint32_t start = 5000) : now(start) {
    in.mode = Mode::Unoccupied;
    in.lowSetF = 46;
    in.highSetF = 66;
    in.roomF = roomF;
    in.boardF = 55;
    in.ventF = 60;
    in.haveReadings = in.boardOk = in.roomOk = in.ventOk = true;
  }
  void run(uint32_t ms) {
    for (uint32_t end = now + ms; now != end; now += 100) {
      const bool was = heat.gas();
      heat.step(now, in);
      if (!heat.gas()) continue;
      if (!was) gasSince = now;
      const uint32_t on = now - gasSince;
      if (on > longestGas) longestGas = on;
      TEST_ASSERT_TRUE_MESSAGE(heat.blower() || on < BLOWER_DELAY_MS + 100, "gas on without the blower");
      TEST_ASSERT_TRUE_MESSAGE(heat.exhaust(), "gas on without the exhaust fan");
      TEST_ASSERT_TRUE_MESSAGE(heat.fault() == Fault::None, "gas on with a fault");
      TEST_ASSERT_TRUE_MESSAGE(in.ventF <= VENT_MAX_F, "gas on with a hot vent");
    }
  }
  bool says(const char* text) { return strstr(heat.status(), text) != nullptr; }
  void off(bool fansOn) {
    TEST_ASSERT_FALSE(heat.gas());
    TEST_ASSERT_EQUAL(fansOn, heat.blower());
    TEST_ASSERT_EQUAL(fansOn, heat.exhaust());
  }
};

// The fault of 2026-12-16 and 2026-12-17: the room reached the setpoint just after the gas
// opened, and the blower never started.
void test_blower_starts_when_room_reaches_setpoint_right_after_gas() {
  Garage g(45.9);
  g.run(200);
  TEST_ASSERT_TRUE(g.heat.gas());
  g.in.roomF = 46.1;
  g.run(4 * SEC);
  TEST_ASSERT_FALSE(g.heat.blower());  // not yet: 4.2 s
  g.run(SEC);
  TEST_ASSERT_TRUE(g.heat.gas());
  TEST_ASSERT_TRUE(g.heat.blower());
}

void test_gas_time_is_limited_between_setpoint_and_stop_point() {
  Garage g(45.9);
  g.run(200);
  g.in.roomF = 46.5;
  g.run(30 * MIN);
  TEST_ASSERT_UINT32_WITHIN(200, 5 * MIN, g.longestGas);
}

void test_heats_past_the_setpoint_then_clears_heat_and_stops() {
  Garage g(45);
  g.run(10 * SEC);
  g.in.roomF = 47.1;
  g.run(100);
  g.off(true);
  g.run(29 * SEC);
  g.off(true);
  g.run(2 * SEC);
  g.off(false);
  g.in.roomF = 46.5;  // falls back, but not below the setpoint
  g.run(MIN);
  g.off(false);
}

void test_rest_between_cycles_keeps_fans_on() {
  Garage g(40);
  g.in.gasRestMs = 30 * SEC;
  g.run(5 * MIN + 500);
  g.off(true);
  g.run(29 * SEC);
  g.off(true);
  g.run(2 * SEC);
  TEST_ASSERT_TRUE(g.heat.gas());
}

void test_vent_limit_trips_and_resumes_on_temperature() {
  Garage g(40);
  g.run(MIN);
  g.in.ventF = 150.5;
  g.run(100);
  g.off(true);
  TEST_ASSERT_FALSE(g.says("SAFETY"));  // normal cycling, not a fault
  TEST_ASSERT_TRUE(g.says("Exhaust reached"));
  g.in.ventF = 129;
  g.run(10 * MIN);
  g.off(true);
  g.in.ventF = 127;
  g.run(200);
  TEST_ASSERT_TRUE(g.heat.gas());
}

void test_vent_trip_keeps_fans_on_after_room_is_warm() {
  Garage g(40);
  g.run(MIN);
  g.in.ventF = 151;
  g.run(SEC);
  g.in.roomF = 50;
  g.in.ventF = 140;
  g.run(5 * MIN);
  g.off(true);
  g.in.ventF = 120;
  g.run(31 * SEC);
  g.off(false);
}

void test_each_fault_stops_gas_with_its_own_message() {
  struct Case { void (*apply)(HeaterInputs&); const char* text; } cases[] = {
      {[](HeaterInputs& i) { i.readingAgeMs = READING_MAX_AGE_MS + 1; }, "stopped arriving"},
      {[](HeaterInputs& i) { i.ventF = NAN; }, "stopped arriving"},
      {[](HeaterInputs& i) { i.stuck = true; }, "stuck"},
      {[](HeaterInputs& i) { i.boardOk = false; }, "on-board temperature sensor"},
      {[](HeaterInputs& i) { i.roomOk = false; }, "in-room temperature sensor"},
      {[](HeaterInputs& i) { i.ventOk = false; }, "exhaust temperature sensor"},
      {[](HeaterInputs& i) { i.ventNotWarming = true; }, "did not warm up"},
      {[](HeaterInputs& i) { i.boardF = 146; }, "on-board sensor too hot"},
      {[](HeaterInputs& i) { i.roomF = 146; }, "in-room sensor too hot"},
      {[](HeaterInputs& i) { i.ventF = 151; }, "Exhaust reached"},
  };
  for (auto& c : cases) {
    Garage g(40);
    g.run(MIN);
    TEST_ASSERT_TRUE(g.heat.gas());
    const HeaterInputs good = g.in;
    c.apply(g.in);
    g.run(100);
    g.off(true);
    TEST_ASSERT_EQUAL_MESSAGE(g.heat.fault() != Fault::VentHot, g.says("SAFETY"), c.text);
    TEST_ASSERT_TRUE_MESSAGE(g.says(c.text), g.heat.status());
    // The fans stop by themselves, except while a hot vent is still cooling.
    g.run(6 * MIN);
    g.off(g.heat.fault() == Fault::VentHot);
    g.in = good;
    g.run(2 * MIN);
    TEST_ASSERT_TRUE_MESSAGE(g.heat.gas(), c.text);
  }
}

void test_losing_the_vent_sensor_while_hot_does_not_run_fans_forever() {
  Garage g(40);
  g.run(MIN);
  g.in.ventF = 151;
  g.run(SEC);
  g.in.ventOk = false;
  g.run(4 * MIN);
  g.off(true);
  g.run(2 * MIN);
  g.off(false);
}

void test_no_heat_before_the_first_readings() {
  Garage g(20);
  g.in.haveReadings = g.in.boardOk = g.in.roomOk = g.in.ventOk = false;
  g.run(5 * SEC);
  g.off(false);
  TEST_ASSERT_TRUE(g.says("Waiting"));
  g.in.readingAgeMs = READING_MAX_AGE_MS;
  g.run(SEC);
  g.off(false);
  TEST_ASSERT_TRUE(g.says("SAFETY"));
}

void test_other_modes() {
  Garage g(40);
  g.run(MIN);
  g.in.mode = Mode::Off;  // the gas stops at once, the fans 30 seconds later
  g.run(100);
  g.off(true);
  g.run(29 * SEC);
  g.off(true);
  g.run(2 * SEC);
  g.off(false);
  g.in.mode = Mode::ExhaustOnly;
  g.run(100);
  TEST_ASSERT_TRUE(g.heat.exhaust() && !g.heat.blower() && !g.heat.gas());
  g.in.mode = Mode::ForceFan;
  g.run(100);
  g.off(true);
  g.in.mode = Mode::Heat;  // turning it back on still honours the rest time
  g.run(SEC);
  TEST_ASSERT_FALSE(g.heat.gas());
  g.run(2 * MIN);
  TEST_ASSERT_TRUE(g.heat.gas());
}

void test_cut_gas_before_an_update() {
  Garage g(40);
  g.run(500);  // before the blower has started
  TEST_ASSERT_TRUE(g.heat.gas());
  g.heat.cutGas(g.now);
  g.off(true);
  g.run(80 * SEC);
  g.off(true);
  g.run(20 * SEC);
  TEST_ASSERT_TRUE(g.heat.gas());
}

void test_restart_while_heating_clears_the_heat() {
  Garage before(40);
  TEST_ASSERT_FALSE(before.heat.heatToClear());
  before.run(MIN);
  TEST_ASSERT_TRUE(before.heat.heatToClear());

  Garage g(40);
  g.in.haveReadings = false;  // none yet after a restart
  g.heat.resumeCooling(g.now);
  g.off(true);
  g.run(5 * SEC);
  g.off(true);
  TEST_ASSERT_TRUE(g.heat.heatToClear());  // a second restart must not lose it
  g.in.haveReadings = true;
  g.run(84 * SEC);
  g.off(true);  // wants heat, so the fans stay on through the gas rest
  g.run(2 * SEC);
  TEST_ASSERT_TRUE(g.heat.gas());
}

void test_restart_cooldown_ends_when_no_heat_is_wanted() {
  for (Mode mode : {Mode::Off, Mode::Unoccupied}) {
    Garage g(60);
    g.in.mode = mode;
    g.heat.resumeCooling(g.now);
    g.run(29 * SEC);
    g.off(true);
    g.run(2 * SEC);
    g.off(false);
    TEST_ASSERT_FALSE(g.heat.heatToClear());
  }
}

void test_fans_turned_on_by_hand_are_not_heat_to_clear() {
  Garage g(40);
  g.in.mode = Mode::ForceFan;
  g.run(MIN);
  g.off(true);
  TEST_ASSERT_FALSE(g.heat.heatToClear());
}

void test_bad_settings() {
  Garage g(40);
  g.in.gasOnMs = 0xFFFFFFFF;
  g.run(20 * MIN);
  TEST_ASSERT_UINT32_WITHIN(200, 15 * MIN, g.longestGas);
  Garage n(40);
  n.in.lowSetF = NAN;
  n.run(MIN);
  n.off(false);
}

void test_clock_wrap() {
  Garage g(40, 0xFFFFFFFF - 2 * MIN + 1);  // wraps two minutes in
  g.run(30 * MIN);
  TEST_ASSERT_UINT32_WITHIN(200, 5 * MIN, g.longestGas);
}

// Random temperatures, faults, and mode changes. Garage::run checks the rules on every step.
void test_rules_hold_under_random_changes() {
  uint32_t seed = 1;
  auto rnd = [&seed](uint32_t n) {
    seed = seed * 1664525u + 1013904223u;
    return (seed >> 16) % n;
  };
  Garage g(46);
  uint32_t gasSteps = 0;
  for (int i = 0; i < 200000; i++) {
    g.in.roomF = 44 + rnd(50) / 10.0f;
    g.in.ventF = rnd(40) ? 60 + rnd(80) : 100 + rnd(80);
    g.in.mode = rnd(50) ? Mode::Unoccupied : static_cast<Mode>(1 + rnd(5));
    g.in.roomOk = rnd(60) != 0;
    g.in.readingAgeMs = rnd(60) ? 1500 : 20000;
    g.run(100 * (1 + rnd(100)));
    gasSteps += g.heat.gas();
  }
  TEST_ASSERT_TRUE(gasSteps > 1000);
  TEST_ASSERT_TRUE(g.longestGas <= 5 * MIN + 100);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_blower_starts_when_room_reaches_setpoint_right_after_gas);
  RUN_TEST(test_gas_time_is_limited_between_setpoint_and_stop_point);
  RUN_TEST(test_heats_past_the_setpoint_then_clears_heat_and_stops);
  RUN_TEST(test_rest_between_cycles_keeps_fans_on);
  RUN_TEST(test_vent_limit_trips_and_resumes_on_temperature);
  RUN_TEST(test_vent_trip_keeps_fans_on_after_room_is_warm);
  RUN_TEST(test_each_fault_stops_gas_with_its_own_message);
  RUN_TEST(test_losing_the_vent_sensor_while_hot_does_not_run_fans_forever);
  RUN_TEST(test_no_heat_before_the_first_readings);
  RUN_TEST(test_other_modes);
  RUN_TEST(test_cut_gas_before_an_update);
  RUN_TEST(test_restart_while_heating_clears_the_heat);
  RUN_TEST(test_restart_cooldown_ends_when_no_heat_is_wanted);
  RUN_TEST(test_fans_turned_on_by_hand_are_not_heat_to_clear);
  RUN_TEST(test_bad_settings);
  RUN_TEST(test_clock_wrap);
  RUN_TEST(test_rules_hold_under_random_changes);
  return UNITY_END();
}
