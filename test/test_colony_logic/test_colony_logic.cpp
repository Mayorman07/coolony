// Unit tests for the pure Coolony control logic.
// Run on the host with:  pio test -e native

#include <unity.h>

#include <cmath>
#include <cstdio>

#include "colony_logic.h"
#include "config.h"

using colony::BeepPattern;
using colony::Controller;
using colony::CoolerCheck;
using colony::CycleResult;
using colony::EnergyMeters;
using colony::GlitchFilter;
using colony::ReplayClock;
using colony::ReplayDay;
using colony::State;

// Compare states by name, so a failure reads "Expected 'PASSIVE' Was 'ACTIVE'".
#define ASSERT_STATE(expected, actual) \
  TEST_ASSERT_EQUAL_STRING(colony::stateName(expected), colony::stateName(actual))

static const float COOL_OUTSIDE_C = 20.0f;  // well below indoor: "outside is cooler"
static const float HOT_OUTSIDE_C = 35.0f;   // above indoor: "outside is not cooler"

void setUp() {}
void tearDown() {}

// ---------------------------------------------------------------------------
// isOutsideCooler
// ---------------------------------------------------------------------------

void test_outside_cooler_needs_full_margin() {
  TEST_ASSERT_TRUE(colony::isOutsideCooler(28.0f, 27.0f));   // exactly 1 °C cooler
  TEST_ASSERT_FALSE(colony::isOutsideCooler(28.0f, 27.5f));  // only 0.5 °C cooler
  TEST_ASSERT_FALSE(colony::isOutsideCooler(28.0f, 30.0f));  // warmer outside
}

void test_nan_outdoor_is_not_cooler() {
  TEST_ASSERT_FALSE(colony::isOutsideCooler(30.0f, NAN));
}

// ---------------------------------------------------------------------------
// decideState: every transition, including the hysteresis edges
// ---------------------------------------------------------------------------

void test_comfort_stays_below_exit_threshold() {
  ASSERT_STATE(State::COMFORT, colony::decideState(State::COMFORT, 26.9f, true));
}

void test_comfort_to_passive_at_exit_threshold_when_outside_cooler() {
  ASSERT_STATE(State::PASSIVE, colony::decideState(State::COMFORT, 27.0f, true));
}

void test_comfort_to_active_when_outside_not_cooler() {
  ASSERT_STATE(State::ACTIVE, colony::decideState(State::COMFORT, 27.0f, false));
}

void test_comfort_to_active_at_active_threshold_even_if_outside_cooler() {
  ASSERT_STATE(State::ACTIVE, colony::decideState(State::COMFORT, 29.0f, true));
}

void test_passive_back_to_comfort_only_at_return_threshold() {
  ASSERT_STATE(State::PASSIVE, colony::decideState(State::PASSIVE, 26.1f, true));
  ASSERT_STATE(State::COMFORT, colony::decideState(State::PASSIVE, 26.0f, true));
}

void test_passive_to_active_at_active_threshold() {
  ASSERT_STATE(State::PASSIVE, colony::decideState(State::PASSIVE, 28.9f, true));
  ASSERT_STATE(State::ACTIVE, colony::decideState(State::PASSIVE, 29.0f, true));
}

void test_passive_to_active_when_outside_stops_being_cooler() {
  ASSERT_STATE(State::ACTIVE, colony::decideState(State::PASSIVE, 27.5f, false));
}

void test_active_back_to_comfort_at_return_threshold() {
  ASSERT_STATE(State::COMFORT, colony::decideState(State::ACTIVE, 26.0f, false));
  ASSERT_STATE(State::COMFORT, colony::decideState(State::ACTIVE, 26.0f, true));
}

void test_active_to_passive_only_at_exit_threshold_with_cooler_outside() {
  ASSERT_STATE(State::ACTIVE, colony::decideState(State::ACTIVE, 28.1f, true));
  ASSERT_STATE(State::PASSIVE, colony::decideState(State::ACTIVE, 28.0f, true));
  ASSERT_STATE(State::ACTIVE, colony::decideState(State::ACTIVE, 28.0f, false));
}

void test_nan_indoor_means_fault_from_every_state() {
  ASSERT_STATE(State::FAULT, colony::decideState(State::COMFORT, NAN, true));
  ASSERT_STATE(State::FAULT, colony::decideState(State::PASSIVE, NAN, true));
  ASSERT_STATE(State::FAULT, colony::decideState(State::ACTIVE, NAN, true));
  ASSERT_STATE(State::FAULT, colony::decideState(State::FAULT, NAN, true));
}

void test_fault_recovers_instantly_into_the_right_state() {
  ASSERT_STATE(State::COMFORT, colony::decideState(State::FAULT, 24.0f, true));
  ASSERT_STATE(State::PASSIVE, colony::decideState(State::FAULT, 28.0f, true));
  ASSERT_STATE(State::ACTIVE, colony::decideState(State::FAULT, 28.0f, false));
  ASSERT_STATE(State::ACTIVE, colony::decideState(State::FAULT, 30.0f, true));
}

// ---------------------------------------------------------------------------
// coolerDuty
// ---------------------------------------------------------------------------

void test_duty_proportional_endpoints() {
  TEST_ASSERT_EQUAL_UINT8(0, colony::coolerDuty(State::ACTIVE, 26.0f));
  TEST_ASSERT_EQUAL_UINT8(255, colony::coolerDuty(State::ACTIVE, 32.0f));
}

void test_duty_truncates_like_v1() {
  // 29.5 °C -> 0.5833 * 255 = 148.75 -> 148 (the duty in the v1 README example)
  TEST_ASSERT_EQUAL_UINT8(148, colony::coolerDuty(State::ACTIVE, 29.5f));
  // 29.0 °C -> 0.5 * 255 = 127.5 -> 127
  TEST_ASSERT_EQUAL_UINT8(127, colony::coolerDuty(State::ACTIVE, 29.0f));
}

void test_duty_is_clamped() {
  TEST_ASSERT_EQUAL_UINT8(255, colony::coolerDuty(State::ACTIVE, 40.0f));
  TEST_ASSERT_EQUAL_UINT8(0, colony::coolerDuty(State::ACTIVE, 20.0f));
}

void test_duty_zero_outside_active() {
  TEST_ASSERT_EQUAL_UINT8(0, colony::coolerDuty(State::COMFORT, 34.0f));
  TEST_ASSERT_EQUAL_UINT8(0, colony::coolerDuty(State::PASSIVE, 34.0f));
  TEST_ASSERT_EQUAL_UINT8(0, colony::coolerDuty(State::FAULT, 34.0f));
}

// ---------------------------------------------------------------------------
// ventsOpen
// ---------------------------------------------------------------------------

void test_vents_by_state() {
  TEST_ASSERT_FALSE(colony::ventsOpen(State::COMFORT, true, COOL_OUTSIDE_C));
  TEST_ASSERT_TRUE(colony::ventsOpen(State::PASSIVE, true, COOL_OUTSIDE_C));
  TEST_ASSERT_TRUE(colony::ventsOpen(State::ACTIVE, true, COOL_OUTSIDE_C));
  TEST_ASSERT_FALSE(colony::ventsOpen(State::ACTIVE, false, HOT_OUTSIDE_C));
}

void test_fault_vents_open_only_for_valid_mild_outdoor() {
  TEST_ASSERT_TRUE(colony::ventsOpen(State::FAULT, false, 10.0f));
  TEST_ASSERT_TRUE(colony::ventsOpen(State::FAULT, false, 20.0f));
  TEST_ASSERT_TRUE(colony::ventsOpen(State::FAULT, false, 30.0f));
  TEST_ASSERT_FALSE(colony::ventsOpen(State::FAULT, false, 9.9f));
  TEST_ASSERT_FALSE(colony::ventsOpen(State::FAULT, false, 30.1f));
  TEST_ASSERT_FALSE(colony::ventsOpen(State::FAULT, false, NAN));
}

// ---------------------------------------------------------------------------
// Glitch filter
// ---------------------------------------------------------------------------

void test_glitch_filter_holds_last_good_value() {
  GlitchFilter f;
  TEST_ASSERT_EQUAL_FLOAT(25.0f, f.filter(25.0f));
  TEST_ASSERT_EQUAL_FLOAT(25.0f, f.filter(NAN));  // 1st bad: held
  TEST_ASSERT_EQUAL_FLOAT(25.0f, f.filter(NAN));  // 2nd bad: held
  TEST_ASSERT_TRUE(std::isnan(f.filter(NAN)));    // 3rd bad: fault confirmed
}

void test_glitch_filter_good_reading_resets_counter() {
  GlitchFilter f;
  f.filter(25.0f);
  f.filter(NAN);
  f.filter(NAN);
  TEST_ASSERT_EQUAL_FLOAT(26.0f, f.filter(26.0f));
  TEST_ASSERT_EQUAL_UINT8(0, f.failCount);
  TEST_ASSERT_EQUAL_FLOAT(26.0f, f.filter(NAN));  // counting starts again
}

void test_glitch_filter_counter_saturates() {
  GlitchFilter f;
  f.filter(25.0f);
  for (int i = 0; i < 1000; i++) {
    f.filter(NAN);
  }
  TEST_ASSERT_EQUAL_UINT8(FAULT_CONFIRM_READINGS, f.failCount);
  TEST_ASSERT_TRUE(std::isnan(f.filter(NAN)));  // still faulted, never wrapped
  TEST_ASSERT_EQUAL_FLOAT(24.0f, f.filter(24.0f));
}

void test_glitch_filter_bad_first_reading_is_nan() {
  // nothing good to hold yet, as in v1
  GlitchFilter f;
  TEST_ASSERT_TRUE(std::isnan(f.filter(NAN)));
}

// ---------------------------------------------------------------------------
// Controller: FAULT entry and recovery through the full cycle
// ---------------------------------------------------------------------------

void test_fault_after_three_bad_readings_and_instant_recovery() {
  Controller c(LIVE_HOURS_PER_READING);
  uint32_t now = 0;

  CycleResult r = c.step(24.0f, COOL_OUTSIDE_C, now += SENSOR_INTERVAL_MS, true);
  ASSERT_STATE(State::COMFORT, r.state);

  r = c.step(NAN, COOL_OUTSIDE_C, now += SENSOR_INTERVAL_MS, true);
  ASSERT_STATE(State::COMFORT, r.state);
  TEST_ASSERT_EQUAL_FLOAT(24.0f, r.indoorC);
  TEST_ASSERT_FALSE(r.alarm);

  r = c.step(NAN, COOL_OUTSIDE_C, now += SENSOR_INTERVAL_MS, true);
  ASSERT_STATE(State::COMFORT, r.state);

  r = c.step(NAN, COOL_OUTSIDE_C, now += SENSOR_INTERVAL_MS, true);
  ASSERT_STATE(State::FAULT, r.state);
  TEST_ASSERT_EQUAL_UINT8(0, r.duty);
  TEST_ASSERT_TRUE(r.ventsOpen);  // outdoor 20 °C: valid and mild
  TEST_ASSERT_TRUE(r.alarm);

  // sensor back at 28 °C with cooler air outside: straight to PASSIVE
  r = c.step(28.0f, COOL_OUTSIDE_C, now += SENSOR_INTERVAL_MS, true);
  ASSERT_STATE(State::PASSIVE, r.state);
  TEST_ASSERT_FALSE(r.alarm);
}

// ---------------------------------------------------------------------------
// Heat alarm
// ---------------------------------------------------------------------------

void test_heat_alarm_hysteresis() {
  bool alarm = false;
  alarm = colony::updateHeatAlarm(alarm, 31.9f);
  TEST_ASSERT_FALSE(alarm);
  alarm = colony::updateHeatAlarm(alarm, 32.0f);
  TEST_ASSERT_TRUE(alarm);
  alarm = colony::updateHeatAlarm(alarm, 31.5f);  // between thresholds: stays on
  TEST_ASSERT_TRUE(alarm);
  alarm = colony::updateHeatAlarm(alarm, 31.0f);
  TEST_ASSERT_FALSE(alarm);
  alarm = colony::updateHeatAlarm(alarm, 31.5f);  // between thresholds: stays off
  TEST_ASSERT_FALSE(alarm);
}

void test_heat_alarm_keeps_value_on_nan() {
  TEST_ASSERT_TRUE(colony::updateHeatAlarm(true, NAN));
  TEST_ASSERT_FALSE(colony::updateHeatAlarm(false, NAN));
}

// ---------------------------------------------------------------------------
// Cooler plausibility check
// ---------------------------------------------------------------------------

// Only a cooler at full duty whose room did not fall over the window is
// suspect. PARTIAL_DUTY is any duty above 0 and below COOLER_FULL_DUTY.
static const uint8_t PARTIAL_DUTY = 200;

// Runs the cooler at `duty` for one full check window, starting at startC
// and ending at endC, and returns the check's state at the end.
static CoolerCheck runCheckWindow(uint8_t duty, float startC, float endC) {
  CoolerCheck check;
  check.update(duty, startC, 0);
  check.update(duty, endC, COOLER_CHECK_MS);
  return check;
}

void test_cooler_partial_power_flat_is_ok() {
  // the false positive being fixed: holding the room steady at partial power
  TEST_ASSERT_FALSE(runCheckWindow(PARTIAL_DUTY, 30.0f, 30.0f).suspect);
}

void test_cooler_partial_power_rising_is_ok() {
  // still ramping up towards full power, not maxed out yet
  TEST_ASSERT_FALSE(runCheckWindow(PARTIAL_DUTY, 30.0f, 30.5f).suspect);
}

void test_cooler_full_power_flat_is_suspect() {
  CoolerCheck check;
  check.update(COOLER_FULL_DUTY, 33.0f, 1000);
  check.update(COOLER_FULL_DUTY, 33.0f, 1000 + COOLER_CHECK_MS - 1);
  TEST_ASSERT_FALSE(check.suspect);  // window not over yet
  check.update(COOLER_FULL_DUTY, 33.0f, 1000 + COOLER_CHECK_MS);
  TEST_ASSERT_TRUE(check.suspect);
}

void test_cooler_full_power_rising_is_suspect() {
  TEST_ASSERT_TRUE(runCheckWindow(COOLER_FULL_DUTY, 33.0f, 33.5f).suspect);
}

void test_cooler_full_power_falling_is_ok() {
  TEST_ASSERT_FALSE(runCheckWindow(COOLER_FULL_DUTY, 33.0f, 32.5f).suspect);
  // any real fall counts as working, not only drops of 0.5 °C or more
  TEST_ASSERT_FALSE(runCheckWindow(COOLER_FULL_DUTY, 33.0f, 32.9f).suspect);
}

void test_cooler_reaching_full_only_at_window_end_is_ok() {
  // partial duty for most of the window, full power only on the last update:
  // it has not had a window at full power yet, so a flat room is not judged
  CoolerCheck check;
  check.update(PARTIAL_DUTY, 33.0f, 0);
  check.update(PARTIAL_DUTY, 33.0f, COOLER_CHECK_MS / 3);
  check.update(PARTIAL_DUTY, 33.0f, 2 * COOLER_CHECK_MS / 3);
  check.update(COOLER_FULL_DUTY, 33.0f, COOLER_CHECK_MS);
  TEST_ASSERT_FALSE(check.suspect);
}

void test_cooler_check_restarts_window_and_can_clear() {
  CoolerCheck check;
  check.update(COOLER_FULL_DUTY, 33.0f, 0);
  check.update(COOLER_FULL_DUTY, 33.0f, COOLER_CHECK_MS);
  TEST_ASSERT_TRUE(check.suspect);
  check.update(COOLER_FULL_DUTY, 32.0f, 2 * COOLER_CHECK_MS);  // fell 1 °C in the next window
  TEST_ASSERT_FALSE(check.suspect);
}

void test_cooler_off_clears_suspect() {
  CoolerCheck check;
  check.update(COOLER_FULL_DUTY, 33.0f, 0);
  check.update(COOLER_FULL_DUTY, 33.0f, COOLER_CHECK_MS);
  TEST_ASSERT_TRUE(check.suspect);
  check.update(0, 33.0f, COOLER_CHECK_MS + 2000);
  TEST_ASSERT_FALSE(check.suspect);
  TEST_ASSERT_FALSE(check.running);
}

void test_cooler_check_survives_millis_wrap() {
  CoolerCheck check;
  uint32_t start = 0xFFFFFFFFu - 1000u;
  check.update(COOLER_FULL_DUTY, 33.0f, start);
  check.update(COOLER_FULL_DUTY, 33.0f, start + COOLER_CHECK_MS);  // wraps past zero
  TEST_ASSERT_TRUE(check.suspect);
}

// ---------------------------------------------------------------------------
// Beep patterns
// ---------------------------------------------------------------------------

void test_beep_priority_fault_over_heat_over_cooler() {
  BeepPattern p = colony::chooseBeep(State::FAULT, true, true);
  TEST_ASSERT_EQUAL_UINT32(FAULT_BEEP_PERIOD_MS, p.periodMs);
  TEST_ASSERT_EQUAL_UINT32(FAULT_BEEP_ON_MS, p.onMs);

  p = colony::chooseBeep(State::ACTIVE, true, true);
  TEST_ASSERT_EQUAL_UINT32(HEAT_BEEP_PERIOD_MS, p.periodMs);
  TEST_ASSERT_EQUAL_UINT32(HEAT_BEEP_ON_MS, p.onMs);

  p = colony::chooseBeep(State::ACTIVE, false, true);
  TEST_ASSERT_EQUAL_UINT32(COOLER_BEEP_PERIOD_MS, p.periodMs);
  TEST_ASSERT_EQUAL_UINT32(COOLER_BEEP_ON_MS, p.onMs);

  p = colony::chooseBeep(State::ACTIVE, false, false);
  TEST_ASSERT_EQUAL_UINT32(0, p.periodMs);
}

void test_beep_on_timing() {
  BeepPattern fault = colony::chooseBeep(State::FAULT, false, false);
  TEST_ASSERT_TRUE(colony::beepOn(fault, 0));
  TEST_ASSERT_TRUE(colony::beepOn(fault, 199));
  TEST_ASSERT_FALSE(colony::beepOn(fault, 200));
  TEST_ASSERT_FALSE(colony::beepOn(fault, 399));
  TEST_ASSERT_TRUE(colony::beepOn(fault, 400));
}

void test_silent_pattern_never_beeps() {
  BeepPattern silent = colony::chooseBeep(State::COMFORT, false, false);
  for (uint32_t t = 0; t < 5000; t += 50) {
    TEST_ASSERT_FALSE(colony::beepOn(silent, t));
  }
}

void test_alarm_active_for_any_alarm() {
  TEST_ASSERT_FALSE(colony::alarmActive(State::ACTIVE, false, false));
  TEST_ASSERT_TRUE(colony::alarmActive(State::FAULT, false, false));
  TEST_ASSERT_TRUE(colony::alarmActive(State::COMFORT, true, false));
  TEST_ASSERT_TRUE(colony::alarmActive(State::COMFORT, false, true));
}

// ---------------------------------------------------------------------------
// Energy meters and shadow thermostat
// ---------------------------------------------------------------------------

void test_energy_meter_counts_duty_fraction() {
  EnergyMeters m;
  m.update(255, 34.0f, 1.0f);  // full power for one hour
  TEST_ASSERT_FLOAT_WITHIN(0.001f, COOLER_RATED_W, m.coolonyWh);
  m.update(0, 34.0f, 1.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, COOLER_RATED_W, m.coolonyWh);
}

void test_shadow_thermostat_hysteresis() {
  EnergyMeters m;
  m.update(0, 26.5f, 1.0f);  // below 27: off
  TEST_ASSERT_FALSE(m.thermostatOn);
  m.update(0, 27.0f, 1.0f);  // on at 27
  TEST_ASSERT_TRUE(m.thermostatOn);
  m.update(0, 26.5f, 1.0f);  // stays on until 26
  TEST_ASSERT_TRUE(m.thermostatOn);
  m.update(0, 26.0f, 1.0f);
  TEST_ASSERT_FALSE(m.thermostatOn);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 2.0f * COOLER_RATED_W, m.thermostatWh);
}

void test_no_comparison_when_thermostat_never_ran() {
  EnergyMeters m;
  m.update(0, 20.0f, 1.0f);
  TEST_ASSERT_FALSE(m.hasComparison());
}

void test_meters_frozen_when_not_metering() {
  Controller c(1.0f);
  c.step(34.0f, HOT_OUTSIDE_C, 0, false);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, c.energy().coolonyWh);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, c.energy().thermostatWh);
}

// ---------------------------------------------------------------------------
// Replay clock
// ---------------------------------------------------------------------------

void test_replay_clock_walks_the_day_then_holds_last_hour() {
  const ReplayDay day = {REPLAY_INDOOR_C, REPLAY_OUTDOOR_C, REPLAY_HOURS, REPLAY_READINGS_PER_HOUR};
  ReplayClock clock;
  float in = NAN;
  float out = NAN;

  TEST_ASSERT_EQUAL_UINT8(0, clock.next(day, in, out));
  TEST_ASSERT_EQUAL_FLOAT(REPLAY_INDOOR_C[0], in);
  for (int i = 1; i < REPLAY_HOURS * REPLAY_READINGS_PER_HOUR; i++) {
    clock.next(day, in, out);
  }
  TEST_ASSERT_FALSE(clock.finished);
  TEST_ASSERT_EQUAL_FLOAT(REPLAY_INDOOR_C[REPLAY_HOURS - 1], in);

  in = 99.0f;  // a live sensor value must not leak through after the day
  TEST_ASSERT_EQUAL_UINT8(REPLAY_HOURS, clock.next(day, in, out));
  TEST_ASSERT_TRUE(clock.finished);
  TEST_ASSERT_EQUAL_FLOAT(REPLAY_INDOOR_C[REPLAY_HOURS - 1], in);
  TEST_ASSERT_EQUAL_FLOAT(REPLAY_OUTDOOR_C[REPLAY_HOURS - 1], out);
}

// ---------------------------------------------------------------------------
// Servo pulse conversion
// ---------------------------------------------------------------------------

void test_pulse_width_to_duty() {
  TEST_ASSERT_EQUAL_UINT32(409, colony::pulseWidthToDuty(VENT_CLOSED_PULSE_US));   // 500 µs
  TEST_ASSERT_EQUAL_UINT32(1228, colony::pulseWidthToDuty(VENT_OPEN_PULSE_US));    // 1500 µs
}

// ---------------------------------------------------------------------------
// Uptime text for the OLED
// ---------------------------------------------------------------------------

void test_format_uptime_hours_and_minutes() {
  char text[12];
  colony::formatUptime(0, text, sizeof(text));
  TEST_ASSERT_EQUAL_STRING("0h00m", text);
  colony::formatUptime(2 * 3600 + 14 * 60 + 59, text, sizeof(text));
  TEST_ASSERT_EQUAL_STRING("2h14m", text);
  colony::formatUptime(86399, text, sizeof(text));
  TEST_ASSERT_EQUAL_STRING("23h59m", text);
}

void test_format_uptime_days_and_hours() {
  char text[12];
  colony::formatUptime(86400, text, sizeof(text));
  TEST_ASSERT_EQUAL_STRING("1d00h", text);
  colony::formatUptime(3 * 86400 + 2 * 3600 + 59 * 60, text, sizeof(text));
  TEST_ASSERT_EQUAL_STRING("3d02h", text);
}

void test_format_uptime_never_overflows_buffer() {
  char text[4];
  colony::formatUptime(86399, text, sizeof(text));
  TEST_ASSERT_EQUAL_STRING("23h", text);  // truncated, still NUL-terminated
}

// ---------------------------------------------------------------------------
// Golden test: the full v1 replay day must reproduce the v1.0 result
// (7576.47 Wh vs 11000.00 Wh, 31.1 % saved). If this fails, the logic
// extraction changed behaviour: fix the logic, not this test.
// ---------------------------------------------------------------------------

void test_golden_replay_day_matches_v1() {
  const ReplayDay day = {REPLAY_INDOOR_C, REPLAY_OUTDOOR_C, REPLAY_HOURS, REPLAY_READINGS_PER_HOUR};
  Controller controller(REPLAY_HOURS_PER_READING);
  ReplayClock clock;
  uint32_t nowMs = 0;

  // a few extra cycles past the end of the day: meters must stay frozen
  const int cycles = REPLAY_HOURS * REPLAY_READINGS_PER_HOUR + 5;
  for (int i = 0; i < cycles; i++) {
    float indoorC = NAN;  // no live sensors: replay supplies the values
    float outdoorC = NAN;
    clock.next(day, indoorC, outdoorC);
    controller.step(indoorC, outdoorC, nowMs, !clock.finished);
    nowMs += SENSOR_INTERVAL_MS;
  }

  char summary[96];
  snprintf(summary, sizeof(summary), "Coolony %.2f Wh, thermostat %.2f Wh, saved %.1f %%",
           controller.energy().coolonyWh, controller.energy().thermostatWh,
           controller.energy().percentSaved());
  TEST_MESSAGE(summary);

  TEST_ASSERT_TRUE(clock.finished);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 7576.47f, controller.energy().coolonyWh);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 11000.00f, controller.energy().thermostatWh);
  TEST_ASSERT_TRUE(controller.energy().hasComparison());
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 31.1f, controller.energy().percentSaved());
}

int main() {
  UNITY_BEGIN();

  RUN_TEST(test_outside_cooler_needs_full_margin);
  RUN_TEST(test_nan_outdoor_is_not_cooler);

  RUN_TEST(test_comfort_stays_below_exit_threshold);
  RUN_TEST(test_comfort_to_passive_at_exit_threshold_when_outside_cooler);
  RUN_TEST(test_comfort_to_active_when_outside_not_cooler);
  RUN_TEST(test_comfort_to_active_at_active_threshold_even_if_outside_cooler);
  RUN_TEST(test_passive_back_to_comfort_only_at_return_threshold);
  RUN_TEST(test_passive_to_active_at_active_threshold);
  RUN_TEST(test_passive_to_active_when_outside_stops_being_cooler);
  RUN_TEST(test_active_back_to_comfort_at_return_threshold);
  RUN_TEST(test_active_to_passive_only_at_exit_threshold_with_cooler_outside);
  RUN_TEST(test_nan_indoor_means_fault_from_every_state);
  RUN_TEST(test_fault_recovers_instantly_into_the_right_state);

  RUN_TEST(test_duty_proportional_endpoints);
  RUN_TEST(test_duty_truncates_like_v1);
  RUN_TEST(test_duty_is_clamped);
  RUN_TEST(test_duty_zero_outside_active);

  RUN_TEST(test_vents_by_state);
  RUN_TEST(test_fault_vents_open_only_for_valid_mild_outdoor);

  RUN_TEST(test_glitch_filter_holds_last_good_value);
  RUN_TEST(test_glitch_filter_good_reading_resets_counter);
  RUN_TEST(test_glitch_filter_counter_saturates);
  RUN_TEST(test_glitch_filter_bad_first_reading_is_nan);
  RUN_TEST(test_fault_after_three_bad_readings_and_instant_recovery);

  RUN_TEST(test_heat_alarm_hysteresis);
  RUN_TEST(test_heat_alarm_keeps_value_on_nan);

  RUN_TEST(test_cooler_partial_power_flat_is_ok);
  RUN_TEST(test_cooler_partial_power_rising_is_ok);
  RUN_TEST(test_cooler_full_power_flat_is_suspect);
  RUN_TEST(test_cooler_full_power_rising_is_suspect);
  RUN_TEST(test_cooler_full_power_falling_is_ok);
  RUN_TEST(test_cooler_reaching_full_only_at_window_end_is_ok);
  RUN_TEST(test_cooler_check_restarts_window_and_can_clear);
  RUN_TEST(test_cooler_off_clears_suspect);
  RUN_TEST(test_cooler_check_survives_millis_wrap);

  RUN_TEST(test_beep_priority_fault_over_heat_over_cooler);
  RUN_TEST(test_beep_on_timing);
  RUN_TEST(test_silent_pattern_never_beeps);
  RUN_TEST(test_alarm_active_for_any_alarm);

  RUN_TEST(test_energy_meter_counts_duty_fraction);
  RUN_TEST(test_shadow_thermostat_hysteresis);
  RUN_TEST(test_no_comparison_when_thermostat_never_ran);
  RUN_TEST(test_meters_frozen_when_not_metering);

  RUN_TEST(test_replay_clock_walks_the_day_then_holds_last_hour);
  RUN_TEST(test_pulse_width_to_duty);

  RUN_TEST(test_format_uptime_hours_and_minutes);
  RUN_TEST(test_format_uptime_days_and_hours);
  RUN_TEST(test_format_uptime_never_overflows_buffer);

  RUN_TEST(test_golden_replay_day_matches_v1);

  return UNITY_END();
}
