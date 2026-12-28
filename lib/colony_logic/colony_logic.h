// Coolony control logic: every decision the controller makes, with no
// hardware dependencies.
//
// Nothing here includes Arduino.h or FreeRTOS headers. The firmware calls
// these functions with real sensor values; the native unit tests call the
// very same functions with chosen values. All arithmetic is float (never
// double), matching the ESP32's single-precision FPU, so the native golden
// test sees the same numbers as the firmware.
//
// A missing or failed reading is represented as NaN throughout.

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace colony {

// --- States ---

enum class State : uint8_t { COMFORT, PASSIVE, ACTIVE, FAULT };

const char* stateName(State state);

// --- Individual decisions ---

// True if outdoor is a valid reading and at least OUTSIDE_COOLER_MARGIN_C
// cooler than indoor. A NaN outdoor reading counts as "not cooler", so the
// vents never open on untrusted data.
bool isOutsideCooler(float indoorC, float outdoorC);

// Next state from the current state and the (filtered) indoor temperature.
// NaN indoor means FAULT. Leaving FAULT re-decides immediately from COMFORT
// in the same call ("instant recovery"), instead of spending a cycle there.
State decideState(State current, float indoorC, bool outsideIsCooler);

// Cooler PWM duty (0-255). Proportional in ACTIVE: 0 at COOLER_START_TEMP_C,
// 255 at COOLER_FULL_TEMP_C, clamped, truncated like v1. 0 in every other state.
uint8_t coolerDuty(State state, float indoorC);

// Vent position for a state. In FAULT the vents open only if the outdoor
// reading is valid and mild (FAULT_VENT_MIN_OUTDOOR_C..FAULT_VENT_MAX_OUTDOOR_C).
bool ventsOpen(State state, bool outsideIsCooler, float outdoorC);

// Heat alarm with hysteresis: on at ALARM_TEMP_C, off at ALARM_CLEAR_TEMP_C,
// unchanged in between (and unchanged for NaN).
bool updateHeatAlarm(bool alarmOn, float indoorC);

// Servo pulse width (µs) to an LEDC duty value at SERVO_PWM_RESOLUTION_BITS.
uint32_t pulseWidthToDuty(uint32_t pulseWidthUs);

// Uptime for the OLED: "2h14m" below one day, "3d02h" from one day on.
// Writes at most size - 1 characters plus the terminating NUL.
void formatUptime(uint32_t seconds, char* out, size_t size);

// --- Glitch filter ---

// Ignores up to FAULT_CONFIRM_READINGS - 1 bad readings in a row by holding
// the last good value. The fail counter saturates, so a long fault can never
// wrap it back to zero.
struct GlitchFilter {
  uint8_t failCount = 0;
  float lastGoodC;  // NaN until the first good reading

  GlitchFilter();

  // Returns the value to use this cycle: the raw reading if valid, the last
  // good value during a short dropout, or NaN once the fault is confirmed.
  float filter(float rawC);
};

// --- Cooler plausibility check ---

// The cooler is suspect (open door, broken fan, loose cable) if it was at
// full duty (COOLER_FULL_DUTY) for the whole COOLER_CHECK_MS window and
// indoor did not fall at all over that window (flat or rising). A cooler
// holding the room steady at partial power, or one that only reached full
// power during the window, is never flagged. Re-checked every
// COOLER_CHECK_MS while it runs; cleared as soon as the cooler is off.
struct CoolerCheck {
  bool running = false;
  uint32_t startMs = 0;
  float startC;
  bool fullDutyAllWindow = false;  // every update in the current window was at full duty
  bool suspect = false;

  CoolerCheck();
  void update(uint8_t duty, float indoorC, uint32_t nowMs);
};

// --- Energy meters ---

// Coolony's cooler energy, plus a shadow thermostat that sees the same
// indoor temperature, runs a cooler fully on at COMFORT_EXIT_TEMP_C and off
// at COMFORT_RETURN_TEMP_C, and has no vents. Energy = power x time.
struct EnergyMeters {
  float coolonyWh = 0.0f;
  float thermostatWh = 0.0f;
  bool thermostatOn = false;

  void update(uint8_t coolonyDuty, float indoorC, float hoursPerReading);

  // Saving vs the thermostat in percent. Only meaningful when
  // hasComparison() is true (the thermostat used some energy).
  bool hasComparison() const;
  float percentSaved() const;
};

// --- Alarm beeps ---

// A beep pattern: on for onMs at the start of every periodMs. periodMs == 0
// means silent.
struct BeepPattern {
  uint32_t periodMs;
  uint32_t onMs;
};

// The most urgent alarm wins: FAULT > heat > cooler check.
BeepPattern chooseBeep(State state, bool heatAlarm, bool coolerSuspect);

// Whether the buzzer should sound at time nowMs for this pattern.
bool beepOn(BeepPattern pattern, uint32_t nowMs);

// Any alarm active at all (FAULT, heat or cooler check).
bool alarmActive(State state, bool heatAlarm, bool coolerSuspect);

// --- Weather replay ---

// One replayed day: hourly indoor and outdoor temperatures, each hour
// repeated readingsPerHour times.
struct ReplayDay {
  const float* indoorC;
  const float* outdoorC;
  uint8_t hours;
  uint8_t readingsPerHour;
};

struct ReplayClock {
  uint16_t readingIndex = 0;
  bool finished = false;

  // Overwrites indoorC/outdoorC with the next replay reading and returns the
  // replay hour that was used for this reading (equal to day.hours once the
  // day is over). After the day ends it keeps returning the last hour's
  // values, so live sensor values can't drive the cooler or alarm behind
  // the summary screen.
  uint8_t next(const ReplayDay& day, float& indoorC, float& outdoorC);
};

// --- One full control cycle ---

// Everything the controller decided in one cycle.
struct CycleResult {
  State state;
  float indoorC;   // after the glitch filter (NaN in FAULT)
  float outdoorC;  // as given
  uint8_t duty;
  bool ventsOpen;
  bool heatAlarm;
  bool coolerSuspect;
  bool alarm;
};

// Runs one sense -> decide -> act cycle in the same order as v1:
// glitch filter, outside comparison, state, cooler and vents, energy meters,
// cooler check, heat alarm.
class Controller {
 public:
  explicit Controller(float hoursPerReading);

  // indoorC/outdoorC: raw readings (NaN if failed). nowMs: a monotonic
  // millisecond clock for the cooler check. meterEnergy: false freezes the
  // energy meters (used once the replay day is over).
  CycleResult step(float indoorC, float outdoorC, uint32_t nowMs, bool meterEnergy);

  const EnergyMeters& energy() const { return meters_; }
  State state() const { return state_; }

 private:
  float hoursPerReading_;
  State state_ = State::COMFORT;
  GlitchFilter filter_;
  CoolerCheck coolerCheck_;
  EnergyMeters meters_;
  bool heatAlarm_ = false;
};

}  // namespace colony
