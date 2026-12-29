// Coolony control logic. See colony_logic.h for what each function decides.

#include "colony_logic.h"

#include <cmath>
#include <cstdio>

#include "config.h"

namespace colony {

const char* stateName(State state) {
  switch (state) {
    case State::COMFORT: return "COMFORT";
    case State::PASSIVE: return "PASSIVE";
    case State::ACTIVE:  return "ACTIVE";
    case State::FAULT:   return "FAULT";
  }
  return "UNKNOWN";
}

bool isOutsideCooler(float indoorC, float outdoorC) {
  return !std::isnan(outdoorC) && outdoorC <= indoorC - OUTSIDE_COOLER_MARGIN_C;
}

State decideState(State current, float indoorC, bool outsideIsCooler) {
  if (std::isnan(indoorC)) {
    return State::FAULT;
  }

  State next = current;
  switch (current) {
    case State::FAULT:
      // instant recovery: re-decide from COMFORT in this same cycle
      next = State::COMFORT;
      [[fallthrough]];
    case State::COMFORT:
      if (indoorC >= COMFORT_EXIT_TEMP_C) {
        if (outsideIsCooler && indoorC < ACTIVE_ENTER_TEMP_C) {
          next = State::PASSIVE;
        } else {
          next = State::ACTIVE;
        }
      }
      break;

    case State::PASSIVE:
      if (indoorC <= COMFORT_RETURN_TEMP_C) {
        next = State::COMFORT;
      } else if (indoorC >= ACTIVE_ENTER_TEMP_C || !outsideIsCooler) {
        next = State::ACTIVE;
      }
      break;

    case State::ACTIVE:
      if (indoorC <= COMFORT_RETURN_TEMP_C) {
        next = State::COMFORT;
      } else if (indoorC <= ACTIVE_EXIT_TEMP_C && outsideIsCooler) {
        next = State::PASSIVE;
      }
      break;
  }
  return next;
}

uint8_t coolerDuty(State state, float indoorC) {
  if (state != State::ACTIVE) {
    return 0;
  }
  float fraction = (indoorC - COOLER_START_TEMP_C) / (COOLER_FULL_TEMP_C - COOLER_START_TEMP_C);
  if (fraction < 0.0f) {
    fraction = 0.0f;
  } else if (fraction > 1.0f) {
    fraction = 1.0f;
  }
  // truncation (not rounding), exactly as v1's float-to-int assignment
  return static_cast<uint8_t>(fraction * 255.0f);
}

bool ventsOpen(State state, bool outsideIsCooler, float outdoorC) {
  switch (state) {
    case State::COMFORT:
      return false;
    case State::PASSIVE:
      return true;
    case State::ACTIVE:
      return outsideIsCooler;
    case State::FAULT:
      return !std::isnan(outdoorC)
             && outdoorC >= FAULT_VENT_MIN_OUTDOOR_C
             && outdoorC <= FAULT_VENT_MAX_OUTDOOR_C;
  }
  return false;
}

bool updateHeatAlarm(bool alarmOn, float indoorC) {
  if (indoorC >= ALARM_TEMP_C) {
    return true;
  }
  if (indoorC <= ALARM_CLEAR_TEMP_C) {
    return false;
  }
  return alarmOn;  // between the thresholds, or NaN: keep the current value
}

uint32_t pulseWidthToDuty(uint32_t pulseWidthUs) {
  return pulseWidthUs * (1UL << SERVO_PWM_RESOLUTION_BITS) / SERVO_PERIOD_US;
}

void formatUptime(uint32_t seconds, char* out, size_t size) {
  const uint32_t minutes = seconds / 60;
  const uint32_t hours = minutes / 60;
  const uint32_t days = hours / 24;
  if (days == 0) {
    snprintf(out, size, "%luh%02lum", static_cast<unsigned long>(hours),
             static_cast<unsigned long>(minutes % 60));
  } else {
    snprintf(out, size, "%lud%02luh", static_cast<unsigned long>(days),
             static_cast<unsigned long>(hours % 24));
  }
}

// --- GlitchFilter ---

GlitchFilter::GlitchFilter() : lastGoodC(NAN) {}

float GlitchFilter::filter(float rawC) {
  if (!std::isnan(rawC)) {
    failCount = 0;
    lastGoodC = rawC;
    return rawC;
  }
  if (failCount < FAULT_CONFIRM_READINGS) {
    failCount++;  // saturates at FAULT_CONFIRM_READINGS
  }
  if (failCount < FAULT_CONFIRM_READINGS) {
    return lastGoodC;  // short dropout: hold the last good value
  }
  return NAN;  // confirmed fault
}

// --- CoolerCheck ---

CoolerCheck::CoolerCheck() : startC(NAN) {}

void CoolerCheck::update(uint8_t duty, float indoorC, uint32_t nowMs) {
  const bool atFullDuty = duty >= COOLER_FULL_DUTY;
  if (duty == 0) {
    running = false;
    fullDutyAllWindow = false;
    suspect = false;
    return;
  }
  if (!running) {
    running = true;
    startMs = nowMs;
    startC = indoorC;
    fullDutyAllWindow = atFullDuty;  // a new window starts with this reading
    return;
  }

  fullDutyAllWindow = fullDutyAllWindow && atFullDuty;  // one partial reading spoils the window
  if (nowMs - startMs >= COOLER_CHECK_MS) {  // unsigned: safe across millis() wrap
    float dropC = startC - indoorC;
    // Partial-power equilibrium is healthy; only a maxed-out cooler that still can't pull the room down is suspect.
    suspect = fullDutyAllWindow && dropC <= 0.0f;
    // next window starts at this reading
    startMs = nowMs;
    startC = indoorC;
    fullDutyAllWindow = atFullDuty;
  }
}

// --- EnergyMeters ---

void EnergyMeters::update(uint8_t coolonyDuty, float indoorC, float hoursPerReading) {
  coolonyWh += COOLER_RATED_W * (static_cast<float>(coolonyDuty) / 255.0f) * hoursPerReading;

  // shadow thermostat: plain on/off with the same 1 °C hysteresis as COMFORT
  if (indoorC >= COMFORT_EXIT_TEMP_C) {
    thermostatOn = true;
  } else if (indoorC <= COMFORT_RETURN_TEMP_C) {
    thermostatOn = false;
  }
  if (thermostatOn) {
    thermostatWh += COOLER_RATED_W * hoursPerReading;
  }
}

bool EnergyMeters::hasComparison() const {
  return thermostatWh > 0.0f;
}

float EnergyMeters::percentSaved() const {
  return (thermostatWh - coolonyWh) / thermostatWh * 100.0f;
}

// --- Beeps ---

BeepPattern chooseBeep(State state, bool heatAlarm, bool coolerSuspect) {
  if (state == State::FAULT) {
    return {FAULT_BEEP_PERIOD_MS, FAULT_BEEP_ON_MS};
  }
  if (heatAlarm) {
    return {HEAT_BEEP_PERIOD_MS, HEAT_BEEP_ON_MS};
  }
  if (coolerSuspect) {
    return {COOLER_BEEP_PERIOD_MS, COOLER_BEEP_ON_MS};
  }
  return {0, 0};
}

bool beepOn(BeepPattern pattern, uint32_t nowMs) {
  // period checked first, so % never sees a zero period
  return pattern.periodMs > 0 && (nowMs % pattern.periodMs) < pattern.onMs;
}

bool alarmActive(State state, bool heatAlarm, bool coolerSuspect) {
  return state == State::FAULT || heatAlarm || coolerSuspect;
}

// --- ReplayClock ---

uint8_t ReplayClock::next(const ReplayDay& day, float& indoorC, float& outdoorC) {
  uint8_t hour = readingIndex / day.readingsPerHour;
  if (hour < day.hours) {
    indoorC = day.indoorC[hour];
    outdoorC = day.outdoorC[hour];
    readingIndex++;
  } else {
    finished = true;
    indoorC = day.indoorC[day.hours - 1];
    outdoorC = day.outdoorC[day.hours - 1];
  }
  return hour;
}

// --- Controller ---

Controller::Controller(float hoursPerReading) : hoursPerReading_(hoursPerReading) {}

CycleResult Controller::step(float indoorC, float outdoorC, uint32_t nowMs, bool meterEnergy) {
  CycleResult r;
  r.indoorC = filter_.filter(indoorC);
  r.outdoorC = outdoorC;

  bool outsideIsCooler = isOutsideCooler(r.indoorC, outdoorC);
  state_ = decideState(state_, r.indoorC, outsideIsCooler);
  r.state = state_;
  r.duty = coolerDuty(state_, r.indoorC);
  r.ventsOpen = ventsOpen(state_, outsideIsCooler, outdoorC);

  if (meterEnergy) {
    meters_.update(r.duty, r.indoorC, hoursPerReading_);
  }

  coolerCheck_.update(r.duty, r.indoorC, nowMs);
  r.coolerSuspect = coolerCheck_.suspect;

  heatAlarm_ = updateHeatAlarm(heatAlarm_, r.indoorC);
  r.heatAlarm = heatAlarm_;
  r.alarm = alarmActive(state_, heatAlarm_, r.coolerSuspect);
  return r;
}

}  // namespace colony
