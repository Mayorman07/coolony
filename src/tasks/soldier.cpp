// Soldier: guards the colony.
//  - Plays the alarm beep pattern for the most urgent active alarm.
//  - Watches the Workers and Colony heartbeats and warns when one stops,
//    a couple of seconds before the task watchdog resets the chip, so the
//    log says which task hung.
//  - Logs every task's stack high-water mark and the minimum free heap.
// This task owns the buzzer.

#include <esp_system.h>

#include "colony_logic.h"
#include "config.h"
#include "serial_log.h"
#include "shared.h"
#include "tasks/tasks.h"

// One watched heartbeat counter.
struct Heartbeat {
  const char* name;
  std::atomic<uint32_t>* counter;
  uint32_t lastValue;
  uint32_t lastChangeMs;
  bool stale;
};

static void checkHeartbeat(Heartbeat& beat, uint32_t nowMs);
static void reportStacks();

void soldierSetup() {
  bool buzzerAttached = ledcAttachChannel(BUZZER_PIN, BUZZER_FREQ_HZ,
                                          BUZZER_PWM_RESOLUTION_BITS, BUZZER_LEDC_CHANNEL);
  if (!buzzerAttached) {
    logLine("ERROR: Buzzer failure at GPIO %u", BUZZER_PIN);
  }
  ledcWrite(BUZZER_PIN, 0);
}

void soldierTask(void* /*parameter*/) {
  ColonyStatus status = {};  // silent until Colony's first snapshot
  status.state = colony::State::COMFORT;
  bool buzzerOn = false;

  uint32_t startMs = millis();
  Heartbeat beats[] = {
    {"Workers", &g_workersHeartbeat, g_workersHeartbeat.load(), startMs, false},
    {"Colony", &g_colonyHeartbeat, g_colonyHeartbeat.load(), startMs, false},
  };
  uint32_t lastHealthMs = startMs;
  uint32_t lastStackReportMs = startMs;

  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    uint32_t nowMs = millis();

    // --- alarm pattern (every tick) ---
    // If the mutex is momentarily busy, keep the previous snapshot: the
    // pattern stays correct to within one 10 ms tick.
    statusRead(status);

    // the most urgent alarm wins: FAULT > heat > cooler check
    colony::BeepPattern pattern = colony::chooseBeep(status.state, status.heatAlarm,
                                                     status.coolerSuspect);
    bool on = colony::beepOn(pattern, nowMs);
    if (on != buzzerOn) {  // only touch the LEDC peripheral on a change
      ledcWrite(BUZZER_PIN, on ? BUZZER_ON_DUTY : 0);
      buzzerOn = on;
    }

    // --- heartbeats (every HEALTH_CHECK_MS) ---
    if (nowMs - lastHealthMs >= HEALTH_CHECK_MS) {
      lastHealthMs = nowMs;
      for (Heartbeat& beat : beats) {
        checkHeartbeat(beat, nowMs);
      }
    }

    // --- stack and heap report (every STACK_REPORT_INTERVAL_MS) ---
    if (nowMs - lastStackReportMs >= STACK_REPORT_INTERVAL_MS) {
      lastStackReportMs = nowMs;
      reportStacks();
    }

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SOLDIER_PERIOD_MS));
  }
}

static void checkHeartbeat(Heartbeat& beat, uint32_t nowMs) {
  uint32_t value = beat.counter->load();
  if (value != beat.lastValue) {
    if (beat.stale) {
      logLine("Soldier: %s heartbeat back", beat.name);
    }
    beat.lastValue = value;
    beat.lastChangeMs = nowMs;
    beat.stale = false;
  } else if (!beat.stale && nowMs - beat.lastChangeMs >= HEARTBEAT_STALE_MS) {
    // warn once per episode; the watchdog resets the chip at WDT_TIMEOUT_MS
    logLine("WARNING: Soldier: %s heartbeat stale for %lu ms", beat.name,
            static_cast<unsigned long>(nowMs - beat.lastChangeMs));
    beat.stale = true;
  }
}

static void reportStacks() {
  struct Entry {
    const char* name;
    TaskHandle_t handle;
  };
  const Entry tasks[] = {
    {"Workers", g_workersTaskHandle},
    {"Colony", g_colonyTaskHandle},
    {"Soldier", xTaskGetCurrentTaskHandle()},
    {"Alates", g_alatesTaskHandle},
  };

  // uxTaskGetStackHighWaterMark(): the least free stack the task has ever
  // had, in bytes on ESP-IDF. A task that failed to start reports 0.
  uint32_t freeBytes[4] = {};
  for (size_t i = 0; i < 4; i++) {
    freeBytes[i] = tasks[i].handle == nullptr ? 0 : uxTaskGetStackHighWaterMark(tasks[i].handle);
  }

  logLine("Soldier: stack free (bytes) Workers %lu, Colony %lu, Soldier %lu, Alates %lu"
          " | min free heap %lu",
          static_cast<unsigned long>(freeBytes[0]), static_cast<unsigned long>(freeBytes[1]),
          static_cast<unsigned long>(freeBytes[2]), static_cast<unsigned long>(freeBytes[3]),
          static_cast<unsigned long>(esp_get_minimum_free_heap_size()));

  for (size_t i = 0; i < 4; i++) {
    if (freeBytes[i] < STACK_WARN_BYTES) {
      logLine("WARNING: Soldier: %s has only %lu bytes of stack left", tasks[i].name,
              static_cast<unsigned long>(freeBytes[i]));
    }
  }
}
