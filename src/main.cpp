// Coolony: termite-mound-inspired greenhouse cooling controller (ESP32)
// Passive vents first, proportional cooler only when needed, MQTT telemetry.
// Simulated in Wokwi. MIT License. https://github.com/Mayorman07/coolony
//
// setup() puts the hardware into a safe state, creates the shared queue and
// mutex, and starts the four caste tasks (see src/tasks/tasks.h). After
// that the Arduino loop task deletes itself: all work happens in the tasks.

#include <Arduino.h>

#include "config.h"
#include "serial_log.h"
#include "shared.h"
#include "tasks/tasks.h"

static bool startTask(TaskFunction_t function, const char* name, uint32_t stackBytes,
                      UBaseType_t priority, BaseType_t core);

void setup() {
  Serial.begin(SERIAL_BAUD);

  // 1. Safe outputs first: cooler off and vents closed, before anything
  //    else can fail and before any task exists.
  colonySetupActuators();
  soldierSetup();  // buzzer attached and silent

  // 2. Strategy switch: read once at boot (flip it, then restart, to change mode)
  pinMode(STRATEGY_SWITCH_PIN, INPUT_PULLUP);
  bool replayMode = digitalRead(STRATEGY_SWITCH_PIN) == LOW;
  logLine(replayMode ? "Mode: REPLAY (24 h hot day)" : "Mode: LIVE (sensor sliders)");

  // 3. Remaining hardware, owned by the task that will use it
  workersSetup();
  colonySetup(replayMode);
  alatesSetup();

  // 4. Shared data, then the tasks. Colony starts first, so it is already
  //    waiting on the queue when Workers sends the first reading.
  if (!sharedInit()) {
    logLine("ERROR: could not create the reading queue or status mutex; outputs stay safe");
    return;  // no tasks: cooler off, vents closed, buzzer silent
  }
  startTask(colonyTask, "Colony", COLONY_STACK_BYTES, COLONY_PRIORITY, COLONY_CORE);
  startTask(workersTask, "Workers", WORKERS_STACK_BYTES, WORKERS_PRIORITY, WORKERS_CORE);
  startTask(soldierTask, "Soldier", SOLDIER_STACK_BYTES, SOLDIER_PRIORITY, SOLDIER_CORE);
  startTask(alatesTask, "Alates", ALATES_STACK_BYTES, ALATES_PRIORITY, ALATES_CORE);
}

void loop() {
  // Everything runs in the caste tasks; free the loop task's stack.
  vTaskDelete(nullptr);
}

static bool startTask(TaskFunction_t function, const char* name, uint32_t stackBytes,
                      UBaseType_t priority, BaseType_t core) {
  // ESP-IDF: the stack depth argument is in bytes (see tasks.h)
  BaseType_t created = xTaskCreatePinnedToCore(function, name, stackBytes, nullptr,
                                               priority, nullptr, core);
  if (created != pdPASS) {
    logLine("ERROR: could not start task %s", name);
    return false;
  }
  return true;
}
