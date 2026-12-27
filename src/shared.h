// Data shared between the caste tasks, and the only ways to reach it.
//
//   Workers --(queue of SensorReading)--> Colony
//   Colony  --(ColonyStatus snapshot, mutex)--> Soldier, Alates
//
// Queue for the readings: every reading must be consumed exactly once and in
// order (each one is a replay step and an energy-meter slice), which is
// exactly what a FIFO queue gives.
//
// Mutex-protected snapshot for the status: several readers want the
// *latest* value at their own pace (Soldier every 10 ms, Alates every 10 s);
// none of them should consume it. Readers copy the struct out under the
// mutex and do all slow work (buzzer, JSON, network) on their private copy.

#pragma once

#include <Arduino.h>

#include <atomic>

#include "colony_logic.h"

// One pair of DHT22 readings from the Workers task. NaN = failed reading.
struct SensorReading {
  float outdoorC;
  float outdoorRH;
  float indoorC;
  float indoorRH;
  uint32_t outdoorMs;  // millis() when each sensor was read
  uint32_t indoorMs;
  uint32_t sequence;   // increments by one per reading; a gap means a dropped reading
};

// What Colony decided in its latest cycle.
struct ColonyStatus {
  uint32_t cycle;      // 0 until Colony has completed its first cycle
  uint32_t updatedMs;  // millis() at the end of that cycle
  colony::State state;
  float indoorC;       // after the glitch filter (NaN in FAULT)
  float outdoorC;
  uint8_t duty;
  bool ventsOpen;
  bool heatAlarm;
  bool coolerSuspect;
  bool alarm;
  float energyWh;
  float thermoWh;
  bool replayFinished;
};

// Workers -> Colony. Created by sharedInit().
extern QueueHandle_t g_readingQueue;

// Set by Alates, shown by Colony on the serial status line.
extern std::atomic<bool> g_mqttConnected;

// Readings Workers could not queue because the queue was full.
extern std::atomic<uint32_t> g_droppedReadings;

// Heartbeats: each critical task increments its counter once per loop.
// Soldier warns when one stops moving (before the watchdog resets the chip).
extern std::atomic<uint32_t> g_workersHeartbeat;
extern std::atomic<uint32_t> g_colonyHeartbeat;

// Creates the queue and the mutex. Call once from setup(), before any task
// starts. Returns false if FreeRTOS could not allocate them.
bool sharedInit();

// Replaces the snapshot (Colony only). Returns false if the mutex could not
// be taken within STATUS_MUTEX_TIMEOUT_MS; the snapshot is then unchanged.
bool statusWrite(const ColonyStatus& status);

// Copies the latest snapshot into `out`. Returns false (and leaves `out`
// untouched) if the mutex could not be taken within STATUS_MUTEX_TIMEOUT_MS.
bool statusRead(ColonyStatus& out);
