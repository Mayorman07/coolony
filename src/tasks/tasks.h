// The four caste tasks: who they are, where they run and why.
//
//   Workers  sense:        read both DHT22s, queue a SensorReading
//   Colony   decides:      replay/live input, decide + act, OLED, energy
//   Soldier  guards:       alarm buzzer patterns (and health checks)
//   Alates   fly out:      Wi-Fi + MQTT, never in the way of cooling
//
// Context: the ESP32 has two cores. Core 0 also runs the Wi-Fi driver
// (priority 23) and the lwIP TCP/IP task (priority 18); the Arduino loop
// task (priority 1) runs on core 1 and is deleted once setup() has started
// our tasks. All our priorities are far below the Wi-Fi stack, so network
// traffic is never starved, and Wi-Fi bursts only add a few ms of jitter.
//
// STACK SIZES ARE IN BYTES. ESP-IDF's xTaskCreatePinnedToCore() takes the
// stack depth in bytes, unlike vanilla FreeRTOS, which counts words.
// uxTaskGetStackHighWaterMark() likewise returns bytes on ESP-IDF.

#pragma once

#include <Arduino.h>

// --- Workers: reads the sensors -------------------------------------------
// Core 1: away from the Wi-Fi driver on core 0. The DHT22 protocol is
// bit-banged with microsecond timing; Wi-Fi interrupts on the same core were
// the likely cause of v1's failed outdoor reads.
// Priority 3: the highest task on core 1, so Colony's display refresh can
// never delay a sensor read.
// Stack 3072: DHT library calls plus one queue send; no float formatting.
constexpr uint32_t    WORKERS_STACK_BYTES = 3072;
constexpr UBaseType_t WORKERS_PRIORITY    = 3;
constexpr BaseType_t  WORKERS_CORE        = 1;

// --- Colony: decides and acts ---------------------------------------------
// Core 1, priority 2: below Workers (it only runs once a reading is queued),
// above the idle task. It is woken by the queue, so its rate is set by
// Workers' fixed 2 s period.
// Stack 6144: float formatting for the status line (Print), the Adafruit GFX
// text renderer and a 256-byte line buffer. Generous on purpose until the
// high-water mark has been measured in Wokwi.
constexpr uint32_t    COLONY_STACK_BYTES = 6144;
constexpr UBaseType_t COLONY_PRIORITY    = 2;
constexpr BaseType_t  COLONY_CORE        = 1;

// --- Watchdog subscriptions ------------------------------------------------
// Workers and Colony subscribe to the Task Watchdog Timer and feed it once
// per loop: if either hangs for WDT_TIMEOUT_MS, the chip resets into the
// safe state. Soldier and Alates are not subscribed: a hung Soldier loses
// the buzzer and a hung Alates loses telemetry, but neither stops cooling,
// and resetting the controller for them would interrupt cooling instead.

// --- Soldier: alarms and health -------------------------------------------
// Core 0, on purpose: its 10 ms tick would otherwise preempt Workers in the
// middle of a timing-critical DHT22 read on core 1. On core 0 it can never
// interrupt a sensor read.
// Priority 4: above Alates (1), so a slow network connect on core 0 never
// delays the alarm pattern. Its work per tick is a struct copy and at most
// one LEDC write, so it costs core 0 almost nothing.
// Stack 3072: small loop plus short log lines.
constexpr uint32_t    SOLDIER_STACK_BYTES = 3072;
constexpr UBaseType_t SOLDIER_PRIORITY    = 4;
constexpr BaseType_t  SOLDIER_CORE        = 0;

// --- Alates: Wi-Fi and MQTT -----------------------------------------------
// Core 0, next to the Wi-Fi driver it talks to, and away from the control
// tasks on core 1: a connect that blocks for the full socket timeout (3 s)
// stalls only this task.
// Priority 1: the lowest of our tasks; telemetry can always wait.
// Stack 8192: WiFiClient/lwIP socket calls, PubSubClient and an ArduinoJson
// document plus the serialised payload.
constexpr uint32_t    ALATES_STACK_BYTES = 8192;
constexpr UBaseType_t ALATES_PRIORITY    = 1;
constexpr BaseType_t  ALATES_CORE        = 0;

// Task handles, set in setup() when each task is created. Soldier uses them
// to read stack high-water marks. nullptr if the task failed to start.
extern TaskHandle_t g_workersTaskHandle;
extern TaskHandle_t g_colonyTaskHandle;
extern TaskHandle_t g_soldierTaskHandle;
extern TaskHandle_t g_alatesTaskHandle;

// Each task module offers a setup function, called from setup() before any
// task starts, and the task function itself.
void workersSetup();
void workersTask(void* parameter);

void colonySetupActuators();          // cooler off, vents closed: first thing at boot
void colonySetup(bool replayMode);    // OLED and controller mode
void colonyTask(void* parameter);

void soldierSetup();                  // buzzer attached and silent
void soldierTask(void* parameter);

void alatesSetup();                   // MQTT client configuration
void alatesTask(void* parameter);
