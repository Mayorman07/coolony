// Boot health and the task watchdog.
//
// healthBoot() runs once in setup(): it records why the chip last reset and
// keeps a reboot counter in NVS (non-volatile storage), so an unexpected
// reset is visible on the OLED and in the MQTT telemetry.

#pragma once

#include <Arduino.h>

// Reads the reset reason and updates the persistent reboot counter. The
// counter grows on every boot that was NOT a power-on (watchdog, panic,
// brownout, software reset ...): it counts unexpected restarts since the
// flash was last erased. Call once from setup().
void healthBoot();

// Unexpected reboots so far (see healthBoot).
uint32_t rebootCount();

// Short name of the last reset reason, e.g. "POWERON" or "TASK_WDT".
const char* resetReasonName();

// Seconds since this boot.
uint32_t uptimeSeconds();

// Configures the ESP-IDF Task Watchdog Timer: WDT_TIMEOUT_MS, panic (and so
// reset) on timeout. Tasks subscribe themselves with esp_task_wdt_add().
// Returns false if the watchdog could not be configured.
bool watchdogInit();
