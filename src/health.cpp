#include "health.h"

#include <Preferences.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>

#include "config.h"
#include "serial_log.h"

static const char* NVS_NAMESPACE = "coolony";
static const char* NVS_KEY_REBOOTS = "reboots";

// Written once in healthBoot() (before any task starts), read-only afterwards.
static uint32_t s_rebootCount = 0;
static esp_reset_reason_t s_resetReason = ESP_RST_UNKNOWN;

static const char* reasonName(esp_reset_reason_t reason) {
  switch (reason) {
    case ESP_RST_POWERON:    return "POWERON";
    case ESP_RST_EXT:        return "EXT";
    case ESP_RST_SW:         return "SW";
    case ESP_RST_PANIC:      return "PANIC";
    case ESP_RST_INT_WDT:    return "INT_WDT";
    case ESP_RST_TASK_WDT:   return "TASK_WDT";
    case ESP_RST_WDT:        return "WDT";
    case ESP_RST_DEEPSLEEP:  return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:   return "BROWNOUT";
    case ESP_RST_SDIO:       return "SDIO";
    case ESP_RST_USB:        return "USB";
    case ESP_RST_JTAG:       return "JTAG";
    case ESP_RST_EFUSE:      return "EFUSE";
    case ESP_RST_PWR_GLITCH: return "PWR_GLITCH";
    case ESP_RST_CPU_LOCKUP: return "CPU_LOCKUP";
    case ESP_RST_UNKNOWN:
    default:                 return "UNKNOWN";
  }
}

void healthBoot() {
  s_resetReason = esp_reset_reason();

  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, false)) {
    logLine("WARNING: NVS not available, reboot counter not kept");
  } else {
    s_rebootCount = prefs.getUInt(NVS_KEY_REBOOTS, 0);
    if (s_resetReason != ESP_RST_POWERON) {
      s_rebootCount++;
      prefs.putUInt(NVS_KEY_REBOOTS, s_rebootCount);  // one flash write per unexpected reset
    }
    prefs.end();
  }

  logLine("Boot: reset reason %s, reboots %lu", reasonName(s_resetReason),
          static_cast<unsigned long>(s_rebootCount));
}

uint32_t rebootCount() {
  return s_rebootCount;
}

const char* resetReasonName() {
  return reasonName(s_resetReason);
}

uint32_t uptimeSeconds() {
  // esp_timer counts microseconds since boot in 64 bits: no 49-day wrap
  return static_cast<uint32_t>(esp_timer_get_time() / 1000000LL);
}

bool watchdogInit() {
  // The Arduino-ESP32 core already starts the task watchdog at boot (5 s,
  // panic on timeout, watching core 0's idle task). Reconfigure it to our
  // timeout and keep watching that idle task, so nothing the core relied on
  // is switched off. If it was not started, start it ourselves.
  esp_task_wdt_config_t config = {};
  config.timeout_ms = WDT_TIMEOUT_MS;
  config.idle_core_mask = 1 << 0;  // core 0's idle task, as the core configures it
  config.trigger_panic = true;     // panic -> reset; setup() then restores the safe state

  esp_err_t result = esp_task_wdt_reconfigure(&config);
  if (result == ESP_ERR_INVALID_STATE) {
    result = esp_task_wdt_init(&config);
  }
  if (result != ESP_OK) {
    logLine("ERROR: task watchdog setup failed (%s)", esp_err_to_name(result));
    return false;
  }
  logLine("Task watchdog: %lu ms, reset on timeout", static_cast<unsigned long>(WDT_TIMEOUT_MS));
  return true;
}
