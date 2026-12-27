// Coolony configuration: every pin, threshold, timing and network constant.
//
// This header is deliberately free of Arduino and FreeRTOS includes, so the
// pure control logic and the native unit tests can use the same values as
// the firmware. Change a number here and both the firmware and the tests
// follow.

#pragma once

#include <stddef.h>
#include <stdint.h>

// --- Serial ---
constexpr uint32_t SERIAL_BAUD = 115200;

// --- Timing ---
constexpr uint32_t SENSOR_INTERVAL_MS = 2000;  // one sense/decide/act cycle

// --- Pins ---
constexpr uint8_t INDOOR_DHT_PIN      = 15;
constexpr uint8_t OUTDOOR_DHT_PIN     = 4;
constexpr uint8_t COOLER_PIN          = 27;
constexpr uint8_t INLET_SERVO_PIN     = 13;
constexpr uint8_t CHIMNEY_SERVO_PIN   = 26;
constexpr uint8_t BUZZER_PIN          = 25;
constexpr uint8_t STRATEGY_SWITCH_PIN = 18;  // LOW = REPLAY, HIGH = LIVE (internal pull-up)

// --- PWM / LEDC ---
// LEDC channels share timers in pairs (0+1, 2+3, ...) and a timer runs at
// one frequency, so the 5 kHz cooler sits alone on channel 0 and the two
// 50 Hz servos share channels 2+3.
constexpr uint8_t  COOLER_LEDC_CHANNEL        = 0;
constexpr uint8_t  INLET_LEDC_CHANNEL         = 2;
constexpr uint8_t  CHIMNEY_LEDC_CHANNEL       = 3;
constexpr uint32_t COOLER_PWM_FREQ_HZ         = 5000;
constexpr uint8_t  COOLER_PWM_RESOLUTION_BITS = 8;
constexpr uint32_t SERVO_PWM_FREQ_HZ          = 50;
constexpr uint8_t  SERVO_PWM_RESOLUTION_BITS  = 14;
constexpr uint32_t SERVO_PERIOD_US            = 20000;
constexpr uint32_t VENT_CLOSED_PULSE_US       = 500;   // 0°
constexpr uint32_t VENT_OPEN_PULSE_US         = 1500;  // ~90°

// --- Buzzer and alarm beep patterns ---
constexpr uint8_t  BUZZER_LEDC_CHANNEL        = 4;
constexpr uint32_t BUZZER_FREQ_HZ             = 2000;
constexpr uint8_t  BUZZER_PWM_RESOLUTION_BITS = 8;
constexpr uint8_t  BUZZER_ON_DUTY             = 128;
constexpr uint32_t FAULT_BEEP_PERIOD_MS       = 400;   // high priority: fast
constexpr uint32_t FAULT_BEEP_ON_MS           = 200;
constexpr uint32_t HEAT_BEEP_PERIOD_MS        = 1000;  // medium priority
constexpr uint32_t HEAT_BEEP_ON_MS            = 150;
constexpr uint32_t COOLER_BEEP_PERIOD_MS      = 3000;  // low priority: slow reminder
constexpr uint32_t COOLER_BEEP_ON_MS          = 150;

// --- Display (SSD1306, I2C) ---
constexpr uint8_t OLED_WIDTH_PX    = 128;
constexpr uint8_t OLED_HEIGHT_PX   = 64;
constexpr uint8_t OLED_I2C_ADDRESS = 0x3C;

// --- Temperature thresholds (°C) ---
// Each pair is 1 °C apart (hysteresis) so the state does not chatter.
constexpr float COMFORT_EXIT_TEMP_C     = 27.0f;  // leave COMFORT at or above
constexpr float COMFORT_RETURN_TEMP_C   = 26.0f;  // return to COMFORT at or below
constexpr float ACTIVE_ENTER_TEMP_C     = 29.0f;  // enter ACTIVE at or above
constexpr float ACTIVE_EXIT_TEMP_C      = 28.0f;  // hand back to PASSIVE at or below
constexpr float OUTSIDE_COOLER_MARGIN_C = 1.0f;   // outside must be this much cooler
constexpr float COOLER_START_TEMP_C     = 26.0f;  // proportional cooler: 0 % here
constexpr float COOLER_FULL_TEMP_C      = 32.0f;  // ... and 100 % here
constexpr float ALARM_TEMP_C            = 32.0f;  // heat alarm on
constexpr float ALARM_CLEAR_TEMP_C      = 31.0f;  // heat alarm off

// --- Fault handling ---
constexpr uint8_t  FAULT_CONFIRM_READINGS   = 3;      // bad readings in a row before FAULT
constexpr float    FAULT_VENT_MIN_OUTDOOR_C = 10.0f;  // FAULT: vents open only if outdoor
constexpr float    FAULT_VENT_MAX_OUTDOOR_C = 30.0f;  // is valid and within this range
constexpr uint32_t COOLER_CHECK_MS          = 30000;  // simulated; a real greenhouse would use ~30 min
constexpr float    COOLER_MIN_DROP_C        = 0.5f;   // expected drop within COOLER_CHECK_MS

// --- Weather replay (synthetic hot summer day, hourly) ---
constexpr uint8_t REPLAY_HOURS             = 24;
constexpr uint8_t REPLAY_READINGS_PER_HOUR = 6;
constexpr float REPLAY_OUTDOOR_C[REPLAY_HOURS] = {
  18.0f, 17.5f, 17.0f, 16.5f, 16.0f, 16.0f, 17.0f, 19.0f, 21.0f, 23.5f, 26.0f, 28.0f,
  30.0f, 31.0f, 32.0f, 32.0f, 31.0f, 29.0f, 27.0f, 25.0f, 23.0f, 21.0f, 20.0f, 19.0f
};
constexpr float REPLAY_INDOOR_C[REPLAY_HOURS] = {
  21.0f, 20.5f, 20.0f, 19.5f, 19.0f, 19.0f, 20.0f, 22.5f, 25.0f, 27.5f, 29.5f, 31.0f,
  32.5f, 33.5f, 34.0f, 33.5f, 32.5f, 30.5f, 28.5f, 27.0f, 25.5f, 24.0f, 23.0f, 22.0f
};

// --- Energy model (assumptions) ---
constexpr float COOLER_RATED_W           = 1000.0f;  // assumed cooler power at 100 %
// Computed in double and rounded to float once, exactly as v1 did.
constexpr float REPLAY_HOURS_PER_READING =
    static_cast<float>(1.0 / REPLAY_READINGS_PER_HOUR);   // 10 simulated minutes
constexpr float LIVE_HOURS_PER_READING =
    static_cast<float>(SENSOR_INTERVAL_MS / 3600000.0);   // 2 s expressed in hours

// --- FreeRTOS tasks: timing and shared data ---
// (priorities, stack sizes and cores live in src/tasks/tasks.h)
constexpr uint32_t DHT_READ_SPACING_MS     = 250;   // gap between the outdoor and indoor DHT22 reads;
                                                    // a starting value, to be confirmed in Wokwi
constexpr uint8_t  READING_QUEUE_LENGTH    = 4;     // Workers -> Colony; 4 readings = 8 s of slack
constexpr uint32_t READING_TIMEOUT_MS      = 5000;  // Colony gives up waiting for a reading after this
constexpr uint32_t STATUS_MUTEX_TIMEOUT_MS = 50;    // the mutex is only held for a struct copy
constexpr uint32_t SOLDIER_PERIOD_MS       = 10;    // buzzer pattern resolution
constexpr uint32_t ALATES_PERIOD_MS        = 100;   // network housekeeping (mqtt.loop) rate
constexpr size_t   LOG_LINE_MAX            = 256;   // longest serial line, including CRLF

// --- Soldier: watchdog and health ---
constexpr uint32_t WDT_TIMEOUT_MS           = 8000;   // > READING_TIMEOUT_MS + one cycle's work
constexpr uint32_t HEALTH_CHECK_MS          = 1000;   // how often Soldier checks heartbeats
constexpr uint32_t HEARTBEAT_STALE_MS       = 6000;   // warn before the watchdog fires (8 s)
constexpr uint32_t STACK_REPORT_INTERVAL_MS = 30000;  // log stack high-water marks this often
constexpr uint32_t STACK_WARN_BYTES         = 512;    // warn if a task has less stack left

// --- Watchdog test hook ---
// Set to 1 to prove the watchdog works (e.g. in Wokwi): after
// SIMULATE_HANG_AFTER_CYCLES cycles, Colony blocks forever without feeding
// the task watchdog. Soldier reports the stale heartbeat, then the watchdog
// resets the chip after WDT_TIMEOUT_MS; it boots with cooler off and vents
// closed, and the OLED shows "Reboots: 1". Note that the cooler and vents
// hold their last setting during those 8 s.
// MUST stay 0 in committed code: CI fails the build otherwise.
#define SIMULATE_HANG 0
constexpr uint32_t SIMULATE_HANG_AFTER_CYCLES = 10;

// --- Network ---
// Wokwi's guest network has no password; this is not a secret.
constexpr const char* WIFI_SSID                = "Wokwi-GUEST";
constexpr const char* WIFI_PASSWORD            = "";
constexpr uint8_t     WIFI_CHANNEL             = 6;
constexpr uint32_t    WIFI_CONNECT_TIMEOUT_MS  = 10000;
constexpr uint32_t    WIFI_CONNECT_POLL_MS     = 250;
constexpr const char* MQTT_BROKER              = "broker.hivemq.com";
constexpr uint16_t    MQTT_PORT                = 1883;
constexpr const char* MQTT_CLIENT_ID           = "coolony-x7k2qp";
constexpr const char* MQTT_TOPIC               = "coolony/x7k2qp/status";
constexpr uint32_t    MQTT_PUBLISH_INTERVAL_MS = 10000;
constexpr uint32_t    MQTT_RETRY_INTERVAL_MS   = 5000;   // first reconnect delay ...
constexpr uint32_t    MQTT_RETRY_MAX_MS        = 60000;  // ... doubling up to this (backoff)
constexpr uint16_t    MQTT_KEEPALIVE_S         = 60;  // slack for slow simulation and slow networks
constexpr uint16_t    MQTT_SOCKET_TIMEOUT_S    = 3;   // caps how long a connect attempt can block
constexpr size_t      MQTT_PAYLOAD_SIZE        = 384;  // JSON text; about 210 bytes at worst today
constexpr uint16_t    MQTT_BUFFER_SIZE         = 512;  // PubSubClient packet buffer (default 256):
                                                       // header + topic + payload must fit
