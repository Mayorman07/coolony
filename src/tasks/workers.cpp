// Workers: read both DHT22 sensors every SENSOR_INTERVAL_MS and queue the
// result for Colony. This task owns the two DHT objects; nothing else
// touches the sensors.

#include <DHT.h>
#include <esp_task_wdt.h>

#include "config.h"
#include "serial_log.h"
#include "shared.h"
#include "tasks/tasks.h"

static DHT indoorSensor(INDOOR_DHT_PIN, DHT22);
static DHT outdoorSensor(OUTDOOR_DHT_PIN, DHT22);

void workersSetup() {
  indoorSensor.begin();
  outdoorSensor.begin();
}

void workersTask(void* /*parameter*/) {
  esp_task_wdt_add(nullptr);  // a hung Workers task resets the chip (tasks.h)

  uint32_t sequence = 0;
  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    SensorReading reading;

    // Outdoor first: in v1, reading it straight after the indoor DHT failed
    // every time with Wi-Fi on. The two reads are now also spaced apart.
    //
    // readTemperature(false, true) forces a fresh read. Without "force", the
    // DHT library returns its cached result if less than 2000 ms (by
    // millis()) have passed, and tick jitter could make a 2 s period look
    // like 1999 ms. readHumidity() then reuses that same fresh read.
    reading.outdoorC = outdoorSensor.readTemperature(false, true);
    reading.outdoorRH = outdoorSensor.readHumidity();
    reading.outdoorMs = millis();

    vTaskDelay(pdMS_TO_TICKS(DHT_READ_SPACING_MS));

    reading.indoorC = indoorSensor.readTemperature(false, true);
    reading.indoorRH = indoorSensor.readHumidity();
    reading.indoorMs = millis();
    reading.sequence = ++sequence;

    // Never block here: if Colony has fallen 4 readings behind, drop this
    // one and say so, rather than delaying the next sensor read.
    if (xQueueSend(g_readingQueue, &reading, 0) != pdTRUE) {
      uint32_t dropped = ++g_droppedReadings;
      logLine("WARNING: reading queue full, reading %lu dropped (%lu total)",
              static_cast<unsigned long>(reading.sequence), static_cast<unsigned long>(dropped));
    }

    // alive: feed the watchdog and bump the heartbeat Soldier watches
    esp_task_wdt_reset();
    g_workersHeartbeat++;

    // Fixed rate: the next read starts SENSOR_INTERVAL_MS after the last
    // one started, however long this iteration took.
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SENSOR_INTERVAL_MS));
  }
}
