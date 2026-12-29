// Alates: the winged termites that fly out with the news. Owns every bit of
// Wi-Fi and MQTT work: joining Wi-Fi, connecting and reconnecting to the
// broker with backoff, and publishing the latest ColonyStatus every
// MQTT_PUBLISH_INTERVAL_MS.
//
// Nothing here can stall cooling: this task runs on core 0 at the lowest of
// our priorities, and only reads a copy of Colony's snapshot. A broker that
// takes the full socket timeout to answer blocks this task and nothing else.

#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>

#include "colony_logic.h"
#include "config.h"
#include "health.h"
#include "serial_log.h"
#include "shared.h"
#include "tasks/tasks.h"

static WiFiClient wifiClient;
static PubSubClient mqttClient(wifiClient);

static void publishStatus(const ColonyStatus& status);

void alatesSetup() {
  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setKeepAlive(MQTT_KEEPALIVE_S);
  mqttClient.setSocketTimeout(MQTT_SOCKET_TIMEOUT_S);
  if (!mqttClient.setBufferSize(MQTT_BUFFER_SIZE)) {
    logLine("WARNING: MQTT buffer of %u bytes could not be allocated", MQTT_BUFFER_SIZE);
  }
}

void alatesTask(void* /*parameter*/) {
  logLine("Connecting to Wi-Fi");
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD, WIFI_CHANNEL);  // returns at once; joins in the background
  const uint32_t wifiStartMs = millis();
  bool wifiReported = false;

  bool everConnected = false;
  bool attemptedOnce = false;
  uint32_t retryDelayMs = MQTT_RETRY_INTERVAL_MS;
  uint32_t lastAttemptMs = 0;
  uint32_t lastPublishMs = 0;

  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    uint32_t nowMs = millis();
    bool wifiUp = WiFi.status() == WL_CONNECTED;

    // report the Wi-Fi outcome once, like v1 did after its boot wait
    if (!wifiReported) {
      if (wifiUp) {
        logLine("Wi-Fi connected, IP: %s", WiFi.localIP().toString().c_str());
        wifiReported = true;
      } else if (nowMs - wifiStartMs >= WIFI_CONNECT_TIMEOUT_MS) {
        logLine("WARNING: no Wi-Fi, running offline");
        wifiReported = true;
      }
    }

    // (re)connect to the broker: first try as soon as Wi-Fi is up, then
    // back off 5 s, 10 s, 20 s ... up to MQTT_RETRY_MAX_MS
    if (wifiUp && !mqttClient.connected()
        && (!attemptedOnce || nowMs - lastAttemptMs >= retryDelayMs)) {
      attemptedOnce = true;
      if (mqttClient.connect(MQTT_CLIENT_ID)) {  // may block up to the socket timeout
        logLine(everConnected ? "MQTT reconnected" : "MQTT connected");
        everConnected = true;
        retryDelayMs = MQTT_RETRY_INTERVAL_MS;
      } else {
        logLine("MQTT %s failed, state: %d, next try in %lu s",
                everConnected ? "reconnect" : "connect", mqttClient.state(),
                static_cast<unsigned long>(retryDelayMs / 1000));
        retryDelayMs = retryDelayMs * 2 > MQTT_RETRY_MAX_MS ? MQTT_RETRY_MAX_MS : retryDelayMs * 2;
      }
      lastAttemptMs = millis();  // measured from the end of the attempt
      // a blocking connect may have overrun our period: restart the
      // schedule instead of running several catch-up iterations
      lastWake = xTaskGetTickCount();
    }

    mqttClient.loop();  // keep-alive and incoming packets
    g_mqttConnected = mqttClient.connected();

    // publish the latest snapshot every MQTT_PUBLISH_INTERVAL_MS
    if (mqttClient.connected() && millis() - lastPublishMs >= MQTT_PUBLISH_INTERVAL_MS) {
      ColonyStatus status;
      if (statusRead(status) && status.cycle > 0) {  // nothing to say before Colony's first cycle
        lastPublishMs = millis();
        publishStatus(status);  // JSON and network work on our private copy, outside the mutex
      }
    }

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(ALATES_PERIOD_MS));
  }
}

static void publishStatus(const ColonyStatus& status) {
  JsonDocument doc;
  doc["state"] = colony::stateName(status.state);
  doc["indoor"] = status.indoorC;  // NaN is serialised as null, not as invalid "nan"
  doc["outdoor"] = status.outdoorC;
  doc["duty"] = status.duty;
  doc["vents"] = status.ventsOpen;
  doc["alarm"] = status.alarm;
  doc["energyWh"] = status.energyWh;
  doc["thermoWh"] = status.thermoWh;
  doc["uptimeS"] = uptimeSeconds();
  doc["reboots"] = rebootCount();
  doc["resetReason"] = resetReasonName();

  // serializeJson() silently truncates, so check the size first
  char payload[MQTT_PAYLOAD_SIZE];
  size_t needed = measureJson(doc);
  if (needed >= sizeof(payload)) {
    logLine("MQTT payload of %u bytes does not fit the %u-byte buffer",
            static_cast<unsigned>(needed), static_cast<unsigned>(sizeof(payload)));
    return;
  }
  serializeJson(doc, payload, sizeof(payload));

  if (!mqttClient.publish(MQTT_TOPIC, payload)) {
    logLine("MQTT publish failed");
  }
}
