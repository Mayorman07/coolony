// Coolony: termite-mound-inspired greenhouse cooling controller (ESP32)
// Passive vents first, proportional cooler only when needed, MQTT telemetry.
// Simulated in Wokwi. MIT License. https://github.com/Mayorman07/coolony

#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <DHT.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#include "colony_logic.h"
#include "config.h"

// --- Runtime state (changes while running) ---
// Every control decision lives in lib/colony_logic; this file only moves
// values between the hardware and that logic.
const colony::ReplayDay replayDay = {REPLAY_INDOOR_C, REPLAY_OUTDOOR_C,
                                     REPLAY_HOURS, REPLAY_READINGS_PER_HOUR};
colony::Controller  controller(LIVE_HOURS_PER_READING);  // rebuilt in setup() for the chosen mode
colony::ReplayClock replayClock;
colony::CycleResult lastCycle = {};  // state, alarms and outputs of the latest cycle
bool          replayMode       = false;
bool          summaryPrinted   = false;
unsigned long lastSensorReadMs = 0;
unsigned long lastPublishMs    = 0;
unsigned long lastMqttRetryMs  = 0;

// --- Hardware objects ---
DHT indoorSensor(INDOOR_DHT_PIN, DHT22);
DHT outdoorSensor(OUTDOOR_DHT_PIN, DHT22);
Adafruit_SSD1306 display(OLED_WIDTH_PX, OLED_HEIGHT_PX, &Wire, -1);
WiFiClient wifiClient;
PubSubClient mqttClient(wifiClient);

// --- Function prototypes ---
// PlatformIO compiles plain C++, so functions used before their definition
// need a declaration (the Arduino IDE used to generate these automatically).
void printReading(const char* label, float temperature, float humidity);
void printSummary(const colony::EnergyMeters& energy);
void drawStatus(const colony::CycleResult& cycle);
void drawSummary(const colony::EnergyMeters& energy);
void drawTemperatureLine(const char* label, uint8_t y, float tempC);

void setup() {
  Serial.begin(SERIAL_BAUD);

  // strategy switch: read once at boot (flip it, then restart, to change mode)
  pinMode(STRATEGY_SWITCH_PIN, INPUT_PULLUP);
  replayMode = digitalRead(STRATEGY_SWITCH_PIN) == LOW;
  controller = colony::Controller(replayMode ? REPLAY_HOURS_PER_READING : LIVE_HOURS_PER_READING);
  Serial.println(replayMode ? "Mode: REPLAY (24 h hot day)" : "Mode: LIVE (sensor sliders)");

  indoorSensor.begin();
  outdoorSensor.begin();

  bool coolerAttached = ledcAttachChannel(COOLER_PIN, COOLER_PWM_FREQ_HZ,
                                          COOLER_PWM_RESOLUTION_BITS, COOLER_LEDC_CHANNEL);
  if (!coolerAttached) {
    Serial.print("ERROR: Cooler PWM failure at GPIO ");
    Serial.println(COOLER_PIN);
  }

  bool inletAttached = ledcAttachChannel(INLET_SERVO_PIN, SERVO_PWM_FREQ_HZ,
                                         SERVO_PWM_RESOLUTION_BITS, INLET_LEDC_CHANNEL);
  if (!inletAttached) {
    Serial.print("ERROR: Inlet vent PWM failure at GPIO ");
    Serial.println(INLET_SERVO_PIN);
  }

  bool chimneyAttached = ledcAttachChannel(CHIMNEY_SERVO_PIN, SERVO_PWM_FREQ_HZ,
                                           SERVO_PWM_RESOLUTION_BITS, CHIMNEY_LEDC_CHANNEL);
  if (!chimneyAttached) {
    Serial.print("ERROR: Chimney vent PWM failure at GPIO ");
    Serial.println(CHIMNEY_SERVO_PIN);
  }

  // safe default: vents closed at boot
  ledcWrite(INLET_SERVO_PIN, colony::pulseWidthToDuty(VENT_CLOSED_PULSE_US));
  ledcWrite(CHIMNEY_SERVO_PIN, colony::pulseWidthToDuty(VENT_CLOSED_PULSE_US));

  bool displayReady = display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDRESS);
  if (!displayReady) {
    Serial.print("ERROR: OLED not found at I2C address 0x");
    Serial.println(OLED_I2C_ADDRESS, HEX);
  } else {
    display.clearDisplay();
    display.setTextSize(2);               // 2x size letters
    display.setTextColor(SSD1306_WHITE);  // pixels on = white
    display.setCursor(0, 0);              // top-left corner (x, y)
    display.println("Coolony");
    display.display();
  }

  bool buzzerAttached = ledcAttachChannel(BUZZER_PIN, BUZZER_FREQ_HZ,
                                          BUZZER_PWM_RESOLUTION_BITS, BUZZER_LEDC_CHANNEL);
  if (!buzzerAttached) {
    Serial.print("ERROR: Buzzer failure at GPIO ");
    Serial.println(BUZZER_PIN);
  }

  // Wi-Fi: bounded wait, so a dead network never blocks cooling
  Serial.print("Connecting to Wi-Fi");
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD, WIFI_CHANNEL);
  unsigned long wifiStartMs = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - wifiStartMs < WIFI_CONNECT_TIMEOUT_MS) {
    delay(WIFI_CONNECT_POLL_MS);
    Serial.print(".");
  }
  Serial.println();

  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setKeepAlive(MQTT_KEEPALIVE_S);
  mqttClient.setSocketTimeout(MQTT_SOCKET_TIMEOUT_S);

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("Wi-Fi connected, IP: ");
    Serial.println(WiFi.localIP());
    bool isMqttConnected = mqttClient.connect(MQTT_CLIENT_ID);
    if (isMqttConnected) {
      Serial.println("MQTT connected");
    } else {
      Serial.print("MQTT connect failed, state: ");
      Serial.println(mqttClient.state());
    }
  } else {
    Serial.println("WARNING: no Wi-Fi, running offline");
  }
}

void loop() {
  unsigned long now = millis();
  if (now - lastSensorReadMs >= SENSOR_INTERVAL_MS) {
    lastSensorReadMs = now;

    // Outdoor is read first: with Wi-Fi on, reading it straight after the
    // indoor DHT failed every time (DHT protocol is timing-sensitive).
    float outdoorTemperature = outdoorSensor.readTemperature();
    float outdoorHumidity = outdoorSensor.readHumidity();
    float indoorTemperature = indoorSensor.readTemperature();
    float indoorHumidity = indoorSensor.readHumidity();

    // weather replay: overwrite the sensor temperatures with the synthetic day
    uint8_t replayHour = 0;
    if (replayMode) {
      replayHour = replayClock.next(replayDay, indoorTemperature, outdoorTemperature);
    }

    // sense -> decide (all logic in colony_logic); meters freeze once the day is over
    lastCycle = controller.step(indoorTemperature, outdoorTemperature, now, !replayClock.finished);
    const colony::CycleResult& cycle = lastCycle;

    // act
    ledcWrite(COOLER_PIN, cycle.duty);
    uint32_t ventPulseUs = cycle.ventsOpen ? VENT_OPEN_PULSE_US : VENT_CLOSED_PULSE_US;
    ledcWrite(INLET_SERVO_PIN, colony::pulseWidthToDuty(ventPulseUs));
    ledcWrite(CHIMNEY_SERVO_PIN, colony::pulseWidthToDuty(ventPulseUs));

    // end-of-day summary, printed once
    if (replayClock.finished && !summaryPrinted) {
      printSummary(controller.energy());
      summaryPrinted = true;
    }

    // status line
    if (replayMode) {
      Serial.print("hour: ");
      Serial.print(replayHour);
      Serial.print(" | ");
    }
    printReading("indoor", cycle.indoorC, indoorHumidity);
    Serial.print(" | ");
    printReading("outdoor", cycle.outdoorC, outdoorHumidity);
    Serial.print(" | duty: ");
    Serial.print(cycle.duty);
    Serial.print(" | vents: ");
    Serial.print(cycle.ventsOpen ? "OPEN" : "CLOSED");
    Serial.print(" | state: ");
    Serial.print(colony::stateName(cycle.state));
    Serial.print(" | alarm: ");
    Serial.print(cycle.alarm ? "ON" : "OFF");
    Serial.print(" | energy: ");
    Serial.print(controller.energy().coolonyWh, 2);
    Serial.print(" Wh | thermo: ");
    Serial.print(controller.energy().thermostatWh, 2);
    Serial.print(" Wh");
    Serial.print(mqttClient.connected() ? " | mqtt: UP" : " | mqtt: DOWN");
    Serial.println();

    if (replayClock.finished) {
      drawSummary(controller.energy());
    } else {
      drawStatus(cycle);
    }

    // publish status to MQTT every 10 s
    if (now - lastPublishMs >= MQTT_PUBLISH_INTERVAL_MS && mqttClient.connected()) {
      lastPublishMs = now;

      JsonDocument doc;
      doc["state"] = colony::stateName(cycle.state);
      doc["indoor"] = cycle.indoorC;
      doc["outdoor"] = cycle.outdoorC;
      doc["duty"] = cycle.duty;
      doc["vents"] = cycle.ventsOpen;
      doc["alarm"] = cycle.alarm;
      doc["energyWh"] = controller.energy().coolonyWh;
      doc["thermoWh"] = controller.energy().thermostatWh;

      char payload[MQTT_PAYLOAD_SIZE];
      serializeJson(doc, payload);

      if (!mqttClient.publish(MQTT_TOPIC, payload)) {
        Serial.println("MQTT publish failed");
      }
    }
  }

  // alarm beep pattern: the most urgent alarm wins
  colony::BeepPattern pattern = colony::chooseBeep(lastCycle.state, lastCycle.heatAlarm,
                                                   lastCycle.coolerSuspect);
  bool beepOn = colony::beepOn(pattern, millis());
  ledcWrite(BUZZER_PIN, beepOn ? BUZZER_ON_DUTY : 0);

  // MQTT auto-reconnect: one attempt every 5 s while disconnected
  if (!mqttClient.connected() && millis() - lastMqttRetryMs >= MQTT_RETRY_INTERVAL_MS) {
    lastMqttRetryMs = millis();
    if (WiFi.status() == WL_CONNECTED) {
      if (mqttClient.connect(MQTT_CLIENT_ID)) {
        Serial.println("MQTT reconnected");
      } else {
        Serial.print("MQTT reconnect failed, state: ");
        Serial.println(mqttClient.state());
      }
    }
  }

  mqttClient.loop();
}

void printReading(const char* label, float temperature, float humidity) {
  Serial.print(label);
  Serial.print(": ");
  if (isnan(temperature) || isnan(humidity)) {
    Serial.print("SENSOR FAULT");
  } else {
    Serial.print(temperature, 1);
    Serial.print(" C ");
    Serial.print(humidity, 0);
    Serial.print(" %");
  }
}

void printSummary(const colony::EnergyMeters& energy) {
  Serial.println();
  Serial.println("--- replay finished ---");

  Serial.print("Coolony:    ");
  Serial.print(energy.coolonyWh, 2);
  Serial.println(" Wh");

  Serial.print("Thermostat: ");
  Serial.print(energy.thermostatWh, 2);
  Serial.println(" Wh");

  if (energy.hasComparison()) {
    Serial.print("Saved:      ");
    Serial.print(energy.percentSaved(), 1);
    Serial.println(" %");
  } else {
    Serial.println("Saved:      n/a");   // thermostat never ran: avoid dividing by zero
  }

  Serial.println();
}

void drawStatus(const colony::CycleResult& cycle) {
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(colony::stateName(cycle.state));
  drawTemperatureLine("In:  ", 24, cycle.indoorC);
  drawTemperatureLine("Out: ", 34, cycle.outdoorC);
  display.setCursor(0, 44);
  display.print("Vents: ");
  display.print(cycle.ventsOpen ? "OPEN" : "CLOSED");
  display.setCursor(0, 54);
  display.print("Cooler: ");
  uint8_t coolerPercent = (cycle.duty * 100) / 255;
  display.print(coolerPercent);
  display.print("%");
  if (cycle.coolerSuspect) {
    display.print(" CHECK!");
  }
  display.display();
}

void drawSummary(const colony::EnergyMeters& energy) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  display.setTextSize(2);
  display.setCursor(0, 0);
  display.println("DAY DONE");

  display.setTextSize(1);
  display.setCursor(0, 24);
  display.print("Coolony: ");
  display.print(energy.coolonyWh / 1000.0, 2);
  display.println(" kWh");

  display.setCursor(0, 36);
  display.print("Thermo:  ");
  display.print(energy.thermostatWh / 1000.0, 2);
  display.println(" kWh");

  display.setCursor(0, 48);
  display.print("Saved:   ");
  if (energy.hasComparison()) {
    display.print(energy.percentSaved(), 1);
    display.println("%");
  } else {
    display.println("n/a");
  }

  display.display();
}

void drawTemperatureLine(const char* label, uint8_t y, float tempC) {
  display.setTextSize(1);
  display.setCursor(0, y);
  display.print(label);

  if (isnan(tempC)) {
    display.print("ERR");
  } else {
    display.print(tempC, 1);
    display.print("C");
  }
}
