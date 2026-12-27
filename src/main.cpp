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

#include "config.h"

// --- Runtime state (changes while running) ---
enum class CoolonyState { COMFORT, PASSIVE, ACTIVE, FAULT };
CoolonyState  currentState       = CoolonyState::COMFORT;
int           coolerDutyValue    = 0;
uint8_t       indoorFailCount    = 0;
float         lastGoodIndoorC    = NAN;
bool          tempAlarm          = false;
bool          alarmActive        = false;
bool          coolerWatchRunning = false;
unsigned long coolerWatchStartMs = 0;
float         coolerWatchStartC  = NAN;
bool          coolerSuspect      = false;
float         coolonyEnergyWh    = 0.0;
bool          thermostatCoolerOn = false;
float         thermostatEnergyWh = 0.0;
bool          replayMode         = false;
float         hoursPerReading    = 0.0;
uint16_t      replayReadingIndex = 0;
bool          replayFinished     = false;
bool          summaryPrinted     = false;
unsigned long lastSensorReadMs   = 0;
unsigned long lastPublishMs      = 0;
unsigned long lastMqttRetryMs    = 0;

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
uint32_t pulseWidthToDuty(uint32_t pulseWidthUs);
void drawStatus(float indoorC, float outdoorC, bool ventsOpen);
void drawSummary();
void drawTemperatureLine(const char* label, uint8_t y, float tempC);
const char* stateName(CoolonyState coolonyState);

void setup() {
  Serial.begin(SERIAL_BAUD);

  // strategy switch: read once at boot (flip it, then restart, to change mode)
  pinMode(STRATEGY_SWITCH_PIN, INPUT_PULLUP);
  replayMode = digitalRead(STRATEGY_SWITCH_PIN) == LOW;
  hoursPerReading = replayMode ? REPLAY_HOURS_PER_READING : LIVE_HOURS_PER_READING;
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
  ledcWrite(INLET_SERVO_PIN, pulseWidthToDuty(VENT_CLOSED_PULSE_US));
  ledcWrite(CHIMNEY_SERVO_PIN, pulseWidthToDuty(VENT_CLOSED_PULSE_US));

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
    uint8_t replayHour = replayReadingIndex / REPLAY_READINGS_PER_HOUR;

    // weather replay: overwrite the sensor temperatures with the synthetic day
    if (replayMode) {
      if (replayHour < REPLAY_HOURS) {
        indoorTemperature = REPLAY_INDOOR_C[replayHour];
        outdoorTemperature = REPLAY_OUTDOOR_C[replayHour];
        replayReadingIndex++;
      } else {
        replayFinished = true;
        // day over: hold the last replay hour, so live sensor values can't
        // drive the cooler or alarm behind the DAY DONE screen
        indoorTemperature = REPLAY_INDOOR_C[REPLAY_HOURS - 1];
        outdoorTemperature = REPLAY_OUTDOOR_C[REPLAY_HOURS - 1];
      }
    }

    // glitch filter: ignore up to 2 bad readings, hold the last good value
    if (isnan(indoorTemperature)) {
      if (indoorFailCount < FAULT_CONFIRM_READINGS) {
        indoorFailCount++;
      }
      if (indoorFailCount < FAULT_CONFIRM_READINGS) {
        indoorTemperature = lastGoodIndoorC;
      }
    } else {
      indoorFailCount = 0;
      lastGoodIndoorC = indoorTemperature;
    }

    bool outsideIsCooler = !isnan(outdoorTemperature)
                           && outdoorTemperature <= indoorTemperature - OUTSIDE_COOLER_MARGIN_C;

    // decide: next state
    if (isnan(indoorTemperature)) {
      currentState = CoolonyState::FAULT;
    } else {
      switch (currentState) {
        case CoolonyState::FAULT:
          currentState = CoolonyState::COMFORT;
          [[fallthrough]];
        case CoolonyState::COMFORT:
          if (indoorTemperature >= COMFORT_EXIT_TEMP_C) {
            if (outsideIsCooler && indoorTemperature < ACTIVE_ENTER_TEMP_C) {
              currentState = CoolonyState::PASSIVE;
            } else {
              currentState = CoolonyState::ACTIVE;
            }
          }
          break;

        case CoolonyState::PASSIVE:
          if (indoorTemperature <= COMFORT_RETURN_TEMP_C) {
            currentState = CoolonyState::COMFORT;
          } else if (indoorTemperature >= ACTIVE_ENTER_TEMP_C || !outsideIsCooler) {
            currentState = CoolonyState::ACTIVE;
          }
          break;

        case CoolonyState::ACTIVE:
          if (indoorTemperature <= COMFORT_RETURN_TEMP_C) {
            currentState = CoolonyState::COMFORT;
          } else if (indoorTemperature <= ACTIVE_EXIT_TEMP_C && outsideIsCooler) {
            currentState = CoolonyState::PASSIVE;
          }
          break;
      }
    }

    // act: cooler and vents for the current state
    bool ventsOpen = false;

    switch (currentState) {
      case CoolonyState::COMFORT:
        coolerDutyValue = 0;
        break;

      case CoolonyState::PASSIVE:
        coolerDutyValue = 0;
        ventsOpen = true;
        break;

      case CoolonyState::ACTIVE: {
          float coolerFraction = (indoorTemperature - COOLER_START_TEMP_C) / (COOLER_FULL_TEMP_C - COOLER_START_TEMP_C);
          coolerFraction = constrain(coolerFraction, 0.0, 1.0);
          coolerDutyValue = coolerFraction * 255;
          ventsOpen = outsideIsCooler;
        }
        break;

      case CoolonyState::FAULT:
        coolerDutyValue = 0;
        ventsOpen = !isnan(outdoorTemperature)
                    && outdoorTemperature >= FAULT_VENT_MIN_OUTDOOR_C
                    && outdoorTemperature <= FAULT_VENT_MAX_OUTDOOR_C;
        break;
    }
    ledcWrite(COOLER_PIN, coolerDutyValue);

    // energy meters: only count while the replay day is running
    if (!replayFinished) {
      coolonyEnergyWh += COOLER_RATED_W * (coolerDutyValue / 255.0) * hoursPerReading;

      // shadow thermostat: decide on/off
      if (indoorTemperature >= COMFORT_EXIT_TEMP_C) {
        thermostatCoolerOn = true;
      } else if (indoorTemperature <= COMFORT_RETURN_TEMP_C) {
        thermostatCoolerOn = false;
      }

      // shadow thermostat: meter
      if (thermostatCoolerOn) {
        thermostatEnergyWh += COOLER_RATED_W * hoursPerReading;
      }
    }

    // end-of-day summary, printed once
    if (replayFinished && !summaryPrinted) {
      Serial.println();
      Serial.println("--- replay finished ---");

      Serial.print("Coolony:    ");
      Serial.print(coolonyEnergyWh, 2);
      Serial.println(" Wh");

      Serial.print("Thermostat: ");
      Serial.print(thermostatEnergyWh, 2);
      Serial.println(" Wh");

      if (thermostatEnergyWh > 0) {
        float percentSaved = (thermostatEnergyWh - coolonyEnergyWh) / thermostatEnergyWh * 100.0;
        Serial.print("Saved:      ");
        Serial.print(percentSaved, 1);
        Serial.println(" %");
      } else {
        Serial.println("Saved:      n/a");   // thermostat never ran: avoid dividing by zero
      }

      Serial.println();
      summaryPrinted = true;
    }

    // cooler plausibility check: on for COOLER_CHECK_MS without enough drop -> suspect
    if (coolerDutyValue > 0) {
      if (!coolerWatchRunning) {
        coolerWatchRunning = true;
        coolerWatchStartMs = now;
        coolerWatchStartC = indoorTemperature;
      } else if (now - coolerWatchStartMs >= COOLER_CHECK_MS) {
        float dropC = coolerWatchStartC - indoorTemperature;
        coolerSuspect = dropC < COOLER_MIN_DROP_C;
        coolerWatchStartMs = now;
        coolerWatchStartC = indoorTemperature;
      }
    } else {
      coolerWatchRunning = false;
      coolerSuspect = false;
    }

    uint32_t ventPulseUs = ventsOpen ? VENT_OPEN_PULSE_US : VENT_CLOSED_PULSE_US;
    ledcWrite(INLET_SERVO_PIN, pulseWidthToDuty(ventPulseUs));
    ledcWrite(CHIMNEY_SERVO_PIN, pulseWidthToDuty(ventPulseUs));

    // heat alarm with hysteresis (on at 32 °C, off at 31 °C)
    if (indoorTemperature >= ALARM_TEMP_C) {
      tempAlarm = true;
    } else if (indoorTemperature <= ALARM_CLEAR_TEMP_C) {
      tempAlarm = false;
    }
    alarmActive = currentState == CoolonyState::FAULT || tempAlarm || coolerSuspect;

    // status line
    if (replayMode) {
      Serial.print("hour: ");
      Serial.print(replayHour);
      Serial.print(" | ");
    }
    printReading("indoor", indoorTemperature, indoorHumidity);
    Serial.print(" | ");
    printReading("outdoor", outdoorTemperature, outdoorHumidity);
    Serial.print(" | duty: ");
    Serial.print(coolerDutyValue);
    Serial.print(" | vents: ");
    Serial.print(ventsOpen ? "OPEN" : "CLOSED");
    Serial.print(" | state: ");
    Serial.print(stateName(currentState));
    Serial.print(" | alarm: ");
    Serial.print(alarmActive ? "ON" : "OFF");
    Serial.print(" | energy: ");
    Serial.print(coolonyEnergyWh, 2);
    Serial.print(" Wh | thermo: ");
    Serial.print(thermostatEnergyWh, 2);
    Serial.print(" Wh");
    Serial.print(mqttClient.connected() ? " | mqtt: UP" : " | mqtt: DOWN");
    Serial.println();

    if (replayFinished) {
      drawSummary();
    } else {
      drawStatus(indoorTemperature, outdoorTemperature, ventsOpen);
    }

    // publish status to MQTT every 10 s
    if (now - lastPublishMs >= MQTT_PUBLISH_INTERVAL_MS && mqttClient.connected()) {
      lastPublishMs = now;

      JsonDocument doc;
      doc["state"] = stateName(currentState);
      doc["indoor"] = indoorTemperature;
      doc["outdoor"] = outdoorTemperature;
      doc["duty"] = coolerDutyValue;
      doc["vents"] = ventsOpen;
      doc["alarm"] = alarmActive;
      doc["energyWh"] = coolonyEnergyWh;
      doc["thermoWh"] = thermostatEnergyWh;

      char payload[MQTT_PAYLOAD_SIZE];
      serializeJson(doc, payload);

      if (!mqttClient.publish(MQTT_TOPIC, payload)) {
        Serial.println("MQTT publish failed");
      }
    }
  }

  // alarm beep pattern: the most urgent alarm wins
  uint32_t beepPeriodMs = 0;
  uint32_t beepOnMs = 0;
  if (currentState == CoolonyState::FAULT) {
    beepPeriodMs = FAULT_BEEP_PERIOD_MS;
    beepOnMs = FAULT_BEEP_ON_MS;
  } else if (tempAlarm) {
    beepPeriodMs = HEAT_BEEP_PERIOD_MS;
    beepOnMs = HEAT_BEEP_ON_MS;
  } else if (coolerSuspect) {
    beepPeriodMs = COOLER_BEEP_PERIOD_MS;
    beepOnMs = COOLER_BEEP_ON_MS;
  }

  // alarmActive first: && short-circuits, so % never sees a 0 period
  bool beepOn = alarmActive && (millis() % beepPeriodMs < beepOnMs);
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

uint32_t pulseWidthToDuty(uint32_t pulseWidthUs) {
  return pulseWidthUs * (1UL << SERVO_PWM_RESOLUTION_BITS) / SERVO_PERIOD_US;
}

void drawStatus(float indoorC, float outdoorC, bool ventsOpen) {
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(stateName(currentState));
  drawTemperatureLine("In:  ", 24, indoorC);
  drawTemperatureLine("Out: ", 34, outdoorC);
  display.setCursor(0, 44);
  display.print("Vents: ");
  display.print(ventsOpen ? "OPEN" : "CLOSED");
  display.setCursor(0, 54);
  display.print("Cooler: ");
  uint8_t coolerPercent = (coolerDutyValue * 100) / 255;
  display.print(coolerPercent);
  display.print("%");
  if (coolerSuspect) {
    display.print(" CHECK!");
  }
  display.display();
}

void drawSummary() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  display.setTextSize(2);
  display.setCursor(0, 0);
  display.println("DAY DONE");

  display.setTextSize(1);
  display.setCursor(0, 24);
  display.print("Coolony: ");
  display.print(coolonyEnergyWh / 1000.0, 2);
  display.println(" kWh");

  display.setCursor(0, 36);
  display.print("Thermo:  ");
  display.print(thermostatEnergyWh / 1000.0, 2);
  display.println(" kWh");

  display.setCursor(0, 48);
  display.print("Saved:   ");
  if (thermostatEnergyWh > 0) {
    float percentSaved = (thermostatEnergyWh - coolonyEnergyWh) / thermostatEnergyWh * 100.0;
    display.print(percentSaved, 1);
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

const char* stateName(CoolonyState coolonyState) {
  switch (coolonyState) {
    case CoolonyState::COMFORT: return "COMFORT";
    case CoolonyState::PASSIVE: return "PASSIVE";
    case CoolonyState::ACTIVE:  return "ACTIVE";
    case CoolonyState::FAULT:   return "FAULT";
  }
  return "UNKNOWN";
}
