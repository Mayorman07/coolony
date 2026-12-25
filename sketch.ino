#include <DHT.h>
#define DHTTYPE DHT22
const uint8_t INDOOR_DHT_PIN  = 15;
const uint8_t OUTDOOR_DHT_PIN   = 4;
const unsigned long SENSOR_INTERVAL_MS = 2000;
const uint8_t COOLER_PIN = 27;
const uint32_t COOLER_PWM_FREQ_HZ = 5000;
const uint8_t COOLER_PWM_RESOLUTION_BITS = 8;
const float COMFORT_EXIT_TEMP_C = 27.0;
const float OUTSIDE_COOLER_MARGIN_C = 1.0;
const float ACTIVE_ENTER_TEMP_C = 29.0;
const float COMFORT_RETURN_TEMP_C = 26.0;
const float ACTIVE_EXIT_TEMP_C = 28.0;
const uint8_t INLET_SERVO_PIN = 13;
const uint8_t CHIMNEY_SERVO_PIN = 26;
const uint32_t SERVO_PWM_FREQ_HZ = 50;
const uint8_t SERVO_PWM_RESOLUTION_BITS = 14;
const uint32_t SERVO_PERIOD_US = 20000;
const uint32_t VENT_CLOSED_PULSE_US = 500;
const uint32_t VENT_OPEN_PULSE_US  = 1500;
const uint8_t COOLER_LEDC_CHANNEL = 0;
const uint8_t INLET_LEDC_CHANNEL = 2;
const uint8_t CHIMNEY_LEDC_CHANNEL = 3;

enum class CoolonyState {
  COMFORT, PASSIVE, ACTIVE, FAULT
};

CoolonyState currentState = CoolonyState::COMFORT;

const float COOLER_START_TEMP_C = 26.0;
const float COOLER_FULL_TEMP_C = 32.0;
int coolerDutyValue = 0;


DHT indoorSensor(INDOOR_DHT_PIN, DHTTYPE);
DHT outdoorSensor(OUTDOOR_DHT_PIN, DHTTYPE);
unsigned long lastSensorReadMs = 0;




void setup() {
  Serial.begin(115200);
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
  ledcWrite(INLET_SERVO_PIN, pulseWidthToDuty(VENT_CLOSED_PULSE_US));
  ledcWrite(CHIMNEY_SERVO_PIN, pulseWidthToDuty(VENT_CLOSED_PULSE_US));
  

}

void loop() {

  unsigned long now = millis();
  if (now - lastSensorReadMs >= SENSOR_INTERVAL_MS) {
    lastSensorReadMs = now;
    float indoorTemperature = indoorSensor.readTemperature();
    float indoorHumidity = indoorSensor.readHumidity();
    float outdoorTemperature = outdoorSensor.readTemperature();
    float outdoorHumidity = outdoorSensor.readHumidity();
    bool outsideIsCooler = !isnan(outdoorTemperature)
                           && outdoorTemperature <= indoorTemperature - OUTSIDE_COOLER_MARGIN_C;

    if (isnan(indoorTemperature)) {
      currentState = CoolonyState::FAULT;
    } else {
      switch (currentState) {
        case CoolonyState::COMFORT:
          if (indoorTemperature >= COMFORT_EXIT_TEMP_C) {
            if (outsideIsCooler && indoorTemperature < ACTIVE_ENTER_TEMP_C) {
              currentState = CoolonyState::PASSIVE;
            } else {
              currentState = CoolonyState::ACTIVE;
            }
          }
          break;

        case CoolonyState::FAULT:
          currentState = CoolonyState::COMFORT;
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
        break;
    }
    ledcWrite(COOLER_PIN, coolerDutyValue);
    uint32_t ventPulseUs = ventsOpen ? VENT_OPEN_PULSE_US : VENT_CLOSED_PULSE_US;
    ledcWrite(INLET_SERVO_PIN, pulseWidthToDuty(ventPulseUs));
    ledcWrite(CHIMNEY_SERVO_PIN, pulseWidthToDuty(ventPulseUs));
    printReading("indoor", indoorTemperature, indoorHumidity);
    Serial.print(" | ");
    printReading("outdoor", outdoorTemperature, outdoorHumidity);
    Serial.print(" | ");
    Serial.print("duty: ");
    Serial.print(coolerDutyValue);
    Serial.print(" | vents: ");
    Serial.print(ventsOpen ? "OPEN" : "CLOSED");
    Serial.print(" | state: ");
    Serial.print(stateName(currentState));
    Serial.println();
  }

}

void printReading(const char* label, float temperature, float humidity) {

  Serial.print(label);
  Serial.print(": ");
  if (isnan(temperature) || isnan(humidity)) {
    Serial.print("SENSOR FAULT");
  }
  else {
    Serial.print(temperature, 1);
    Serial.print(" C ");
    Serial.print(humidity, 0);
    Serial.print(" %");
  }
}

uint32_t pulseWidthToDuty(uint32_t pulseWidthUs) {
  return pulseWidthUs * (1UL << SERVO_PWM_RESOLUTION_BITS) / SERVO_PERIOD_US;
}


const char* stateName(CoolonyState coolonyState) {
  switch (coolonyState) {
    case CoolonyState::COMFORT:   return "COMFORT";
    case CoolonyState::PASSIVE: return "PASSIVE";
    case CoolonyState::ACTIVE: return "ACTIVE";
    case CoolonyState::FAULT: return "FAULT";

  }
  return "UNKNOWN";
}