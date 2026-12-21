#include <DHT.h>
#define DHTTYPE DHT22
const uint8_t INDOOR_DHT_PIN  = 15;
const uint8_t OUTDOOR_DHT_PIN   = 4;
const unsigned long SENSOR_INTERVAL_MS = 2000;
const uint8_t COOLER_PIN = 27;
const uint32_t COOLER_PWM_FREQ_HZ = 5000;
const uint8_t COOLER_PWM_RESOLUTION_BITS = 8;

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
  bool coolerAttached = ledcAttach(COOLER_PIN, COOLER_PWM_FREQ_HZ, COOLER_PWM_RESOLUTION_BITS);
  if (!coolerAttached) {
    Serial.println("ERROR: Cooler PWM failure at GPIO 27");
  }

}

void loop() {

  unsigned long now = millis();
  if (now - lastSensorReadMs >= SENSOR_INTERVAL_MS) {
    lastSensorReadMs = now;
    float indoorTemperature = indoorSensor.readTemperature();
    float indoorHumidity = indoorSensor.readHumidity();
    if (isnan(indoorTemperature)) {
      coolerDutyValue = 0;
    } else {
      float coolerFraction = (indoorTemperature - COOLER_START_TEMP_C) / (COOLER_FULL_TEMP_C - COOLER_START_TEMP_C);
      coolerFraction = constrain(coolerFraction, 0.0, 1.0);
      coolerDutyValue = coolerFraction * 255;
    }
    ledcWrite(COOLER_PIN, coolerDutyValue);
    printReading("indoor", indoorTemperature, indoorHumidity);

    Serial.print(" | ");

    float outdoorTemperature = outdoorSensor.readTemperature();
    float outdoorHumidity = outdoorSensor.readHumidity();
    printReading("outdoor", outdoorTemperature, outdoorHumidity);
    Serial.print(" | ");
    Serial.print("duty: ");
    Serial.print(coolerDutyValue);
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

