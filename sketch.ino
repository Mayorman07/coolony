#include <DHT.h>
#define DHTTYPE DHT22
const uint8_t INDOOR_DHT_PIN  = 15;
const uint8_t OUTDOOR_DHT_PIN   = 4;

DHT indoorSensor(INDOOR_DHT_PIN, DHTTYPE);
DHT outdoorSensor(OUTDOOR_DHT_PIN, DHTTYPE);


void setup() {
  Serial.begin(115200);
  indoorSensor.begin();
  outdoorSensor.begin();
}

void loop() {

  delay(2000);

  float indoorTemperature = indoorSensor.readTemperature();
  float indoorHumidity = indoorSensor.readHumidity();
  printReading("indoor", indoorTemperature, indoorHumidity);
  Serial.print(" | ");

  float outdoorTemperature = outdoorSensor.readTemperature();
  float outdoorHumidity = outdoorSensor.readHumidity();
  printReading("outdoor", outdoorTemperature, outdoorHumidity);
  Serial.println();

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

