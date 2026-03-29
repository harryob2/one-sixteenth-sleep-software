/*
  One-night temperature logger (ESP32-C3)
  - Auto-scans common GPIOs for DS18B20
  - Prints a machine-readable line every minute
  - Designed for overnight serial logging to laptop

  Libraries:
  - OneWire
  - DallasTemperature
*/

#include <Arduino.h>
#include <OneWire.h>
#include <DallasTemperature.h>

static const unsigned long SAMPLE_INTERVAL_MS = 60000UL;  // 1 minute
static const uint8_t CANDIDATE_PINS[] = {2, 3, 4, 5, 6, 7, 8, 9, 10, 0, 1, 20, 21};

OneWire* oneWireBus = nullptr;
DallasTemperature* sensors = nullptr;
DeviceAddress sensorAddress = {0};
uint8_t activePin = 255;
bool sensorReady = false;

unsigned long lastSampleMs = 0;
uint32_t sampleCount = 0;

void printBanner() {
  Serial.println("# one_night_temp_logger_esp32c3");
  Serial.println("# mode: DS18B20 auto-pin scan");
  Serial.println("# format: LOG,<sample_count>,<ms_since_boot>,<temp_c>");
  Serial.println("# format: ERR,<sample_count>,<ms_since_boot>,<error_code>");
}

void printAddress(const uint8_t addr[8]) {
  for (int i = 0; i < 8; i++) {
    if (addr[i] < 0x10) Serial.print("0");
    Serial.print(addr[i], HEX);
    if (i < 7) Serial.print(":");
  }
}

bool scanForDS18B20(uint8_t& foundPin, DeviceAddress foundAddr) {
  for (size_t i = 0; i < sizeof(CANDIDATE_PINS); i++) {
    const uint8_t pin = CANDIDATE_PINS[i];
    pinMode(pin, INPUT_PULLUP);
    delay(5);

    OneWire ow(pin);
    uint8_t addr[8];
    ow.reset_search();

    while (ow.search(addr)) {
      if (OneWire::crc8(addr, 7) != addr[7]) {
        continue;
      }

      if (addr[0] == 0x28 || addr[0] == 0x22 || addr[0] == 0x10) {
        foundPin = pin;
        memcpy(foundAddr, addr, 8);
        return true;
      }
    }
  }

  return false;
}

void emitSample() {
  const unsigned long now = millis();

  if (!sensorReady || sensors == nullptr) {
    Serial.print("ERR,");
    Serial.print(sampleCount);
    Serial.print(",");
    Serial.print(now);
    Serial.println(",SENSOR_NOT_FOUND");
    sampleCount++;
    return;
  }

  sensors->requestTemperaturesByAddress(sensorAddress);
  const float tempC = sensors->getTempC(sensorAddress);

  if (tempC == DEVICE_DISCONNECTED_C) {
    Serial.print("ERR,");
    Serial.print(sampleCount);
    Serial.print(",");
    Serial.print(now);
    Serial.println(",SENSOR_DISCONNECTED");
    sampleCount++;
    return;
  }

  Serial.print("LOG,");
  Serial.print(sampleCount);
  Serial.print(",");
  Serial.print(now);
  Serial.print(",");
  Serial.println(tempC, 3);
  sampleCount++;
}

void setup() {
  Serial.begin(115200);
  delay(400);
  printBanner();

  if (scanForDS18B20(activePin, sensorAddress)) {
    oneWireBus = new OneWire(activePin);
    sensors = new DallasTemperature(oneWireBus);
    sensors->begin();

    Serial.print("# sensor_found pin=");
    Serial.print(activePin);
    Serial.print(" rom=");
    printAddress(sensorAddress);
    Serial.println();
  } else {
    Serial.println("# sensor_not_found on candidate pins");
  }

  sensorReady = (sensors != nullptr);
  emitSample();  // Immediate first reading.
  lastSampleMs = millis();
}

void loop() {
  const unsigned long now = millis();
  if (now - lastSampleMs >= SAMPLE_INTERVAL_MS) {
    emitSample();
    lastSampleMs = now;
  }
}
