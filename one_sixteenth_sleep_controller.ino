/*
  One Sixteenth Sleep controller
  - Reads DS18B20 water temperature
  - Sends learned IR commands to Adamson B10
  - Adjusts cooling level gradually toward target water temp

  Required Arduino libraries:
  - OneWire
  - DallasTemperature
  - IRremoteESP8266
*/

#include <OneWire.h>
#include <DallasTemperature.h>
#include <IRremoteESP8266.h>
#include <IRsend.h>

// ---------------------------
// Hardware pins
// ---------------------------
static const uint8_t ONE_WIRE_PIN = 4;   // DS18B20 data pin
static const uint8_t IR_TX_PIN = 2;      // IR LED/transceiver TX pin

// ---------------------------
// Control settings (tune these)
// ---------------------------
float targetTempC = 22.0f;               // Desired tank water temperature
float deadbandC = 0.3f;                  // No action inside +/- deadband
unsigned long sampleIntervalMs = 5000UL;
unsigned long minCommandGapMs = 45000UL; // Avoid command spam

// Set these to match your manually-initialized baseline before auto mode starts.
int assumedFanLevel = 2;   // 1..4
int assumedPumpLevel = 2;  // 1..4

bool enableFanControl = true;
bool enablePumpControl = true;

// ---------------------------
// Learned IR code placeholders
// Replace with arrays generated from Flipper raw captures.
// ---------------------------
const uint16_t RAW_POWER_TOGGLE[] = {9000, 4500, 560, 560};
const size_t RAW_POWER_TOGGLE_LEN = sizeof(RAW_POWER_TOGGLE) / sizeof(uint16_t);

const uint16_t RAW_FAN_CYCLE[] = {9000, 4500, 560, 1690};
const size_t RAW_FAN_CYCLE_LEN = sizeof(RAW_FAN_CYCLE) / sizeof(uint16_t);

const uint16_t RAW_PUMP_CYCLE[] = {9000, 4500, 560, 560, 560, 560};
const size_t RAW_PUMP_CYCLE_LEN = sizeof(RAW_PUMP_CYCLE) / sizeof(uint16_t);

// If your remote has direct level buttons, add arrays and set these true.
bool hasDirectFanLevels = false;
bool hasDirectPumpLevels = false;

const uint16_t RAW_FAN_L1[] = {1000};
const uint16_t RAW_FAN_L2[] = {1000};
const uint16_t RAW_FAN_L3[] = {1000};
const uint16_t RAW_FAN_L4[] = {1000};

const uint16_t RAW_PUMP_L1[] = {1000};
const uint16_t RAW_PUMP_L2[] = {1000};
const uint16_t RAW_PUMP_L3[] = {1000};
const uint16_t RAW_PUMP_L4[] = {1000};

// ---------------------------
// Globals
// ---------------------------
OneWire oneWire(ONE_WIRE_PIN);
DallasTemperature sensors(&oneWire);
IRsend irsend(IR_TX_PIN);

unsigned long lastSampleMs = 0;
unsigned long lastCommandMs = 0;

void sendRaw(const uint16_t *raw, size_t rawLen) {
  if (raw == nullptr || rawLen == 0) return;
  // Most consumer remotes are 38kHz; adjust if your captured signal differs.
  irsend.sendRaw(raw, rawLen, 38);
}

void sendFanCycle() {
  sendRaw(RAW_FAN_CYCLE, RAW_FAN_CYCLE_LEN);
  assumedFanLevel++;
  if (assumedFanLevel > 4) assumedFanLevel = 1;
}

void sendPumpCycle() {
  sendRaw(RAW_PUMP_CYCLE, RAW_PUMP_CYCLE_LEN);
  assumedPumpLevel++;
  if (assumedPumpLevel > 4) assumedPumpLevel = 1;
}

void setFanLevel(int targetLevel) {
  targetLevel = constrain(targetLevel, 1, 4);

  if (hasDirectFanLevels) {
    switch (targetLevel) {
      case 1: sendRaw(RAW_FAN_L1, sizeof(RAW_FAN_L1) / sizeof(uint16_t)); break;
      case 2: sendRaw(RAW_FAN_L2, sizeof(RAW_FAN_L2) / sizeof(uint16_t)); break;
      case 3: sendRaw(RAW_FAN_L3, sizeof(RAW_FAN_L3) / sizeof(uint16_t)); break;
      case 4: sendRaw(RAW_FAN_L4, sizeof(RAW_FAN_L4) / sizeof(uint16_t)); break;
    }
    assumedFanLevel = targetLevel;
    return;
  }

  while (assumedFanLevel != targetLevel) {
    sendFanCycle();
    delay(220);
  }
}

void setPumpLevel(int targetLevel) {
  targetLevel = constrain(targetLevel, 1, 4);

  if (hasDirectPumpLevels) {
    switch (targetLevel) {
      case 1: sendRaw(RAW_PUMP_L1, sizeof(RAW_PUMP_L1) / sizeof(uint16_t)); break;
      case 2: sendRaw(RAW_PUMP_L2, sizeof(RAW_PUMP_L2) / sizeof(uint16_t)); break;
      case 3: sendRaw(RAW_PUMP_L3, sizeof(RAW_PUMP_L3) / sizeof(uint16_t)); break;
      case 4: sendRaw(RAW_PUMP_L4, sizeof(RAW_PUMP_L4) / sizeof(uint16_t)); break;
    }
    assumedPumpLevel = targetLevel;
    return;
  }

  while (assumedPumpLevel != targetLevel) {
    sendPumpCycle();
    delay(220);
  }
}

int coolingStepFromError(float errorC) {
  // errorC = measured - target. Positive means too warm, need more cooling.
  if (errorC > 1.2f) return 2;
  if (errorC > deadbandC) return 1;
  if (errorC < -1.2f) return -2;
  if (errorC < -deadbandC) return -1;
  return 0;
}

void applyControl(float tempC) {
  float errorC = tempC - targetTempC;
  int step = coolingStepFromError(errorC);

  if (step == 0) {
    Serial.println("[CTRL] Within deadband. No change.");
    return;
  }

  int targetFan = assumedFanLevel;
  int targetPump = assumedPumpLevel;

  // More cooling = higher level numbers by convention.
  targetFan = constrain(assumedFanLevel + step, 1, 4);
  targetPump = constrain(assumedPumpLevel + step, 1, 4);

  Serial.print("[CTRL] errorC=");
  Serial.print(errorC, 2);
  Serial.print(" step=");
  Serial.print(step);
  Serial.print(" fan ");
  Serial.print(assumedFanLevel);
  Serial.print("->");
  Serial.print(targetFan);
  Serial.print(" pump ");
  Serial.print(assumedPumpLevel);
  Serial.print("->");
  Serial.println(targetPump);

  if (enableFanControl) {
    setFanLevel(targetFan);
    delay(200);
  }
  if (enablePumpControl) {
    setPumpLevel(targetPump);
  }
}

void setup() {
  Serial.begin(115200);
  delay(250);

  sensors.begin();
  irsend.begin();

  Serial.println("One Sixteenth Sleep controller booted.");
  Serial.print("Initial assumed levels fan=");
  Serial.print(assumedFanLevel);
  Serial.print(" pump=");
  Serial.println(assumedPumpLevel);

  Serial.println("IMPORTANT: Set B10 manually to same baseline levels before running auto mode.");
}

void loop() {
  unsigned long now = millis();
  if (now - lastSampleMs < sampleIntervalMs) return;
  lastSampleMs = now;

  sensors.requestTemperatures();
  float tempC = sensors.getTempCByIndex(0);

  if (tempC == DEVICE_DISCONNECTED_C) {
    Serial.println("[ERR] DS18B20 disconnected or unreadable.");
    return;
  }

  Serial.print("[TEMP] ");
  Serial.print(tempC, 2);
  Serial.println(" C");

  if (now - lastCommandMs < minCommandGapMs) {
    Serial.println("[CTRL] Waiting for command gap timer.");
    return;
  }

  applyControl(tempC);
  lastCommandMs = now;
}
