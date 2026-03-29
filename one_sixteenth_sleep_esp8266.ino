/*
  One Sixteenth Sleep controller (ESP8266 version)
  - Reads DS18B20 water temperature
  - Sends learned IR commands to Adamson B10
  - Supports manual serial commands + automatic temperature control

  Libraries:
  - OneWire
  - DallasTemperature
  - IRremoteESP8266
*/

#include <Arduino.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <IRremoteESP8266.h>
#include <IRsend.h>
#include <IRrecv.h>
#include <IRutils.h>

// ---------------------------
// Hardware pins (ESP8266 NodeMCU labels in comments)
// ---------------------------
static const uint8_t ONE_WIRE_PIN = 5;   // D1 (GPIO5)
static const uint8_t IR_TX_PIN = 4;      // D2 (GPIO4)
static const uint8_t IR_RX_PIN = 14;     // D5 (GPIO14), optional debug receive

// Set true if you wired KY-022 and want to watch received IR in serial monitor.
static const bool USE_IR_RX_DEBUG = false;

// ---------------------------
// Control settings
// ---------------------------
float targetTempC = 22.0f;
float deadbandC = 0.3f;
unsigned long sampleIntervalMs = 5000UL;
unsigned long minCommandGapMs = 45000UL;

int assumedFanLevel = 2;   // 1..4
int assumedPumpLevel = 2;  // 1..4

bool enableFanControl = true;
bool enablePumpControl = true;
bool autoModeEnabled = false;  // Start false for safe commissioning.

// ---------------------------
// Learned IR code placeholders
// Replace these arrays with your Flipper-converted raw timings.
// ---------------------------
const uint16_t RAW_POWER_TOGGLE[] = {9000, 4500, 560, 560};
const size_t RAW_POWER_TOGGLE_LEN = sizeof(RAW_POWER_TOGGLE) / sizeof(uint16_t);

const uint16_t RAW_FAN_CYCLE[] = {9000, 4500, 560, 1690};
const size_t RAW_FAN_CYCLE_LEN = sizeof(RAW_FAN_CYCLE) / sizeof(uint16_t);

const uint16_t RAW_PUMP_CYCLE[] = {9000, 4500, 560, 560, 560, 560};
const size_t RAW_PUMP_CYCLE_LEN = sizeof(RAW_PUMP_CYCLE) / sizeof(uint16_t);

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
IRrecv irrecv(IR_RX_PIN, 1024, 15, true);
decode_results results;

unsigned long lastSampleMs = 0;
unsigned long lastCommandMs = 0;
String serialLine;

void printHelp() {
  Serial.println();
  Serial.println("Commands:");
  Serial.println("  help     -> show commands");
  Serial.println("  status   -> print current config/state");
  Serial.println("  pwr      -> send power toggle");
  Serial.println("  f1..f4   -> set fan level");
  Serial.println("  p1..p4   -> set pump level");
  Serial.println("  a1       -> auto mode ON");
  Serial.println("  a0       -> auto mode OFF");
  Serial.println("  t22.5    -> set target temp C");
  Serial.println();
}

void printStatus() {
  Serial.print("[STATUS] targetTempC=");
  Serial.print(targetTempC, 2);
  Serial.print(" deadbandC=");
  Serial.print(deadbandC, 2);
  Serial.print(" auto=");
  Serial.print(autoModeEnabled ? "ON" : "OFF");
  Serial.print(" fan=");
  Serial.print(assumedFanLevel);
  Serial.print(" pump=");
  Serial.println(assumedPumpLevel);
}

void sendRaw(const uint16_t *raw, size_t rawLen) {
  if (raw == nullptr || rawLen == 0) return;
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

  int targetFan = constrain(assumedFanLevel + step, 1, 4);
  int targetPump = constrain(assumedPumpLevel + step, 1, 4);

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

void handleCommand(const String &cmdRaw) {
  String cmd = cmdRaw;
  cmd.trim();
  cmd.toLowerCase();
  if (cmd.length() == 0) return;

  if (cmd == "help") {
    printHelp();
    return;
  }
  if (cmd == "status") {
    printStatus();
    return;
  }
  if (cmd == "pwr") {
    sendRaw(RAW_POWER_TOGGLE, RAW_POWER_TOGGLE_LEN);
    Serial.println("[CMD] Power toggle sent.");
    return;
  }
  if (cmd == "a1") {
    autoModeEnabled = true;
    Serial.println("[CMD] Auto mode ON.");
    return;
  }
  if (cmd == "a0") {
    autoModeEnabled = false;
    Serial.println("[CMD] Auto mode OFF.");
    return;
  }
  if (cmd.length() == 2 && cmd[0] == 'f' && isDigit(cmd[1])) {
    int lvl = cmd[1] - '0';
    setFanLevel(lvl);
    Serial.print("[CMD] Fan set to ");
    Serial.println(assumedFanLevel);
    return;
  }
  if (cmd.length() == 2 && cmd[0] == 'p' && isDigit(cmd[1])) {
    int lvl = cmd[1] - '0';
    setPumpLevel(lvl);
    Serial.print("[CMD] Pump set to ");
    Serial.println(assumedPumpLevel);
    return;
  }
  if (cmd[0] == 't' && cmd.length() >= 2) {
    float maybe = cmd.substring(1).toFloat();
    if (maybe > 0.0f && maybe < 60.0f) {
      targetTempC = maybe;
      Serial.print("[CMD] targetTempC=");
      Serial.println(targetTempC, 2);
      return;
    }
  }

  Serial.print("[CMD] Unknown command: ");
  Serial.println(cmdRaw);
}

void pollSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialLine.length() > 0) {
        handleCommand(serialLine);
        serialLine = "";
      }
    } else if (serialLine.length() < 80) {
      serialLine += c;
    }
  }
}

void maybePrintIrRx() {
  if (!USE_IR_RX_DEBUG) return;
  if (irrecv.decode(&results)) {
    Serial.print("[IRRX] protocol=");
    Serial.print(typeToString(results.decode_type));
    Serial.print(" bits=");
    Serial.print(results.bits);
    Serial.print(" value=0x");
    Serial.println(uint64ToString(results.value, 16));
    irrecv.resume();
  }
}

void setup() {
  Serial.begin(115200);
  delay(250);

  sensors.begin();
  irsend.begin();
  if (USE_IR_RX_DEBUG) irrecv.enableIRIn();

  Serial.println("One Sixteenth Sleep controller (ESP8266) booted.");
  Serial.println("IMPORTANT: Set B10 manually to baseline levels before auto mode.");
  printStatus();
  printHelp();
}

void loop() {
  pollSerialCommands();
  maybePrintIrRx();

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

  if (!autoModeEnabled) return;

  if (now - lastCommandMs < minCommandGapMs) {
    Serial.println("[CTRL] Waiting for command gap timer.");
    return;
  }

  applyControl(tempC);
  lastCommandMs = now;
}
