/*
  One Sixteenth Sleep ESP32-C3 controller
  - Reads DS18B20 water temperature
  - Sends Adamson B10 IR commands (from Flipper capture)
  - Exposes serial command API for dashboard/manual control
  - Optional auto mode: target water temp drives fan speed/cycle state model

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

// Hardware pins
static const uint8_t ONE_WIRE_PIN = 4;   // DS18B20 DATA
static const uint8_t IR_TX_PIN = 0;      // KY-005 S
static const uint8_t IR_RX_PIN = 2;      // KY-022 OUT (debug receive)

// B10 IR codes captured from Flipper (/ext/infrared/Remote.ir)
// protocol: NECext, address: 4C4D
static const uint16_t IR_B10_ADDR = 0x4C4D;
static const uint16_t IR_B10_POWER_CMD = 0x47B8;
static const uint16_t IR_B10_FAN_SPEED_CMD = 0x45BA;
static const uint16_t IR_B10_FAN_CYCLE_CMD = 0x16E9;
// Learned remote power variant observed on ESP RX decode:
// IRRX,NEC (Repeat),0x32B2E21D,32
// This corresponds to address/command swapped at encode layer.
static const uint16_t IR_B10_POWER_LEARNED_ADDR = 0x4D4C;
static const uint16_t IR_B10_POWER_LEARNED_CMD = 0xB847;
static const uint16_t IR_B10_FAN_SPEED_LEARNED_CMD = 0xBA45;
static const uint16_t IR_B10_FAN_CYCLE_LEARNED_CMD = 0xE916;
static const uint16_t IR_NEC_REPEAT_COUNT = 0;   // each frame send repeat count
static const unsigned long IR_BURST_MS = 2000UL; // transmit for 2 seconds per click
static const uint16_t IR_BURST_GAP_MS = 85;      // inter-frame spacing

// Timings
static const unsigned long SAMPLE_INTERVAL_MS = 5000UL;
static const unsigned long AUTO_IR_GAP_MS = 15000UL;

OneWire oneWire(ONE_WIRE_PIN);
DallasTemperature sensors(&oneWire);
IRsend irsend(IR_TX_PIN);
IRrecv irrecv(IR_RX_PIN, 1024, 15, true);
decode_results irResults;

DeviceAddress sensorAddress = {0};
bool sensorFound = false;

// Runtime state model (must be manually synced if hardware remote used)
bool powerOn = true;
uint8_t fanSpeed = 3;  // 1..4
uint8_t fanCycle = 3;  // 1..4
bool autoMode = false;
float targetTempC = 20.0f;

// Runtime-tunable learned transmit profile used by power + fan learned commands.
uint8_t powerLearnedFrames = 1;
uint8_t powerLearnedRepeat = 2;
uint16_t powerLearnedGapMs = 45;

float lastTempC = NAN;
uint32_t sampleCount = 0;
unsigned long lastSampleMs = 0;
unsigned long lastAutoIrMs = 0;

String serialBuf;

void printDeviceAddress(const DeviceAddress addr) {
  for (int i = 0; i < 8; i++) {
    if (addr[i] < 0x10) Serial.print("0");
    Serial.print(addr[i], HEX);
    if (i < 7) Serial.print(":");
  }
}

bool initSensorOnConfiguredPin(bool verbose) {
  pinMode(ONE_WIRE_PIN, INPUT_PULLUP);
  sensors.begin();
  sensorFound = sensors.getAddress(sensorAddress, 0);
  if (sensorFound) sensors.setResolution(sensorAddress, 12);

  if (verbose) {
    if (sensorFound) {
      Serial.print("# sensor_found pin=");
      Serial.print(ONE_WIRE_PIN);
      Serial.print(" rom=");
      printDeviceAddress(sensorAddress);
      Serial.println();
    } else {
      Serial.println("# sensor_not_found on configured pin");
    }
  }
  return sensorFound;
}

void scanSensorPins() {
  // Candidate GPIOs commonly exposed on ESP32-C3 mini + expansion boards.
  static const uint8_t kPins[] = {4, 3, 5, 6, 7, 8, 9, 10, 20, 21};
  bool anyFound = false;

  for (uint8_t i = 0; i < (sizeof(kPins) / sizeof(kPins[0])); i++) {
    const uint8_t pin = kPins[i];
    pinMode(pin, INPUT_PULLUP);
    delay(2);

    OneWire probeBus(pin);
    DallasTemperature probeSensor(&probeBus);
    DeviceAddress addr = {0};
    probeSensor.begin();
    const bool found = probeSensor.getAddress(addr, 0);

    Serial.print("SCAN,SENSOR,pin=");
    Serial.print(pin);
    Serial.print(",found=");
    Serial.print(found ? 1 : 0);
    if (found) {
      anyFound = true;
      Serial.print(",rom=");
      printDeviceAddress(addr);
    }
    Serial.println();
  }

  if (!anyFound) Serial.println("SCAN,SENSOR,none_found");
}

void runIrRxProbe(uint32_t durationMs) {
  if (durationMs < 50) durationMs = 50;
  if (durationMs > 10000) durationMs = 10000;

  // Pause decoder and force pull-up so the probe can detect hard-low faults.
  irrecv.disableIRIn();
  pinMode(IR_RX_PIN, INPUT_PULLUP);
  delay(2);

  const uint32_t startUs = micros();
  const uint32_t durationUs = durationMs * 1000UL;

  uint8_t prev = (uint8_t)digitalRead(IR_RX_PIN);
  uint8_t first = prev;
  uint32_t lastEdgeUs = startUs;
  uint32_t samples = 0;
  uint32_t edges = 0;
  uint32_t lowSamples = 0;
  uint32_t highSamples = 0;
  uint32_t longestLowUs = 0;
  uint32_t longestHighUs = 0;

  while ((micros() - startUs) < durationUs) {
    const uint8_t v = (uint8_t)digitalRead(IR_RX_PIN);
    samples++;
    if (v == 0) lowSamples++;
    else highSamples++;

    if (v != prev) {
      const uint32_t nowUs = micros();
      const uint32_t runUs = nowUs - lastEdgeUs;
      if (prev == 0) {
        if (runUs > longestLowUs) longestLowUs = runUs;
      } else {
        if (runUs > longestHighUs) longestHighUs = runUs;
      }
      lastEdgeUs = nowUs;
      prev = v;
      edges++;
    }
  }

  Serial.print("IRPROBE,");
  Serial.print(durationMs);
  Serial.print(",samples=");
  Serial.print(samples);
  Serial.print(",edges=");
  Serial.print(edges);
  Serial.print(",low=");
  Serial.print(lowSamples);
  Serial.print(",high=");
  Serial.print(highSamples);
  Serial.print(",first=");
  Serial.print(first);
  Serial.print(",last=");
  Serial.print(prev);
  Serial.print(",longest_low_us=");
  Serial.print(longestLowUs);
  Serial.print(",longest_high_us=");
  Serial.println(longestHighUs);

  // Restore decoder after probe.
  irrecv.enableIRIn();
}

void runIrCarrierLoopback(uint32_t durationMs) {
  if (durationMs < 50) durationMs = 50;
  if (durationMs > 10000) durationMs = 10000;

  // Prepare RX probe side.
  irrecv.disableIRIn();
  pinMode(IR_RX_PIN, INPUT_PULLUP);
  delay(2);

  // Emit continuous 38kHz carrier on TX pin.
  ledcAttach(IR_TX_PIN, 38000, 8);
  ledcWrite(IR_TX_PIN, 128);
  delay(2);

  const uint32_t startUs = micros();
  const uint32_t durationUs = durationMs * 1000UL;

  uint8_t prev = (uint8_t)digitalRead(IR_RX_PIN);
  uint8_t first = prev;
  uint32_t samples = 0;
  uint32_t edges = 0;
  uint32_t lowSamples = 0;
  uint32_t highSamples = 0;

  while ((micros() - startUs) < durationUs) {
    const uint8_t v = (uint8_t)digitalRead(IR_RX_PIN);
    samples++;
    if (v == 0) lowSamples++;
    else highSamples++;
    if (v != prev) {
      prev = v;
      edges++;
    }
  }

  // Stop carrier and restore normal IR stack.
  ledcWrite(IR_TX_PIN, 0);
  ledcDetach(IR_TX_PIN);
  irsend.begin();
  irrecv.enableIRIn();

  Serial.print("IRLOOP,");
  Serial.print(durationMs);
  Serial.print(",samples=");
  Serial.print(samples);
  Serial.print(",edges=");
  Serial.print(edges);
  Serial.print(",low=");
  Serial.print(lowSamples);
  Serial.print(",high=");
  Serial.print(highSamples);
  Serial.print(",first=");
  Serial.print(first);
  Serial.print(",last=");
  Serial.println(prev);
}

bool parseBoolLike(const String& s, bool fallback) {
  String t = s;
  t.trim();
  t.toLowerCase();
  if (t == "1" || t == "on" || t == "true" || t == "yes") return true;
  if (t == "0" || t == "off" || t == "false" || t == "no") return false;
  return fallback;
}

uint8_t clampLevel(int v) {
  if (v < 1) return 1;
  if (v > 4) return 4;
  return (uint8_t)v;
}

uint8_t clampU8Range(int v, int lo, int hi) {
  if (v < lo) return (uint8_t)lo;
  if (v > hi) return (uint8_t)hi;
  return (uint8_t)v;
}

uint16_t clampU16Range(int v, int lo, int hi) {
  if (v < lo) return (uint16_t)lo;
  if (v > hi) return (uint16_t)hi;
  return (uint16_t)v;
}

uint8_t nextLevel(uint8_t current) {
  return (current >= 4) ? 1 : (current + 1);
}

int forwardSteps(uint8_t current, uint8_t target) {
  if (current == target) return 0;
  return (target + 4 - current) % 4;
}

int splitCsv(const String& s, String out[], int maxParts) {
  int count = 0;
  int start = 0;
  while (count < maxParts) {
    int comma = s.indexOf(',', start);
    if (comma < 0) {
      out[count++] = s.substring(start);
      break;
    }
    out[count++] = s.substring(start, comma);
    start = comma + 1;
  }
  for (int i = 0; i < count; i++) out[i].trim();
  return count;
}

void emitState(const char* reason) {
  Serial.print("STATE,");
  Serial.print(millis());
  Serial.print(",");
  Serial.print(powerOn ? 1 : 0);
  Serial.print(",");
  Serial.print(fanSpeed);
  Serial.print(",");
  Serial.print(fanCycle);
  Serial.print(",");
  Serial.print(autoMode ? 1 : 0);
  Serial.print(",");
  Serial.print(targetTempC, 3);
  Serial.print(",");
  if (isnan(lastTempC)) {
    Serial.print("nan");
  } else {
    Serial.print(lastTempC, 3);
  }
  Serial.print(",");
  Serial.print(sensorFound ? 1 : 0);
  Serial.print(",");
  Serial.println(reason);
}

void emitAck(const char* op, const char* msg) {
  Serial.print("ACK,");
  Serial.print(op);
  Serial.print(",");
  Serial.println(msg);
}

void emitErr(const char* op, const char* msg) {
  Serial.print("CMDERR,");
  Serial.print(op);
  Serial.print(",");
  Serial.println(msg);
}

void emitPowerLearnedCfg(const char* reason) {
  Serial.print("CFG,POWER_LEARNED,");
  Serial.print(powerLearnedFrames);
  Serial.print(",");
  Serial.print(powerLearnedRepeat);
  Serial.print(",");
  Serial.print(powerLearnedGapMs);
  Serial.print(",reason=");
  Serial.println(reason);
}

void sendIrCodeCustom(
  uint16_t address,
  uint16_t command,
  const char* label,
  uint16_t repeatCount,
  uint16_t burstGapMs
) {
  // IRremoteESP8266 expects NEC frame ordering produced via encodeNEC().
  // Passing a pre-packed 32-bit value directly causes bit-reversed A/C fields.
  const uint32_t packed = irsend.encodeNEC(address, command);
  const unsigned long startMs = millis();
  uint16_t frames = 0;

  while (millis() - startMs < IR_BURST_MS) {
    irsend.sendNEC(packed, 32, repeatCount);
    frames++;
    delay(burstGapMs);
  }

  Serial.print("IRTX,");
  Serial.print(label);
  Serial.print(",proto=NECext");
  Serial.print(",addr=0x");
  Serial.print(address, HEX);
  Serial.print(",cmd=0x");
  Serial.print(command, HEX);
  Serial.print(",packed=0x");
  Serial.print(packed, HEX);
  Serial.print(",frames=");
  Serial.print(frames);
  Serial.print(",burst_ms=");
  Serial.println(IR_BURST_MS);
}

void sendIrCode(uint16_t address, uint16_t command, const char* label) {
  sendIrCodeCustom(address, command, label, IR_NEC_REPEAT_COUNT, IR_BURST_GAP_MS);
}

void doPowerToggle() {
  sendIrCode(IR_B10_ADDR, IR_B10_POWER_CMD, "POWER");
  powerOn = !powerOn;
}

void doPowerLearned() {
  const uint32_t packed = irsend.encodeNEC(IR_B10_POWER_LEARNED_ADDR, IR_B10_POWER_LEARNED_CMD);
  for (uint8_t i = 0; i < powerLearnedFrames; i++) {
    irsend.sendNEC(packed, 32, powerLearnedRepeat);
    if (i + 1 < powerLearnedFrames) delay(powerLearnedGapMs);
  }
  Serial.print("IRTX,POWER_LEARNED,proto=NECext,addr=0x");
  Serial.print(IR_B10_POWER_LEARNED_ADDR, HEX);
  Serial.print(",cmd=0x");
  Serial.print(IR_B10_POWER_LEARNED_CMD, HEX);
  Serial.print(",packed=0x");
  Serial.print(packed, HEX);
  Serial.print(",frames=");
  Serial.print(powerLearnedFrames);
  Serial.print(",repeat=");
  Serial.print(powerLearnedRepeat);
  Serial.print(",gap_ms=");
  Serial.print(powerLearnedGapMs);
  Serial.println(",burst_ms=custom");
  powerOn = !powerOn;
}

void doFanSpeedLearned() {
  const uint32_t packed = irsend.encodeNEC(IR_B10_POWER_LEARNED_ADDR, IR_B10_FAN_SPEED_LEARNED_CMD);
  for (uint8_t i = 0; i < powerLearnedFrames; i++) {
    irsend.sendNEC(packed, 32, powerLearnedRepeat);
    if (i + 1 < powerLearnedFrames) delay(powerLearnedGapMs);
  }
  Serial.print("IRTX,FAN_SPEED_LEARNED,proto=NECext,addr=0x");
  Serial.print(IR_B10_POWER_LEARNED_ADDR, HEX);
  Serial.print(",cmd=0x");
  Serial.print(IR_B10_FAN_SPEED_LEARNED_CMD, HEX);
  Serial.print(",packed=0x");
  Serial.print(packed, HEX);
  Serial.print(",frames=");
  Serial.print(powerLearnedFrames);
  Serial.print(",repeat=");
  Serial.print(powerLearnedRepeat);
  Serial.print(",gap_ms=");
  Serial.print(powerLearnedGapMs);
  Serial.println(",burst_ms=custom");
  fanSpeed = nextLevel(fanSpeed);
}

void doFanCycleLearned() {
  const uint32_t packed = irsend.encodeNEC(IR_B10_POWER_LEARNED_ADDR, IR_B10_FAN_CYCLE_LEARNED_CMD);
  for (uint8_t i = 0; i < powerLearnedFrames; i++) {
    irsend.sendNEC(packed, 32, powerLearnedRepeat);
    if (i + 1 < powerLearnedFrames) delay(powerLearnedGapMs);
  }
  Serial.print("IRTX,FAN_CYCLE_LEARNED,proto=NECext,addr=0x");
  Serial.print(IR_B10_POWER_LEARNED_ADDR, HEX);
  Serial.print(",cmd=0x");
  Serial.print(IR_B10_FAN_CYCLE_LEARNED_CMD, HEX);
  Serial.print(",packed=0x");
  Serial.print(packed, HEX);
  Serial.print(",frames=");
  Serial.print(powerLearnedFrames);
  Serial.print(",repeat=");
  Serial.print(powerLearnedRepeat);
  Serial.print(",gap_ms=");
  Serial.print(powerLearnedGapMs);
  Serial.println(",burst_ms=custom");
  fanCycle = nextLevel(fanCycle);
}

void doFanSpeedStep() {
  sendIrCode(IR_B10_ADDR, IR_B10_FAN_SPEED_CMD, "FAN_SPEED");
  fanSpeed = nextLevel(fanSpeed);
}

void doFanCycleStep() {
  sendIrCode(IR_B10_ADDR, IR_B10_FAN_CYCLE_CMD, "FAN_CYCLE");
  fanCycle = nextLevel(fanCycle);
}

void setFanSpeedLevel(uint8_t target) {
  int steps = forwardSteps(fanSpeed, target);
  for (int i = 0; i < steps; i++) {
    doFanSpeedLearned();
    delay(180);
  }
}

void setFanCycleLevel(uint8_t target) {
  int steps = forwardSteps(fanCycle, target);
  for (int i = 0; i < steps; i++) {
    doFanCycleLearned();
    delay(180);
  }
}

bool refreshTemperature() {
  if (!sensorFound) {
    lastTempC = NAN;
    return false;
  }

  sensors.requestTemperaturesByAddress(sensorAddress);
  const float t = sensors.getTempC(sensorAddress);
  if (t == DEVICE_DISCONNECTED_C) {
    lastTempC = NAN;
    return false;
  }

  lastTempC = t;
  return true;
}

void emitTempSample() {
  const unsigned long now = millis();
  if (isnan(lastTempC)) {
    Serial.print("ERR,");
    Serial.print(sampleCount++);
    Serial.print(",");
    Serial.print(now);
    Serial.println(",SENSOR_NOT_FOUND");
  } else {
    Serial.print("LOG,");
    Serial.print(sampleCount++);
    Serial.print(",");
    Serial.print(now);
    Serial.print(",");
    Serial.println(lastTempC, 3);
  }
}

uint8_t desiredLevelFromTemp(float tempC, float targetC) {
  float delta = tempC - targetC;
  if (delta <= 0.10f) return 1;
  if (delta > 2.50f) return 4;
  if (delta > 1.20f) return 3;
  if (delta > 0.40f) return 2;
  return 1;
}

void autoControlTick() {
  if (!autoMode || isnan(lastTempC)) return;
  const unsigned long now = millis();
  if (now - lastAutoIrMs < AUTO_IR_GAP_MS) return;

  if (!powerOn) {
    doPowerLearned();
    lastAutoIrMs = now;
    emitState("auto_power_on_for_control");
    return;
  }

  // User policy:
  // - Water temp above target  => set both fan speed + fan cycle to level 1.
  // - Water temp at/below target => set both fan speed + fan cycle to level 4.
  const uint8_t desired = (lastTempC > targetTempC) ? 1 : 4;
  bool changed = false;
  if (fanSpeed != desired) {
    setFanSpeedLevel(desired);
    changed = true;
  }
  if (fanCycle != desired) {
    setFanCycleLevel(desired);
    changed = true;
  }
  if (changed) {
    lastAutoIrMs = now;
    if (desired == 1) {
      emitState("auto_set_speed_cycle_1_above_target");
    } else {
      emitState("auto_set_speed_cycle_4_at_or_below_target");
    }
  }
}

void disableAutoForManualControl(const char* source) {
  if (autoMode) {
    autoMode = false;
    Serial.print("AUTO,OFF,manual=");
    Serial.println(source);
  }
}

void processCmd(const String& line) {
  String parts[8];
  const int n = splitCsv(line, parts, 8);
  if (n < 2) return;
  if (parts[0] != "CMD") return;

  const String op = parts[1];

  if (op == "PING") {
    emitAck("PING", "OK");
    emitState("ping");
    return;
  }

  if (op == "STATE") {
    emitState("state_req");
    return;
  }

  if (op == "SENSOR_RESCAN") {
    initSensorOnConfiguredPin(true);
    refreshTemperature();
    emitTempSample();
    emitAck("SENSOR_RESCAN", sensorFound ? "FOUND" : "NOT_FOUND");
    emitState("sensor_rescan");
    return;
  }

  if (op == "SENSOR_SCAN") {
    scanSensorPins();
    emitAck("SENSOR_SCAN", "DONE");
    return;
  }

  if (op == "IRRX_PROBE") {
    uint32_t ms = 1000;
    if (n >= 3) ms = (uint32_t)parts[2].toInt();
    runIrRxProbe(ms);
    emitAck("IRRX_PROBE", "OK");
    return;
  }

  if (op == "IR_LOOPBACK") {
    uint32_t ms = 1000;
    if (n >= 3) ms = (uint32_t)parts[2].toInt();
    runIrCarrierLoopback(ms);
    emitAck("IR_LOOPBACK", "OK");
    return;
  }

  if (op == "POWER_TOGGLE") {
    disableAutoForManualControl("POWER_TOGGLE");
    doPowerToggle();
    emitAck("POWER_TOGGLE", "OK");
    emitState("manual_power_toggle");
    return;
  }

  if (op == "POWER_LEARNED") {
    disableAutoForManualControl("POWER_LEARNED");
    doPowerLearned();
    emitAck("POWER_LEARNED", "OK");
    emitState("manual_power_learned");
    return;
  }

  if (op == "POWER_LEARNED_CFG") {
    if (n >= 5) {
      powerLearnedFrames = clampU8Range(parts[2].toInt(), 1, 40);
      powerLearnedRepeat = clampU8Range(parts[3].toInt(), 0, 6);
      powerLearnedGapMs = clampU16Range(parts[4].toInt(), 5, 1000);
      emitAck("POWER_LEARNED_CFG", "OK");
      emitPowerLearnedCfg("updated");
      emitState("power_learned_cfg_updated");
      return;
    }
    emitAck("POWER_LEARNED_CFG", "CURRENT");
    emitPowerLearnedCfg("query");
    return;
  }

  if (op == "FAN_SPEED_STEP") {
    disableAutoForManualControl("FAN_SPEED_STEP");
    doFanSpeedStep();
    emitAck("FAN_SPEED_STEP", "OK");
    emitState("manual_fan_speed_step");
    return;
  }

  if (op == "FAN_SPEED_LEARNED") {
    disableAutoForManualControl("FAN_SPEED_LEARNED");
    doFanSpeedLearned();
    emitAck("FAN_SPEED_LEARNED", "OK");
    emitState("manual_fan_speed_learned");
    return;
  }

  if (op == "FAN_CYCLE_STEP") {
    disableAutoForManualControl("FAN_CYCLE_STEP");
    doFanCycleStep();
    emitAck("FAN_CYCLE_STEP", "OK");
    emitState("manual_fan_cycle_step");
    return;
  }

  if (op == "FAN_CYCLE_LEARNED") {
    disableAutoForManualControl("FAN_CYCLE_LEARNED");
    doFanCycleLearned();
    emitAck("FAN_CYCLE_LEARNED", "OK");
    emitState("manual_fan_cycle_learned");
    return;
  }

  if (op == "SET_FAN_SPEED" && n >= 3) {
    disableAutoForManualControl("SET_FAN_SPEED");
    int target = parts[2].toInt();
    setFanSpeedLevel(clampLevel(target));
    emitAck("SET_FAN_SPEED", "OK");
    emitState("manual_set_fan_speed");
    return;
  }

  if (op == "SET_FAN_CYCLE" && n >= 3) {
    disableAutoForManualControl("SET_FAN_CYCLE");
    int target = parts[2].toInt();
    setFanCycleLevel(clampLevel(target));
    emitAck("SET_FAN_CYCLE", "OK");
    emitState("manual_set_fan_cycle");
    return;
  }

  if (op == "SET_STATE" && n >= 5) {
    powerOn = parseBoolLike(parts[2], powerOn);
    fanSpeed = clampLevel(parts[3].toInt());
    fanCycle = clampLevel(parts[4].toInt());
    emitAck("SET_STATE", "OK");
    emitState("state_synced_no_ir");
    return;
  }

  if (op == "TARGET" && n >= 3) {
    targetTempC = parts[2].toFloat();
    emitAck("TARGET", "OK");
    emitState("target_updated");
    return;
  }

  if (op == "AUTO" && n >= 3) {
    String mode = parts[2];
    mode.toUpperCase();
    if (mode == "ON") {
      autoMode = true;
      if (n >= 4) targetTempC = parts[3].toFloat();
      emitAck("AUTO", "ON");
      emitState("auto_enabled");
      return;
    }
    if (mode == "OFF") {
      autoMode = false;
      emitAck("AUTO", "OFF");
      emitState("auto_disabled");
      return;
    }
  }

  emitErr("UNKNOWN", line.c_str());
}

void processSerialInput() {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialBuf.length() > 0) {
        processCmd(serialBuf);
        serialBuf = "";
      }
      continue;
    }
    if (serialBuf.length() < 180) serialBuf += c;
  }
}

void processIrRxDebug() {
  if (irrecv.decode(&irResults)) {
    Serial.print("IRRX,");
    Serial.print(typeToString(irResults.decode_type, true));
    Serial.print(",");
    Serial.print(resultToHexidecimal(&irResults));
    Serial.print(",");
    Serial.println(irResults.bits);
    irrecv.resume();
  }
}

void setupSensor() {
  initSensorOnConfiguredPin(true);
}

void setup() {
  Serial.begin(115200);
  delay(450);

  Serial.println("# one_sixteenth_sleep_esp32c3_controller");
  Serial.println("# CMD API ready");

  setupSensor();
  irsend.begin();
  irrecv.enableIRIn();

  refreshTemperature();
  emitTempSample();
  emitPowerLearnedCfg("boot");
  emitState("boot");
  lastSampleMs = millis();
}

void loop() {
  processSerialInput();

  const unsigned long now = millis();
  if (now - lastSampleMs >= SAMPLE_INTERVAL_MS) {
    refreshTemperature();
    emitTempSample();
    emitState("sample");
    lastSampleMs = now;
  }

  autoControlTick();
  processIrRxDebug();
}
