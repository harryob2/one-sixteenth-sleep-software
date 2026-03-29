/*
  OneWire pin scanner for ESP32-C3
  - Scans likely GPIO pins for DS18B20 presence
  - Prints presence pulse + discovered OneWire addresses

  Library:
  - OneWire
*/

#include <Arduino.h>
#include <OneWire.h>

// Commonly available pins on ESP32-C3 mini boards.
// We skip USB D-/D+ pins to avoid disrupting USB serial.
static const uint8_t CANDIDATE_PINS[] = {4, 5, 6, 7, 8, 9, 10, 0, 1, 2, 3, 20, 21};

void printAddress(const uint8_t addr[8]) {
  for (int i = 0; i < 8; i++) {
    if (addr[i] < 0x10) Serial.print("0");
    Serial.print(addr[i], HEX);
    if (i < 7) Serial.print(":");
  }
}

void scanPin(uint8_t pin) {
  pinMode(pin, INPUT_PULLUP);
  delay(5);

  OneWire ow(pin);
  uint8_t addr[8];
  bool any = false;

  // Presence pulse check
  const uint8_t present = ow.reset();
  Serial.print("[PIN ");
  Serial.print(pin);
  Serial.print("] presence=");
  Serial.print(present ? "YES" : "NO");

  ow.reset_search();
  while (ow.search(addr)) {
    if (OneWire::crc8(addr, 7) != addr[7]) {
      Serial.print(" | BAD_CRC ");
      continue;
    }
    any = true;
    Serial.print(" | ROM=");
    printAddress(addr);
    Serial.print(" family=0x");
    if (addr[0] < 0x10) Serial.print("0");
    Serial.print(addr[0], HEX);
  }

  if (!any) Serial.print(" | no valid ROM found");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println();
  Serial.println("# one_wire_pin_scanner_esp32c3");
  Serial.println("# scanning candidate GPIO pins for DS18B20/OneWire devices...");
}

void loop() {
  for (size_t i = 0; i < sizeof(CANDIDATE_PINS); i++) {
    scanPin(CANDIDATE_PINS[i]);
    delay(100);
  }
  Serial.println("# scan complete; repeating in 5s");
  delay(5000);
}

