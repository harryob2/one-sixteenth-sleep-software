#include <Arduino.h>

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("# heartbeat_start");
}

void loop() {
  static uint32_t n = 0;
  Serial.print("HB,");
  Serial.print(n++);
  Serial.print(",");
  Serial.println(millis());
  delay(1000);
}
