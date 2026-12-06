// ZAV firmware — skeleton. Proves the toolchain works.
#include <Arduino.h>
#include "config.h"

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  delay(500);
  Serial.println("ZAV online. Zero angle, zero excuses.");
}

void loop() {
  digitalWrite(PIN_LED, !digitalRead(PIN_LED));
  Serial.printf("alive, uptime %lu ms\n", millis());
  delay(500);
}
