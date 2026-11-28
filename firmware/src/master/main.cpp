#include <Arduino.h>

void setup() {
  Serial.begin(115200);
  // Hardware configuration is intentionally unresolved. No output GPIO is
  // configured or enabled by this Phase 1 master stub.
  Serial.println("master: Phase 1 initialized; outputs disabled");
}

void loop() { delay(1000); }

