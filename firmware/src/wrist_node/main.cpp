#include <Arduino.h>

void setup() {
  Serial.begin(115200);
  // J4/J5 differential coefficients and pins are unknown. Stay disabled.
  Serial.println("wrist_node: configuration incomplete; outputs disabled");
}

void loop() { delay(1000); }

