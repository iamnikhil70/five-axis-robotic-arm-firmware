#include <Arduino.h>

void setup() {
  Serial.begin(115200);
  // J1-J3 pins and validated safety inputs are unknown. Stay disabled.
  Serial.println("arm_node: configuration incomplete; outputs disabled");
}

void loop() { delay(1000); }

