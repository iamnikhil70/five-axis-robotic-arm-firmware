#include <Arduino.h>
#define STEP_PIN 32
#define DIR_PIN 33
#define STEP_DELAY 5000
void setup() {
  Serial.begin(115200);
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, LOW);
  delay(3000);
  Serial.println("Motor B test started");
}
void moveMotor(int steps, bool direction) {
  digitalWrite(DIR_PIN, direction);
  delayMicroseconds(50);
  for (int i=0; i<steps; i++) {
    digitalWrite(STEP_PIN,HIGH); delayMicroseconds(STEP_DELAY);
    digitalWrite(STEP_PIN,LOW); delayMicroseconds(STEP_DELAY);
  }
}
void loop() {
  Serial.println("Motor B forward");
  moveMotor(200,HIGH); delay(2000);
  Serial.println("Motor B reverse");
  moveMotor(200,LOW); delay(2000);
}
