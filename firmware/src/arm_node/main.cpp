#include <Arduino.h>
#include <Wire.h>
#include <esp32-hal-rmt.h>

#include "robot/encoder_layout.hpp"
#include "robot/esp32_clock.hpp"
#include "robot/esp32_i2c_bus.hpp"
#include "robot/esp32_gpio.hpp"
#include "robot/esp32_rmt_pulse_generator.hpp"

namespace {
auto encoder_configs = robot::armEncoderPlaceholders();
static_assert(robot::kArmEncoderCount == 3, "arm node requires J1-J3 encoders");
}  // namespace

void setup() {
  Serial.begin(115200);
  // J1-J3 pins and validated safety inputs are unknown. Stay disabled.
  Serial.printf("arm_node: %u encoder channels unassigned; outputs disabled\n",
                static_cast<unsigned>(encoder_configs.size()));
}

void loop() { delay(1000); }

