#include <Arduino.h>
#include <Wire.h>
#include <esp32-hal-rmt.h>

#include "robot/encoder_layout.hpp"
#include "robot/esp32_clock.hpp"
#include "robot/esp32_i2c_bus.hpp"
#include "robot/esp32_gpio.hpp"
#include "robot/esp32_rmt_pulse_generator.hpp"

namespace {
auto encoder_configs = robot::wristEncoderPlaceholders();
static_assert(robot::kWristEncoderCount == 2, "wrist node requires J4-J5 encoders");
}  // namespace

void setup() {
  Serial.begin(115200);
  // J4/J5 differential coefficients and pins are unknown. Stay disabled.
  Serial.printf("wrist_node: %u encoder channels unassigned; outputs disabled\n",
                static_cast<unsigned>(encoder_configs.size()));
}

void loop() { delay(1000); }

