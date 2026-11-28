#include <Arduino.h>
#include <Wire.h>
#include <esp32-hal-rmt.h>
#include <driver/twai.h>

#include "robot/arm_controller.hpp"
#include "robot/encoder_layout.hpp"
#include "robot/esp32_clock.hpp"
#include "robot/esp32_i2c_bus.hpp"
#include "robot/esp32_gpio.hpp"
#include "robot/esp32_rmt_pulse_generator.hpp"
#include "robot/esp32_twai_can.hpp"

namespace {
auto encoder_configs = robot::armEncoderPlaceholders();
static_assert(robot::kArmEncoderCount == 3, "arm node requires J1-J3 encoders");
std::uint32_t next_status_ms = 0;
}  // namespace

void setup() {
  Serial.begin(115200);
  // J1-J3 pins and validated safety inputs are unknown. Stay disabled.
  Serial.printf("arm_node: %u encoder channels unassigned; outputs disabled\n",
                static_cast<unsigned>(encoder_configs.size()));
}

void loop() {
  // The production ArmController::tick() is nonblocking and belongs here once
  // verified pins and constants are supplied. Keep this placeholder nonblocking.
  const auto now = millis();
  if (static_cast<std::int32_t>(now - next_status_ms) >= 0) {
    next_status_ms = now + 1000;
    Serial.println("arm_node: still disabled; hardware configuration required");
  }
}

