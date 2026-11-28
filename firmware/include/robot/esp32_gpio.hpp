#pragma once

#include <Arduino.h>

#include "robot/interfaces.hpp"

namespace robot {

class Esp32Gpio final : public IGpio {
 public:
  bool configureOutput(int gpio, bool initial_high) override {
    if (gpio < 0) return false;
    pinMode(gpio, OUTPUT);
    digitalWrite(gpio, initial_high ? HIGH : LOW);
    return true;
  }

  bool write(int gpio, bool high) override {
    if (gpio < 0) return false;
    digitalWrite(gpio, high ? HIGH : LOW);
    return true;
  }
};

}  // namespace robot

