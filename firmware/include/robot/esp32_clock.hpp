#pragma once

#include <Arduino.h>

#include "robot/interfaces.hpp"

namespace robot {

class Esp32Clock final : public IClock {
 public:
  std::uint64_t nowMicros() const override { return esp_timer_get_time(); }
};

}  // namespace robot

