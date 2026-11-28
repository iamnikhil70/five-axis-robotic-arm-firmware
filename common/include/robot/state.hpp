#pragma once

#include <cstdint>

namespace robot {

// Stable wire values for the proposed Phase 1 contract. Hardware transitions
// remain unverified and motion states do not enable an output by themselves.
enum class RobotState : std::uint8_t {
  Boot = 0x00,
  Initializing = 0x01,
  Disabled = 0x02,
  Ready = 0x03,
  Homing = 0x04,
  Active = 0x05,
  Stopping = 0x06,
  Fault = 0x07,
  EmergencyStop = 0x08,
  Invalid = 0xFF
};

constexpr bool isValidRobotState(RobotState state) {
  return static_cast<std::uint8_t>(state) <=
         static_cast<std::uint8_t>(RobotState::EmergencyStop);
}

}  // namespace robot

