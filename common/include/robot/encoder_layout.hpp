#pragma once

#include <array>

#include "robot/as5600.hpp"

namespace robot {

constexpr std::size_t kArmEncoderCount = 3;
constexpr std::size_t kWristEncoderCount = 2;

template <std::size_t N>
bool validateEncoderLayout(const std::array<As5600Config, N>& configs) {
  for (std::size_t i = 0; i < N; ++i) {
    if (!configs[i].valid()) return false;
    for (std::size_t j = i + 1; j < N; ++j) {
      if (configs[i].multiplexer_address == configs[j].multiplexer_address &&
          configs[i].multiplexer_channel == configs[j].multiplexer_channel)
        return false;
    }
  }
  return true;
}

// Channels are deliberately unassigned. Set each to a unique verified TCA9548A
// channel in deployment configuration; all AS5600 devices use address 0x36.
inline std::array<As5600Config, kArmEncoderCount> armEncoderPlaceholders() {
  return {};
}

inline std::array<As5600Config, kWristEncoderCount> wristEncoderPlaceholders() {
  return {};
}

}  // namespace robot

