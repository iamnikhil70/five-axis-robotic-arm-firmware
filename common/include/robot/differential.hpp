#pragma once

#include <array>
#include <cmath>

#include "robot/config.hpp"

namespace robot {

struct DifferentialConfig {
  std::array<std::array<double, 2>, 2> matrix{{
      {{kUnknownValue, kUnknownValue}}, {{kUnknownValue, kUnknownValue}}}};
  std::array<double, 2> offset{{kUnknownValue, kUnknownValue}};

  bool valid() const {
    for (const auto& row : matrix)
      for (double value : row) if (!std::isfinite(value)) return false;
    return std::isfinite(offset[0]) && std::isfinite(offset[1]);
  }
};

inline bool mapWristJoints(const DifferentialConfig& config,
                           const std::array<double, 2>& joint_rad,
                           std::array<double, 2>& motor_rad) {
  if (!config.valid() || !std::isfinite(joint_rad[0]) ||
      !std::isfinite(joint_rad[1])) return false;
  for (std::size_t row = 0; row < 2; ++row)
    motor_rad[row] = config.matrix[row][0] * joint_rad[0] +
                     config.matrix[row][1] * joint_rad[1] + config.offset[row];
  return std::isfinite(motor_rad[0]) && std::isfinite(motor_rad[1]);
}

}  // namespace robot

