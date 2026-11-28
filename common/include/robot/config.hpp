#pragma once

#include <cmath>
#include <cstdint>
#include <limits>

#include "robot/types.hpp"

namespace robot {

constexpr int kUnassignedGpio = -1;
constexpr double kUnknownValue = std::numeric_limits<double>::quiet_NaN();

struct PIDConfig {
  double kp{kUnknownValue};
  double ki{kUnknownValue};
  double kd{kUnknownValue};
  double derivative_filter_hz{kUnknownValue};
  double output_min{kUnknownValue};
  double output_max{kUnknownValue};
  double integrator_min{kUnknownValue};
  double integrator_max{kUnknownValue};

  bool valid() const {
    return std::isfinite(kp) && std::isfinite(ki) && std::isfinite(kd) &&
           std::isfinite(derivative_filter_hz) && std::isfinite(output_min) &&
           std::isfinite(output_max) && std::isfinite(integrator_min) &&
           std::isfinite(integrator_max) && kp >= 0.0 && ki >= 0.0 &&
           kd >= 0.0 && derivative_filter_hz >= 0.0 &&
           output_min < output_max && integrator_min <= integrator_max;
  }
};

struct JointConfig {
  JointId id{JointId::J1};
  int step_gpio{kUnassignedGpio};
  int direction_gpio{kUnassignedGpio};
  int enable_gpio{kUnassignedGpio};
  int encoder_bus_channel{-1};
  double motor_step_angle_deg{kUnknownValue};
  double gear_ratio{kUnknownValue};
  double min_position_rad{kUnknownValue};
  double max_position_rad{kUnknownValue};
  double encoder_offset_rad{kUnknownValue};
  double max_step_rate_hz{kUnknownValue};
  bool direction_inverted{false};
  bool enable_active_low{true};
  PIDConfig pid{};

  bool valid() const {
    return step_gpio >= 0 && direction_gpio >= 0 && enable_gpio >= 0 &&
           step_gpio != direction_gpio && step_gpio != enable_gpio &&
           direction_gpio != enable_gpio && encoder_bus_channel >= 0 &&
           std::isfinite(motor_step_angle_deg) && motor_step_angle_deg > 0.0 &&
           std::isfinite(gear_ratio) && gear_ratio > 0.0 &&
           std::isfinite(min_position_rad) && std::isfinite(max_position_rad) &&
           min_position_rad < max_position_rad &&
           std::isfinite(encoder_offset_rad) &&
           std::isfinite(max_step_rate_hz) && max_step_rate_hz > 0.0 &&
           pid.valid();
  }
};

struct HardwareConfig {
  int can_tx_gpio{kUnassignedGpio};
  int can_rx_gpio{kUnassignedGpio};
  std::uint32_t can_bitrate{0};  // 0: unresolved; 500000 is only proposed.
  int i2c_sda_gpio{kUnassignedGpio};
  int i2c_scl_gpio{kUnassignedGpio};
};

}  // namespace robot

