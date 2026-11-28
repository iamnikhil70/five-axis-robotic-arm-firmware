#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

#include "robot/interfaces.hpp"

namespace robot {

struct StepDirConfig {
  int direction_gpio{-1};
  int enable_gpio{-1};
  bool direction_inverted{false};
  bool enable_active_low{true};
  double motor_step_angle_deg{std::numeric_limits<double>::quiet_NaN()};
  std::uint16_t microsteps{0};
  double gear_ratio{std::numeric_limits<double>::quiet_NaN()};
  double max_step_rate_hz{std::numeric_limits<double>::quiet_NaN()};

  bool valid() const {
    return direction_gpio >= 0 && enable_gpio >= 0 &&
           direction_gpio != enable_gpio &&
           std::isfinite(motor_step_angle_deg) && motor_step_angle_deg > 0.0 &&
           microsteps > 0 && std::isfinite(gear_ratio) && gear_ratio > 0.0 &&
           std::isfinite(max_step_rate_hz) && max_step_rate_hz > 0.0;
  }
};

class StepDirMotor {
 public:
  StepDirMotor(IGpio& gpio, IPulseGenerator& pulses, StepDirConfig config)
      : gpio_(gpio), pulses_(pulses), config_(config) {}

  bool begin() {
    initialized_ = false;
    enabled_ = false;
    pulses_.disable();
    if (!config_.valid()) return false;
    const bool disabled_level = config_.enable_active_low;
    if (!gpio_.configureOutput(config_.enable_gpio, disabled_level) ||
        !gpio_.configureOutput(config_.direction_gpio, false) ||
        !pulses_.begin()) return false;
    initialized_ = true;
    return true;
  }

  bool setEnabled(bool enabled) {
    if (!initialized_) return false;
    if (!enabled) pulses_.disable();
    const bool level = config_.enable_active_low ? !enabled : enabled;
    if (!gpio_.write(config_.enable_gpio, level)) return false;
    enabled_ = enabled;
    return true;
  }

  bool commandJointVelocity(double joint_velocity_rad_s) {
    if (!initialized_ || !enabled_) return false;
    if (!std::isfinite(joint_velocity_rad_s)) {
      pulses_.disable();
      last_step_rate_hz_ = 0.0;
      return false;
    }
    if (joint_velocity_rad_s == 0.0) {
      pulses_.disable();
      last_step_rate_hz_ = 0.0;
      return true;
    }
    const bool positive = joint_velocity_rad_s > 0.0;
    const bool direction_level = positive != config_.direction_inverted;
    if (!gpio_.write(config_.direction_gpio, direction_level)) {
      pulses_.disable();
      last_step_rate_hz_ = 0.0;
      return false;
    }
    const double motor_steps_per_revolution =
        360.0 / config_.motor_step_angle_deg * config_.microsteps;
    const double step_rate = std::abs(joint_velocity_rad_s) *
        config_.gear_ratio * motor_steps_per_revolution / kTwoPi;
    if (step_rate > config_.max_step_rate_hz ||
        !pulses_.setRateHz(step_rate)) {
      pulses_.disable();
      last_step_rate_hz_ = 0.0;
      return false;
    }
    last_step_rate_hz_ = step_rate;
    return true;
  }

  void disable() {
    pulses_.disable();
    if (initialized_) {
      const bool disabled_level = config_.enable_active_low;
      gpio_.write(config_.enable_gpio, disabled_level);
    }
    enabled_ = false;
    last_step_rate_hz_ = 0.0;
  }

  bool enabled() const { return enabled_; }
  double lastStepRateHz() const { return last_step_rate_hz_; }

 private:
  static constexpr double kTwoPi = 6.28318530717958647692;
  IGpio& gpio_;
  IPulseGenerator& pulses_;
  StepDirConfig config_;
  bool initialized_{false};
  bool enabled_{false};
  double last_step_rate_hz_{0.0};
};

}  // namespace robot

