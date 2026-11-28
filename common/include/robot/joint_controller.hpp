#pragma once

#include <cmath>

#include "robot/config.hpp"
#include "robot/motion_limit.hpp"
#include "robot/pid.hpp"
#include "robot/step_dir_motor.hpp"

namespace robot {

enum class PositionErrorState { WithinTolerance, Tracking, FollowingError, Invalid };

class PositionErrorMonitor {
 public:
  PositionErrorMonitor(double tolerance_rad, double maximum_error_rad)
      : tolerance_(tolerance_rad), maximum_error_(maximum_error_rad) {}

  bool valid() const {
    return std::isfinite(tolerance_) && tolerance_ >= 0.0 &&
           std::isfinite(maximum_error_) && maximum_error_ > tolerance_;
  }

  PositionErrorState evaluate(double error_rad) const {
    if (!valid() || !std::isfinite(error_rad)) return PositionErrorState::Invalid;
    const double magnitude = std::abs(error_rad);
    if (magnitude > maximum_error_) return PositionErrorState::FollowingError;
    return magnitude <= tolerance_ ? PositionErrorState::WithinTolerance
                                   : PositionErrorState::Tracking;
  }

 private:
  double tolerance_;
  double maximum_error_;
};

struct JointReference {
  double position_rad{0.0};
  double velocity_rad_s{0.0};
};

struct JointControlResult {
  double position_error_rad{0.0};
  double requested_velocity_rad_s{0.0};
  double limited_velocity_rad_s{0.0};
  PositionErrorState error_state{PositionErrorState::Invalid};
  bool commanded{false};
};

class JointController {
 public:
  JointController(const JointConfig& config, StepDirMotor& motor)
      : config_(config), motor_(motor), pid_(config.pid),
        limiter_(config.max_velocity_rad_s, config.max_acceleration_rad_s2),
        error_monitor_(config.position_tolerance_rad,
                       config.max_following_error_rad) {}

  bool valid() const { return config_.valid() && error_monitor_.valid(); }

  bool begin() {
    active_ = false;
    pid_.reset();
    limiter_.reset();
    return valid() && motor_.begin();
  }

  bool setActive(bool active) {
    if (!valid()) return false;
    if (!active) {
      motor_.disable();
      pid_.reset();
      limiter_.reset();
      active_ = false;
      return true;
    }
    if (!motor_.setEnabled(true)) return false;
    active_ = true;
    return true;
  }

  bool update(const JointReference& reference, double measured_position_rad,
              double measured_velocity_rad_s, double dt_s,
              JointControlResult& result) {
    result = {};
    if (!active_ || !valid() || !std::isfinite(reference.position_rad) ||
        !std::isfinite(reference.velocity_rad_s) ||
        !std::isfinite(measured_position_rad) ||
        !std::isfinite(measured_velocity_rad_s)) {
      if (active_) faultStop();
      return false;
    }
    const double nominal_dt = 1.0 / config_.control_loop_hz;
    if (!std::isfinite(dt_s) || dt_s <= 0.0 || dt_s > 2.0 * nominal_dt) {
      faultStop();
      return false;
    }
    result.position_error_rad = reference.position_rad - measured_position_rad;
    result.error_state = error_monitor_.evaluate(result.position_error_rad);
    if (result.error_state == PositionErrorState::FollowingError ||
        result.error_state == PositionErrorState::Invalid) {
      faultStop();
      return false;
    }
    if (!pid_.updateVelocityCommand(
            result.position_error_rad, measured_velocity_rad_s,
            reference.velocity_rad_s, dt_s,
            result.requested_velocity_rad_s)) {
      faultStop();
      return false;
    }
    if (!limiter_.update(result.requested_velocity_rad_s, dt_s,
                         result.limited_velocity_rad_s)) {
      faultStop();
      return false;
    }
    result.commanded = motor_.commandJointVelocity(result.limited_velocity_rad_s);
    if (!result.commanded) {
      faultStop();
    }
    return result.commanded;
  }

  bool active() const { return active_; }

 private:
  void faultStop() {
    motor_.disable();
    active_ = false;
  }

  JointConfig config_;
  StepDirMotor& motor_;
  PIDController pid_;
  VelocityAccelerationLimiter limiter_;
  PositionErrorMonitor error_monitor_;
  bool active_{false};
};

}  // namespace robot

