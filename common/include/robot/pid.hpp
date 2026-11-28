#pragma once

#include <algorithm>
#include <cmath>

#include "robot/config.hpp"

namespace robot {

// Portable calculation primitive only; scheduling, encoder acquisition and
// actuator authorization belong to later hardware phases.
class PIDController {
 public:
  explicit PIDController(PIDConfig config) : config_(config) {}

  bool valid() const { return config_.valid(); }
  void reset() { initialized_ = false; integral_ = 0.0; previous_measurement_ = 0.0; filtered_derivative_ = 0.0; }

  bool update(double setpoint, double measurement, double dt_s, double& output) {
    if (!valid() || !std::isfinite(setpoint) || !std::isfinite(measurement) ||
        !std::isfinite(dt_s) || dt_s <= 0.0) return false;
    const double error = setpoint - measurement;
    double derivative = 0.0;
    if (initialized_) derivative = -(measurement - previous_measurement_) / dt_s;
    if (config_.derivative_filter_hz > 0.0) {
      constexpr double kTwoPi = 6.28318530717958647692;
      const double alpha = (kTwoPi * config_.derivative_filter_hz * dt_s) /
                           (1.0 + kTwoPi * config_.derivative_filter_hz * dt_s);
      filtered_derivative_ += alpha * (derivative - filtered_derivative_);
    } else {
      filtered_derivative_ = derivative;
    }
    const double candidate_integral = std::clamp(
        integral_ + config_.ki * error * dt_s,
        config_.integrator_min, config_.integrator_max);
    const double unclamped = config_.kp * error + candidate_integral +
                             config_.kd * filtered_derivative_;
    output = std::clamp(unclamped, config_.output_min, config_.output_max);
    // Conditional integration prevents winding farther into saturation.
    if (unclamped == output || (unclamped > output && error < 0.0) ||
        (unclamped < output && error > 0.0)) integral_ = candidate_integral;
    previous_measurement_ = measurement;
    initialized_ = true;
    return true;
  }

  // Implements q_dot_ref + Kp*e + Ki*integral(e) - Kd*q_dot_measured.
  bool updateVelocityCommand(double position_error,
                             double measured_velocity_rad_s,
                             double velocity_reference_rad_s, double dt_s,
                             double& output) {
    if (!valid() || !std::isfinite(position_error) ||
        !std::isfinite(measured_velocity_rad_s) ||
        !std::isfinite(velocity_reference_rad_s) || !std::isfinite(dt_s) ||
        dt_s <= 0.0) return false;

    if (!initialized_) filtered_derivative_ = measured_velocity_rad_s;
    if (config_.derivative_filter_hz > 0.0) {
      constexpr double kTwoPi = 6.28318530717958647692;
      const double alpha = (kTwoPi * config_.derivative_filter_hz * dt_s) /
                           (1.0 + kTwoPi * config_.derivative_filter_hz * dt_s);
      filtered_derivative_ +=
          alpha * (measured_velocity_rad_s - filtered_derivative_);
    } else {
      filtered_derivative_ = measured_velocity_rad_s;
    }

    const double candidate_integral = std::clamp(
        integral_ + config_.ki * position_error * dt_s,
        config_.integrator_min, config_.integrator_max);
    const double unclamped = velocity_reference_rad_s +
                             config_.kp * position_error + candidate_integral -
                             config_.kd * filtered_derivative_;
    output = std::clamp(unclamped, config_.output_min, config_.output_max);
    if (unclamped == output || (unclamped > output && position_error < 0.0) ||
        (unclamped < output && position_error > 0.0))
      integral_ = candidate_integral;
    initialized_ = true;
    return true;
  }

  double integralTerm() const { return integral_; }
  double filteredMeasuredVelocity() const { return filtered_derivative_; }

 private:
  PIDConfig config_;
  bool initialized_{false};
  double integral_{0.0};
  double previous_measurement_{0.0};
  double filtered_derivative_{0.0};
};

}  // namespace robot

