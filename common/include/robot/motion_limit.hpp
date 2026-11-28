#pragma once

#include <algorithm>
#include <cmath>

namespace robot {

class VelocityAccelerationLimiter {
 public:
  VelocityAccelerationLimiter(double max_velocity_rad_s,
                              double max_acceleration_rad_s2)
      : max_velocity_(max_velocity_rad_s),
        max_acceleration_(max_acceleration_rad_s2) {}

  bool valid() const {
    return std::isfinite(max_velocity_) && max_velocity_ > 0.0 &&
           std::isfinite(max_acceleration_) && max_acceleration_ > 0.0;
  }

  void reset(double velocity_rad_s = 0.0) {
    velocity_ = std::isfinite(velocity_rad_s)
                    ? std::clamp(velocity_rad_s, -max_velocity_, max_velocity_)
                    : 0.0;
  }

  bool update(double requested_velocity_rad_s, double dt_s,
              double& limited_velocity_rad_s) {
    if (!valid() || !std::isfinite(requested_velocity_rad_s) ||
        !std::isfinite(dt_s) || dt_s <= 0.0) return false;
    const double velocity_target = std::clamp(
        requested_velocity_rad_s, -max_velocity_, max_velocity_);
    const double maximum_change = max_acceleration_ * dt_s;
    velocity_ += std::clamp(velocity_target - velocity_, -maximum_change,
                            maximum_change);
    limited_velocity_rad_s = velocity_;
    return true;
  }

 private:
  double max_velocity_;
  double max_acceleration_;
  double velocity_{0.0};
};

}  // namespace robot

