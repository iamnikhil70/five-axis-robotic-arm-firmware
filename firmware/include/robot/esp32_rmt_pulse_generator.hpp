#pragma once

#include <Arduino.h>
#include <esp32-hal-rmt.h>

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "robot/interfaces.hpp"

namespace robot {

// Nonblocking continuous STEP waveform using the ESP32 RMT peripheral.
// Exact usable rates depend on the selected board and RMT clock configuration.
class Esp32RmtPulseGenerator final : public IPulseGenerator {
 public:
  Esp32RmtPulseGenerator(int step_gpio, std::uint32_t rmt_tick_hz,
                         double minimum_pulse_width_us,
                         double maximum_step_rate_hz)
      : step_gpio_(step_gpio), tick_hz_(rmt_tick_hz),
        minimum_pulse_width_us_(minimum_pulse_width_us),
        maximum_step_rate_hz_(maximum_step_rate_hz) {}

  bool begin() override {
    active_ = false;
    if (step_gpio_ < 0 || tick_hz_ == 0 ||
        !std::isfinite(minimum_pulse_width_us_) ||
        minimum_pulse_width_us_ <= 0.0 ||
        !std::isfinite(maximum_step_rate_hz_) ||
        maximum_step_rate_hz_ <= 0.0) return false;
    if (!rmtInit(step_gpio_, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, tick_hz_))
      return false;
    if (!rmtSetEOT(step_gpio_, LOW)) return false;
    initialized_ = true;
    return true;
  }

  void disable() override {
    if (initialized_) {
      rmtWriteLooping(step_gpio_, nullptr, 0);
      digitalWrite(step_gpio_, LOW);
    }
    active_ = false;
  }

  bool setRateHz(double rate_hz) override {
    if (!initialized_ || !std::isfinite(rate_hz) || rate_hz < 0.0 ||
        rate_hz > maximum_step_rate_hz_) return false;
    if (rate_hz == 0.0) {
      disable();
      return true;
    }
    const auto period_ticks = static_cast<std::uint32_t>(
        std::llround(static_cast<double>(tick_hz_) / rate_hz));
    const auto minimum_high_ticks = static_cast<std::uint32_t>(std::max(
        1.0, std::ceil(minimum_pulse_width_us_ * tick_hz_ / 1000000.0)));
    if (period_ticks < minimum_high_ticks + 1 || period_ticks > 65534U)
      return false;
    const auto high_ticks = minimum_high_ticks;
    const auto low_ticks = period_ticks - high_ticks;
    if (high_ticks == 0 || low_ticks == 0 || high_ticks > 32767U ||
        low_ticks > 32767U) return false;
    symbol_.val = 0;
    symbol_.level0 = 1;
    symbol_.duration0 = high_ticks;
    symbol_.level1 = 0;
    symbol_.duration1 = low_ticks;
    rmtWriteLooping(step_gpio_, nullptr, 0);
    active_ = rmtWriteLooping(step_gpio_, &symbol_, 1);
    return active_;
  }

  bool enabled() const override { return active_; }

 private:
  int step_gpio_;
  std::uint32_t tick_hz_;
  double minimum_pulse_width_us_;
  double maximum_step_rate_hz_;
  bool initialized_{false};
  bool active_{false};
  rmt_data_t symbol_{};
};

}  // namespace robot

