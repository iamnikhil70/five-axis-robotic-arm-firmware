#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "robot/interfaces.hpp"

namespace robot {

constexpr std::uint8_t kAs5600Address = 0x36;
constexpr std::uint8_t kTca9548aDefaultAddress = 0x70;
constexpr std::uint16_t kAs5600CountsPerTurn = 4096;
constexpr double kTwoPi = 6.28318530717958647692;

enum class EncoderReadStatus : std::uint8_t {
  Ok,
  NotInitialized,
  InvalidConfiguration,
  BusError,
  MagnetNotDetected,
  MagnetTooWeak,
  MagnetTooStrong,
  InvalidRawAngle,
  Stale
};

struct As5600Config {
  std::uint8_t sensor_address{kAs5600Address};
  std::uint8_t multiplexer_address{kTca9548aDefaultAddress};
  int multiplexer_channel{-1};
  double zero_offset_rad{0.0};
  int direction{1};
  std::uint64_t stale_timeout_us{100000};
  bool reject_weak_or_strong_magnet{true};

  bool valid() const {
    return sensor_address == kAs5600Address && multiplexer_channel >= 0 &&
           multiplexer_channel < 8 && std::isfinite(zero_offset_rad) &&
           (direction == 1 || direction == -1) && stale_timeout_us > 0 &&
           multiplexer_address >= 0x70 && multiplexer_address <= 0x77;
  }
};

struct I2cConfig {
  int sda_gpio{-1};
  int scl_gpio{-1};
  std::uint32_t frequency_hz{400000};

  bool valid() const {
    return sda_gpio >= 0 && scl_gpio >= 0 && sda_gpio != scl_gpio &&
           frequency_hz > 0;
  }
};

inline bool initializeI2c(II2cBus& bus, const I2cConfig& config) {
  return config.valid() &&
         bus.begin(config.sda_gpio, config.scl_gpio, config.frequency_hz);
}

struct EncoderReading {
  std::uint16_t raw_angle{0};
  double wrapped_radians{0.0};
  double position_radians{0.0};
  std::uint64_t timestamp_us{0};
  EncoderReadStatus status{EncoderReadStatus::NotInitialized};

  bool valid() const { return status == EncoderReadStatus::Ok; }
};

class Tca9548a {
 public:
  Tca9548a(II2cBus& bus, std::uint8_t address = kTca9548aDefaultAddress)
      : bus_(bus), address_(address) {}

  bool select(int channel) {
    if (channel < 0 || channel > 7 || address_ < 0x70 || address_ > 0x77)
      return false;
    const std::uint8_t mask = static_cast<std::uint8_t>(1U << channel);
    return bus_.write(address_, &mask, 1);
  }

  bool disableAll() {
    const std::uint8_t mask = 0;
    return bus_.write(address_, &mask, 1);
  }

 private:
  II2cBus& bus_;
  std::uint8_t address_;
};

class As5600Encoder final : public IEncoder {
 public:
  As5600Encoder(II2cBus& bus, IClock& clock, As5600Config config)
      : bus_(bus), clock_(clock), config_(config), mux_(bus, config.multiplexer_address) {}

  bool begin() override {
    initialized_ = false;
    have_angle_ = false;
    if (!config_.valid() || !mux_.select(config_.multiplexer_channel)) return false;
    std::uint8_t status = 0;
    if (!readRegister(kStatusRegister, &status, 1) ||
        sensorStatus(status) != EncoderReadStatus::Ok) return false;
    initialized_ = true;
    return true;
  }

  bool readPositionRad(double& position_rad) override {
    EncoderReading reading{};
    const auto status = read(reading);
    if (status != EncoderReadStatus::Ok) return false;
    position_rad = reading.position_radians;
    return true;
  }

  EncoderReadStatus read(EncoderReading& reading) {
    reading = {};
    if (!initialized_) return reading.status = EncoderReadStatus::NotInitialized;
    if (!mux_.select(config_.multiplexer_channel))
      return reading.status = EncoderReadStatus::BusError;
    std::uint8_t status_byte = 0;
    if (!readRegister(kStatusRegister, &status_byte, 1))
      return reading.status = EncoderReadStatus::BusError;
    const auto validity = sensorStatus(status_byte);
    if (validity != EncoderReadStatus::Ok) return reading.status = validity;
    std::uint8_t bytes[2]{};
    if (!readRegister(kRawAngleHighRegister, bytes, 2))
      return reading.status = EncoderReadStatus::BusError;
    if ((bytes[0] & 0xF0U) != 0)
      return reading.status = EncoderReadStatus::InvalidRawAngle;
    const auto raw = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(bytes[0]) << 8) | bytes[1]);
    if (raw >= kAs5600CountsPerTurn)
      return reading.status = EncoderReadStatus::InvalidRawAngle;

    if (!have_angle_) {
      unwrapped_counts_ = raw;
      previous_raw_ = raw;
      have_angle_ = true;
    } else {
      std::int32_t delta = static_cast<std::int32_t>(raw) - previous_raw_;
      if (delta > static_cast<std::int32_t>(kAs5600CountsPerTurn / 2))
        delta -= kAs5600CountsPerTurn;
      else if (delta < -static_cast<std::int32_t>(kAs5600CountsPerTurn / 2))
        delta += kAs5600CountsPerTurn;
      unwrapped_counts_ += delta;
      previous_raw_ = raw;
    }

    last_valid_us_ = clock_.nowMicros();
    reading.raw_angle = raw;
    reading.wrapped_radians = countsToRadians(raw);
    reading.position_radians = config_.direction *
        (countsToRadians(unwrapped_counts_) - config_.zero_offset_rad);
    reading.timestamp_us = last_valid_us_;
    reading.status = EncoderReadStatus::Ok;
    return reading.status;
  }

  bool isStale() const {
    return !have_angle_ || clock_.nowMicros() - last_valid_us_ > config_.stale_timeout_us;
  }

  EncoderReadStatus healthStatus() const {
    if (!initialized_) return EncoderReadStatus::NotInitialized;
    return isStale() ? EncoderReadStatus::Stale : EncoderReadStatus::Ok;
  }

  static double countsToRadians(std::int64_t counts) {
    return static_cast<double>(counts) * kTwoPi / kAs5600CountsPerTurn;
  }

 private:
  static constexpr std::uint8_t kStatusRegister = 0x0B;
  static constexpr std::uint8_t kRawAngleHighRegister = 0x0C;

  EncoderReadStatus sensorStatus(std::uint8_t status) const {
    if ((status & 0x20U) == 0) return EncoderReadStatus::MagnetNotDetected;
    if (config_.reject_weak_or_strong_magnet && (status & 0x10U) != 0)
      return EncoderReadStatus::MagnetTooWeak;
    if (config_.reject_weak_or_strong_magnet && (status & 0x08U) != 0)
      return EncoderReadStatus::MagnetTooStrong;
    return EncoderReadStatus::Ok;
  }

  bool readRegister(std::uint8_t reg, std::uint8_t* data, std::size_t length) {
    return bus_.writeRead(config_.sensor_address, &reg, 1, data, length);
  }

  II2cBus& bus_;
  IClock& clock_;
  As5600Config config_;
  Tca9548a mux_;
  bool initialized_{false};
  bool have_angle_{false};
  std::uint16_t previous_raw_{0};
  std::int64_t unwrapped_counts_{0};
  std::uint64_t last_valid_us_{0};
};

class As5600Calibration {
 public:
  bool addRawSample(std::uint16_t raw) {
    if (raw >= kAs5600CountsPerTurn) return false;
    const double angle = As5600Encoder::countsToRadians(raw);
    sin_sum_ += std::sin(angle);
    cos_sum_ += std::cos(angle);
    ++samples_;
    return true;
  }

  std::size_t sampleCount() const { return samples_; }

  bool zeroOffsetRadians(double known_position_rad, double& offset_rad) const {
    if (samples_ == 0 || !std::isfinite(known_position_rad)) return false;
    double mean = std::atan2(sin_sum_, cos_sum_);
    if (mean < 0.0) mean += kTwoPi;
    offset_rad = mean - known_position_rad;
    return std::isfinite(offset_rad);
  }

  static bool directionFromMovement(std::uint16_t start_raw,
                                    std::uint16_t end_raw,
                                    bool movement_was_positive,
                                    int& direction) {
    if (start_raw >= kAs5600CountsPerTurn ||
        end_raw >= kAs5600CountsPerTurn) return false;
    std::int32_t delta = static_cast<std::int32_t>(end_raw) - start_raw;
    if (delta > static_cast<std::int32_t>(kAs5600CountsPerTurn / 2))
      delta -= kAs5600CountsPerTurn;
    else if (delta < -static_cast<std::int32_t>(kAs5600CountsPerTurn / 2))
      delta += kAs5600CountsPerTurn;
    if (delta == 0 || std::abs(delta) == kAs5600CountsPerTurn / 2)
      return false;
    direction = ((delta > 0) == movement_was_positive) ? 1 : -1;
    return true;
  }

 private:
  double sin_sum_{0.0};
  double cos_sum_{0.0};
  std::size_t samples_{0};
};

}  // namespace robot

