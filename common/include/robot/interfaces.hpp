#pragma once

#include <cstdint>

#include "robot/types.hpp"

namespace robot {

class IClock {
 public:
  virtual ~IClock() = default;
  virtual std::uint64_t nowMicros() const = 0;
};

class ICanBus {
 public:
  virtual ~ICanBus() = default;
  virtual bool begin(std::uint32_t bitrate) = 0;
  virtual bool send(const CanFrame& frame) = 0;
  virtual bool receive(CanFrame& frame) = 0;
};

class II2cBus {
 public:
  virtual ~II2cBus() = default;
  virtual bool begin(int sda_gpio, int scl_gpio, std::uint32_t frequency_hz) = 0;
  virtual bool write(std::uint8_t address, const std::uint8_t* data,
                     std::size_t length) = 0;
  virtual bool writeRead(std::uint8_t address, const std::uint8_t* write_data,
                         std::size_t write_length, std::uint8_t* read_data,
                         std::size_t read_length) = 0;
};

class IEncoder {
 public:
  virtual ~IEncoder() = default;
  virtual bool begin() = 0;
  virtual bool readPositionRad(double& position_rad) = 0;
};

class IPulseGenerator {
 public:
  virtual ~IPulseGenerator() = default;
  virtual bool begin() = 0;
  virtual void disable() = 0;
  virtual bool setRateHz(double signed_rate_hz) = 0;
  virtual bool enabled() const = 0;
};

class IGpio {
 public:
  virtual ~IGpio() = default;
  virtual bool configureOutput(int gpio, bool initial_high) = 0;
  virtual bool write(int gpio, bool high) = 0;
};

}  // namespace robot

