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

}  // namespace robot

