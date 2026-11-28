#pragma once

#include <cstdint>
#include <deque>

#include "robot/interfaces.hpp"

namespace robot::mock {

class Clock final : public IClock {
 public:
  std::uint64_t nowMicros() const override { return now_us; }
  void advance(std::uint64_t delta_us) { now_us += delta_us; }
  std::uint64_t now_us{0};
};

class CanBus final : public ICanBus {
 public:
  bool begin(std::uint32_t bitrate) override {
    last_bitrate = bitrate;
    started = begin_result;
    return started;
  }
  bool send(const CanFrame& frame) override {
    if (!started || !send_result) return false;
    transmitted.push_back(frame);
    return true;
  }
  bool receive(CanFrame& frame) override {
    if (!started || received.empty()) return false;
    frame = received.front();
    received.pop_front();
    return true;
  }
  bool begin_result{true};
  bool send_result{true};
  bool started{false};
  std::uint32_t last_bitrate{0};
  std::deque<CanFrame> transmitted;
  std::deque<CanFrame> received;
};

class Encoder final : public IEncoder {
 public:
  bool begin() override { started = begin_result; return started; }
  bool readPositionRad(double& value) override {
    if (!started || !read_result) return false;
    value = position_rad;
    return true;
  }
  bool begin_result{true};
  bool read_result{true};
  bool started{false};
  double position_rad{0.0};
};

class PulseGenerator final : public IPulseGenerator {
 public:
  bool begin() override { initialized = begin_result; active = false; return initialized; }
  void disable() override { active = false; rate_hz = 0.0; }
  bool setRateHz(double rate) override {
    if (!initialized || !set_result) return false;
    rate_hz = rate;
    active = rate != 0.0;
    return true;
  }
  bool enabled() const override { return active; }
  bool begin_result{true};
  bool set_result{true};
  bool initialized{false};
  bool active{false};
  double rate_hz{0.0};
};

}  // namespace robot::mock

