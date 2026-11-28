#pragma once

#include <cstdint>
#include <deque>
#include <map>
#include <vector>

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

class I2cBus final : public II2cBus {
 public:
  struct Transaction {
    std::uint8_t address;
    std::vector<std::uint8_t> written;
    std::size_t read_length;
  };

  bool begin(int sda, int scl, std::uint32_t frequency) override {
    sda_gpio = sda;
    scl_gpio = scl;
    frequency_hz = frequency;
    started = begin_result;
    return started;
  }

  bool write(std::uint8_t address, const std::uint8_t* data,
             std::size_t length) override {
    transactions.push_back({address, {data, data + length}, 0});
    return started && write_result;
  }

  bool writeRead(std::uint8_t address, const std::uint8_t* write_data,
                 std::size_t write_length, std::uint8_t* read_data,
                 std::size_t read_length) override {
    transactions.push_back(
        {address, {write_data, write_data + write_length}, read_length});
    if (!started || !read_result || responses.empty()) return false;
    const auto response = responses.front();
    responses.pop_front();
    if (response.size() != read_length) return false;
    for (std::size_t i = 0; i < read_length; ++i) read_data[i] = response[i];
    return true;
  }

  void queueResponse(std::initializer_list<std::uint8_t> bytes) {
    responses.emplace_back(bytes);
  }

  bool begin_result{true};
  bool write_result{true};
  bool read_result{true};
  bool started{false};
  int sda_gpio{-1};
  int scl_gpio{-1};
  std::uint32_t frequency_hz{0};
  std::deque<std::vector<std::uint8_t>> responses;
  std::vector<Transaction> transactions;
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

class Gpio final : public IGpio {
 public:
  bool configureOutput(int gpio, bool initial_high) override {
    if (!configure_result || gpio < 0) return false;
    values[gpio] = initial_high;
    return true;
  }
  bool write(int gpio, bool high) override {
    if (!write_result || values.find(gpio) == values.end()) return false;
    values[gpio] = high;
    return true;
  }
  bool configure_result{true};
  bool write_result{true};
  std::map<int, bool> values;
};

}  // namespace robot::mock

