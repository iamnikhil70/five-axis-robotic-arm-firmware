#pragma once

#include <Wire.h>

#include "robot/interfaces.hpp"

namespace robot {

class Esp32I2cBus final : public II2cBus {
 public:
  explicit Esp32I2cBus(TwoWire& wire = Wire) : wire_(wire) {}

  bool begin(int sda_gpio, int scl_gpio, std::uint32_t frequency_hz) override {
    if (sda_gpio < 0 || scl_gpio < 0 || frequency_hz == 0) return false;
    return wire_.begin(sda_gpio, scl_gpio, frequency_hz);
  }

  bool write(std::uint8_t address, const std::uint8_t* data,
             std::size_t length) override {
    wire_.beginTransmission(address);
    if (wire_.write(data, length) != length) return false;
    return wire_.endTransmission(true) == 0;
  }

  bool writeRead(std::uint8_t address, const std::uint8_t* write_data,
                 std::size_t write_length, std::uint8_t* read_data,
                 std::size_t read_length) override {
    wire_.beginTransmission(address);
    if (wire_.write(write_data, write_length) != write_length) return false;
    if (wire_.endTransmission(false) != 0) return false;
    const auto received = wire_.requestFrom(address, read_length, true);
    if (received != read_length) return false;
    for (std::size_t i = 0; i < read_length; ++i) {
      if (!wire_.available()) return false;
      read_data[i] = static_cast<std::uint8_t>(wire_.read());
    }
    return true;
  }

 private:
  TwoWire& wire_;
};

}  // namespace robot

