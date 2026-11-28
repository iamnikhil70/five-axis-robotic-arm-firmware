#pragma once

#include <driver/twai.h>

#include <cstddef>
#include <cstdint>

#include "robot/interfaces.hpp"

namespace robot {

class Esp32TwaiCan final : public ICanBus {
 public:
  Esp32TwaiCan(int tx_gpio, int rx_gpio) : tx_gpio_(tx_gpio), rx_gpio_(rx_gpio) {}

  ~Esp32TwaiCan() override { stop(); }

  bool begin(std::uint32_t bitrate) override {
    stop();
    if (tx_gpio_ < 0 || rx_gpio_ < 0 || tx_gpio_ == rx_gpio_) return false;
    twai_general_config_t general = TWAI_GENERAL_CONFIG_DEFAULT(
        static_cast<gpio_num_t>(tx_gpio_), static_cast<gpio_num_t>(rx_gpio_),
        TWAI_MODE_NORMAL);
    twai_timing_config_t timing{};
    if (bitrate == 250000) timing = TWAI_TIMING_CONFIG_250KBITS();
    else if (bitrate == 500000) timing = TWAI_TIMING_CONFIG_500KBITS();
    else return false;
    const twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    if (twai_driver_install(&general, &timing, &filter) != ESP_OK) return false;
    installed_ = true;
    if (twai_start() != ESP_OK) {
      stop();
      return false;
    }
    started_ = true;
    return true;
  }

  bool send(const CanFrame& frame) override {
    if (!started_ || frame.id > 0x7FF || frame.dlc > 8 || frame.extended)
      return false;
    twai_message_t message{};
    message.identifier = frame.id;
    message.extd = 0;
    message.rtr = frame.remote ? 1 : 0;
    message.data_length_code = frame.dlc;
    for (std::size_t i = 0; i < frame.dlc; ++i) message.data[i] = frame.data[i];
    return twai_transmit(&message, 0) == ESP_OK;
  }

  bool receive(CanFrame& frame) override {
    if (!started_) return false;
    twai_message_t message{};
    if (twai_receive(&message, 0) != ESP_OK) return false;
    if (message.data_length_code > 8 || message.identifier > 0x7FF) return false;
    frame = {};
    frame.id = static_cast<std::uint16_t>(message.identifier);
    frame.dlc = message.data_length_code;
    frame.extended = message.extd != 0;
    frame.remote = message.rtr != 0;
    for (std::size_t i = 0; i < frame.dlc; ++i) frame.data[i] = message.data[i];
    return true;
  }

  void stop() {
    if (started_) twai_stop();
    if (installed_) twai_driver_uninstall();
    started_ = false;
    installed_ = false;
  }

 private:
  int tx_gpio_;
  int rx_gpio_;
  bool installed_{false};
  bool started_{false};
};

}  // namespace robot

