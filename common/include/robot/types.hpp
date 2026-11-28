#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace robot {

constexpr std::size_t kJointCount = 5;
constexpr std::size_t kMaxCanPayload = 8;

enum class JointId : std::uint8_t { J1 = 0, J2 = 1, J3 = 2, J4 = 3, J5 = 4 };
enum class NodeId : std::uint8_t { Master = 1, Arm = 2, Wrist = 3 };

struct CanFrame {
  std::uint16_t id{0};
  std::uint8_t dlc{0};
  std::array<std::uint8_t, kMaxCanPayload> data{};
  bool extended{false};
  bool remote{false};
};

struct JointSample {
  JointId joint{JointId::J1};
  std::int32_t position_urad{0};
  std::int16_t velocity_mrad_s{0};
  std::uint8_t status{0};
};

}  // namespace robot

