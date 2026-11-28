#pragma once

#include <cstdint>
#include <limits>

#include "robot/faults.hpp"
#include "robot/state.hpp"
#include "robot/types.hpp"

namespace robot::can {

constexpr std::uint16_t kMaxStandardId = 0x7FF;
constexpr std::uint8_t kProtocolVersion = 1;
constexpr std::uint8_t kReservedByte = 0xFF;
constexpr std::int32_t kInvalidI32 = std::numeric_limits<std::int32_t>::min();
constexpr std::int16_t kInvalidI16 = std::numeric_limits<std::int16_t>::min();

enum class Id : std::uint16_t {
  Sync = 0x100,
  Stop = 0x101,
  StateCommand = 0x110,
  JointCommandBase = 0x200,
  JointFeedbackBase = 0x280,
  HeartbeatBase = 0x300,
  FaultBase = 0x380
};

enum class DecodeStatus {
  Ok,
  WrongId,
  WrongLength,
  ExtendedFrame,
  RemoteFrame,
  InvalidValue,
  ReservedValue,
  ReservedBitsSet
};

struct SyncPayload { std::uint32_t timestamp_us; std::uint16_t sequence; };
struct JointCommandPayload {
  std::int32_t position_urad;
  std::int16_t velocity_mrad_s;
  std::uint8_t flags;
};
struct JointFeedbackPayload {
  std::int32_t position_urad;
  std::int16_t velocity_mrad_s;
  std::uint8_t status;
};
struct FaultPayload {
  FaultCode code;
  RobotState state;
  NodeId node;
  std::int32_t detail;
};
struct HeartbeatPayload {
  NodeId node;
  RobotState state;
  FaultCode fault;
  std::uint32_t uptime_ms;
};

constexpr std::uint16_t jointCommandId(JointId joint) {
  return static_cast<std::uint16_t>(Id::JointCommandBase) +
         static_cast<std::uint8_t>(joint);
}
constexpr std::uint16_t jointFeedbackId(JointId joint) {
  return static_cast<std::uint16_t>(Id::JointFeedbackBase) +
         static_cast<std::uint8_t>(joint);
}
constexpr std::uint16_t heartbeatId(NodeId node) {
  return static_cast<std::uint16_t>(Id::HeartbeatBase) +
         static_cast<std::uint8_t>(node);
}
constexpr std::uint16_t faultId(NodeId node) {
  return static_cast<std::uint16_t>(Id::FaultBase) +
         static_cast<std::uint8_t>(node);
}

inline void putU16(std::uint8_t* p, std::uint16_t value) {
  p[0] = static_cast<std::uint8_t>(value);
  p[1] = static_cast<std::uint8_t>(value >> 8);
}
inline void putU32(std::uint8_t* p, std::uint32_t value) {
  for (int i = 0; i < 4; ++i) p[i] = static_cast<std::uint8_t>(value >> (8 * i));
}
inline std::uint16_t getU16(const std::uint8_t* p) {
  return static_cast<std::uint16_t>(p[0]) |
         (static_cast<std::uint16_t>(p[1]) << 8);
}
inline std::uint32_t getU32(const std::uint8_t* p) {
  return static_cast<std::uint32_t>(p[0]) |
         (static_cast<std::uint32_t>(p[1]) << 8) |
         (static_cast<std::uint32_t>(p[2]) << 16) |
         (static_cast<std::uint32_t>(p[3]) << 24);
}
inline void putI16(std::uint8_t* p, std::int16_t value) {
  putU16(p, static_cast<std::uint16_t>(value));
}
inline void putI32(std::uint8_t* p, std::int32_t value) {
  putU32(p, static_cast<std::uint32_t>(value));
}
inline std::int16_t getI16(const std::uint8_t* p) {
  return static_cast<std::int16_t>(getU16(p));
}
inline std::int32_t getI32(const std::uint8_t* p) {
  return static_cast<std::int32_t>(getU32(p));
}

inline bool validDataFrame(const CanFrame& frame, std::uint16_t id, std::uint8_t dlc,
                           DecodeStatus& status) {
  if (frame.extended) { status = DecodeStatus::ExtendedFrame; return false; }
  if (frame.remote) { status = DecodeStatus::RemoteFrame; return false; }
  if (frame.id != id || frame.id > kMaxStandardId) { status = DecodeStatus::WrongId; return false; }
  if (frame.dlc != dlc || frame.dlc > kMaxCanPayload) { status = DecodeStatus::WrongLength; return false; }
  return true;
}

inline CanFrame encodeSync(const SyncPayload& value) {
  CanFrame frame{};
  frame.id = static_cast<std::uint16_t>(Id::Sync);
  frame.dlc = 8;
  putU32(frame.data.data(), value.timestamp_us);
  putU16(frame.data.data() + 4, value.sequence);
  frame.data[6] = kProtocolVersion;
  frame.data[7] = kReservedByte;
  return frame;
}

inline DecodeStatus decodeSync(const CanFrame& frame, SyncPayload& value) {
  DecodeStatus status{};
  if (!validDataFrame(frame, static_cast<std::uint16_t>(Id::Sync), 8, status)) return status;
  if (frame.data[6] != kProtocolVersion) return DecodeStatus::InvalidValue;
  if (frame.data[7] != kReservedByte) return DecodeStatus::ReservedBitsSet;
  value = {getU32(frame.data.data()), getU16(frame.data.data() + 4)};
  return DecodeStatus::Ok;
}

inline CanFrame encodeJointCommand(JointId joint, std::int64_t position_urad,
                                   std::int32_t velocity_mrad_s, std::uint8_t flags,
                                   bool* saturated = nullptr) {
  bool sat = false;
  const auto min_pos = static_cast<std::int64_t>(kInvalidI32) + 1;
  if (position_urad < min_pos) { position_urad = min_pos; sat = true; }
  if (position_urad > std::numeric_limits<std::int32_t>::max()) {
    position_urad = std::numeric_limits<std::int32_t>::max(); sat = true;
  }
  const auto min_vel = static_cast<std::int32_t>(kInvalidI16) + 1;
  if (velocity_mrad_s < min_vel) { velocity_mrad_s = min_vel; sat = true; }
  if (velocity_mrad_s > std::numeric_limits<std::int16_t>::max()) {
    velocity_mrad_s = std::numeric_limits<std::int16_t>::max(); sat = true;
  }
  if (saturated) *saturated = sat;
  CanFrame frame{};
  frame.id = jointCommandId(joint);
  frame.dlc = 8;
  putI32(frame.data.data(), static_cast<std::int32_t>(position_urad));
  putI16(frame.data.data() + 4, static_cast<std::int16_t>(velocity_mrad_s));
  frame.data[6] = flags;
  frame.data[7] = kReservedByte;
  return frame;
}

inline DecodeStatus decodeJointCommand(const CanFrame& frame, JointId joint,
                                       JointCommandPayload& value) {
  DecodeStatus status{};
  if (!validDataFrame(frame, jointCommandId(joint), 8, status)) return status;
  if (frame.data[7] != kReservedByte) return DecodeStatus::ReservedBitsSet;
  const auto position = getI32(frame.data.data());
  const auto velocity = getI16(frame.data.data() + 4);
  if (position == kInvalidI32 || velocity == kInvalidI16) return DecodeStatus::ReservedValue;
  value = {position, velocity, frame.data[6]};
  return DecodeStatus::Ok;
}

inline CanFrame encodeJointFeedback(JointId joint, std::int32_t position_urad,
                                    std::int16_t velocity_mrad_s,
                                    std::uint8_t status) {
  CanFrame frame{};
  frame.id = jointFeedbackId(joint);
  frame.dlc = 8;
  putI32(frame.data.data(), position_urad);
  putI16(frame.data.data() + 4, velocity_mrad_s);
  frame.data[6] = status;
  frame.data[7] = kReservedByte;
  return frame;
}

inline DecodeStatus decodeJointFeedback(const CanFrame& frame, JointId joint,
                                        JointFeedbackPayload& value) {
  DecodeStatus decode_status{};
  if (!validDataFrame(frame, jointFeedbackId(joint), 8, decode_status))
    return decode_status;
  if (frame.data[7] != kReservedByte) return DecodeStatus::ReservedBitsSet;
  const auto position = getI32(frame.data.data());
  const auto velocity = getI16(frame.data.data() + 4);
  if (position == kInvalidI32 || velocity == kInvalidI16)
    return DecodeStatus::ReservedValue;
  value = {position, velocity, frame.data[6]};
  return DecodeStatus::Ok;
}

inline CanFrame encodeStateCommand(RobotState state) {
  CanFrame frame{};
  frame.id = static_cast<std::uint16_t>(Id::StateCommand);
  frame.dlc = 2;
  frame.data[0] = static_cast<std::uint8_t>(state);
  frame.data[1] = kReservedByte;
  return frame;
}

inline DecodeStatus decodeStateCommand(const CanFrame& frame, RobotState& state) {
  DecodeStatus status{};
  if (!validDataFrame(frame, static_cast<std::uint16_t>(Id::StateCommand), 2, status)) return status;
  if (frame.data[1] != kReservedByte) return DecodeStatus::ReservedBitsSet;
  const auto candidate = static_cast<RobotState>(frame.data[0]);
  if (!isValidRobotState(candidate)) return frame.data[0] == 0xFF
      ? DecodeStatus::ReservedValue : DecodeStatus::InvalidValue;
  state = candidate;
  return DecodeStatus::Ok;
}

inline CanFrame encodeStop() {
  CanFrame frame{};
  frame.id = static_cast<std::uint16_t>(Id::Stop);
  frame.dlc = 0;
  return frame;
}

inline DecodeStatus decodeStop(const CanFrame& frame) {
  DecodeStatus status{};
  return validDataFrame(frame, static_cast<std::uint16_t>(Id::Stop), 0, status)
             ? DecodeStatus::Ok
             : status;
}

inline CanFrame encodeHeartbeat(const HeartbeatPayload& value) {
  CanFrame frame{};
  frame.id = heartbeatId(value.node);
  frame.dlc = 8;
  frame.data[0] = static_cast<std::uint8_t>(value.node);
  frame.data[1] = static_cast<std::uint8_t>(value.state);
  putU16(frame.data.data() + 2, static_cast<std::uint16_t>(value.fault));
  putU32(frame.data.data() + 4, value.uptime_ms);
  return frame;
}

inline DecodeStatus decodeHeartbeat(const CanFrame& frame, NodeId expected_node,
                                    HeartbeatPayload& value) {
  DecodeStatus status{};
  if (!validDataFrame(frame, heartbeatId(expected_node), 8, status)) return status;
  const auto node = static_cast<NodeId>(frame.data[0]);
  const auto state = static_cast<RobotState>(frame.data[1]);
  const auto fault = static_cast<FaultCode>(getU16(frame.data.data() + 2));
  if (node != expected_node || !isValidRobotState(state) || !isKnownFault(fault))
    return DecodeStatus::InvalidValue;
  value = {node, state, fault, getU32(frame.data.data() + 4)};
  return DecodeStatus::Ok;
}

inline CanFrame encodeFault(const FaultPayload& value) {
  CanFrame frame{};
  frame.id = faultId(value.node);
  frame.dlc = 8;
  putU16(frame.data.data(), static_cast<std::uint16_t>(value.code));
  frame.data[2] = static_cast<std::uint8_t>(value.state);
  frame.data[3] = static_cast<std::uint8_t>(value.node);
  putI32(frame.data.data() + 4, value.detail);
  return frame;
}

inline DecodeStatus decodeFault(const CanFrame& frame, NodeId expected_node,
                                FaultPayload& value) {
  DecodeStatus status{};
  if (!validDataFrame(frame, faultId(expected_node), 8, status)) return status;
  const auto code = static_cast<FaultCode>(getU16(frame.data.data()));
  const auto state = static_cast<RobotState>(frame.data[2]);
  const auto node = static_cast<NodeId>(frame.data[3]);
  if (!isKnownFault(code) || !isValidRobotState(state) || node != expected_node)
    return DecodeStatus::InvalidValue;
  value = {code, state, node, getI32(frame.data.data() + 4)};
  return DecodeStatus::Ok;
}

}  // namespace robot::can

