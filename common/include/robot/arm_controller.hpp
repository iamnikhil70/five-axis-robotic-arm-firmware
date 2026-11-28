#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "robot/can_protocol.hpp"
#include "robot/config.hpp"
#include "robot/faults.hpp"
#include "robot/interfaces.hpp"
#include "robot/joint_controller.hpp"
#include "robot/state.hpp"

namespace robot {

constexpr std::size_t kArmJointCount = 3;

struct ArmNodeConfig {
  std::array<JointConfig, kArmJointCount> joints{};
  std::uint32_t can_bitrate{0};
  std::uint64_t communication_timeout_us{0};
  std::uint64_t feedback_period_us{0};
  std::uint64_t heartbeat_period_us{0};

  bool valid() const {
    if (can_bitrate == 0 || communication_timeout_us == 0 ||
        feedback_period_us == 0 || heartbeat_period_us == 0 ||
        communication_timeout_us <= heartbeat_period_us) return false;
    for (std::size_t i = 0; i < joints.size(); ++i) {
      if (!joints[i].valid() ||
          static_cast<std::uint8_t>(joints[i].id) != i) return false;
    }
    return true;
  }
};

class ArmController {
 public:
  ArmController(const ArmNodeConfig& config, IClock& clock, ICanBus& can,
                const std::array<IEncoder*, kArmJointCount>& encoders,
                const std::array<JointController*, kArmJointCount>& controllers)
      : config_(config), clock_(clock), can_(can), encoders_(encoders),
        controllers_(controllers) {}

  bool begin() {
    stopAll();
    state_ = RobotState::Initializing;
    fault_ = FaultCode::None;
    if (!config_.valid()) return enterFault(FaultCode::ConfigurationInvalid, -1);
    if (!can_.begin(config_.can_bitrate))
      return enterFault(FaultCode::CanInitializationFailed, -1);
    const auto now = clock_.nowMicros();
    start_us_ = now;
    last_can_rx_us_ = now;
    next_feedback_us_ = now + config_.feedback_period_us;
    next_heartbeat_us_ = now + config_.heartbeat_period_us;
    for (std::size_t i = 0; i < kArmJointCount; ++i) {
      if (encoders_[i] == nullptr || controllers_[i] == nullptr ||
          !encoders_[i]->begin())
        return enterFault(FaultCode::EncoderInitializationFailed,
                          static_cast<std::int32_t>(i));
      if (!controllers_[i]->begin())
        return enterFault(FaultCode::InitializationFailed,
                          static_cast<std::int32_t>(i));
      if (!encoders_[i]->readPositionRad(measured_position_[i]) ||
          !withinLimits(i, measured_position_[i]))
        return enterFault(FaultCode::EncoderInvalid,
                          static_cast<std::int32_t>(i));
      previous_position_[i] = measured_position_[i];
      previous_sample_us_[i] = now;
      const auto period = controlPeriodUs(i);
      if (period == 0) return enterFault(FaultCode::ConfigurationInvalid,
                                         static_cast<std::int32_t>(i));
      next_control_us_[i] = now + period;
    }
    state_ = RobotState::Disabled;
    return true;
  }

  void tick() {
    processCan();
    const auto now = clock_.nowMicros();
    if ((state_ == RobotState::Ready || state_ == RobotState::Active) &&
        now - last_can_rx_us_ > config_.communication_timeout_us) {
      enterFault(FaultCode::CanTimeout, -1);
    }
    if (state_ == RobotState::Active) runControlLoops(now);
    if (now >= next_feedback_us_) {
      sendFeedback();
      next_feedback_us_ = now + config_.feedback_period_us;
    }
    if (now >= next_heartbeat_us_) {
      sendHeartbeat();
      next_heartbeat_us_ = now + config_.heartbeat_period_us;
    }
  }

  RobotState state() const { return state_; }
  FaultCode fault() const { return fault_; }
  const std::array<JointReference, kArmJointCount>& references() const {
    return references_;
  }
  const std::array<double, kArmJointCount>& measuredPositions() const {
    return measured_position_;
  }

 private:
  static constexpr std::size_t kMaximumFramesPerTick = 16;

  std::uint64_t controlPeriodUs(std::size_t joint) const {
    const double period = 1000000.0 / config_.joints[joint].control_loop_hz;
    if (!std::isfinite(period) || period < 1.0 ||
        period > static_cast<double>(std::numeric_limits<std::uint64_t>::max()))
      return 0;
    return static_cast<std::uint64_t>(std::llround(period));
  }

  bool withinLimits(std::size_t joint, double position) const {
    return std::isfinite(position) &&
           position >= config_.joints[joint].min_position_rad &&
           position <= config_.joints[joint].max_position_rad;
  }

  void processCan() {
    CanFrame frame{};
    for (std::size_t count = 0;
         count < kMaximumFramesPerTick && can_.receive(frame); ++count) {
      bool relevant = false;
      if (frame.id == static_cast<std::uint16_t>(can::Id::StateCommand)) {
        relevant = true;
        RobotState requested{};
        if (can::decodeStateCommand(frame, requested) != can::DecodeStatus::Ok) {
          enterFault(FaultCode::CanProtocolError, frame.id);
          return;
        }
        last_can_rx_us_ = clock_.nowMicros();
        handleStateCommand(requested);
      } else if (frame.id == static_cast<std::uint16_t>(can::Id::Stop)) {
        relevant = true;
        if (can::decodeStop(frame) != can::DecodeStatus::Ok) {
          enterFault(FaultCode::CanProtocolError, frame.id);
          return;
        }
        last_can_rx_us_ = clock_.nowMicros();
        transitionDisabled();
      } else {
        for (std::size_t i = 0; i < kArmJointCount; ++i) {
          if (frame.id != can::jointCommandId(config_.joints[i].id)) continue;
          relevant = true;
          can::JointCommandPayload command{};
          if (can::decodeJointCommand(frame, config_.joints[i].id, command) !=
              can::DecodeStatus::Ok) {
            enterFault(FaultCode::CanProtocolError, frame.id);
            return;
          }
          const JointReference reference{
              static_cast<double>(command.position_urad) / 1000000.0,
              static_cast<double>(command.velocity_mrad_s) / 1000.0};
          if (!withinLimits(i, reference.position_rad) ||
              std::abs(reference.velocity_rad_s) >
                  config_.joints[i].max_velocity_rad_s) {
            enterFault(FaultCode::LimitActive, static_cast<std::int32_t>(i));
            return;
          }
          references_[i] = reference;
          reference_valid_[i] = true;
          last_can_rx_us_ = clock_.nowMicros();
          break;
        }
      }
      (void)relevant;  // Unrelated protocol traffic is intentionally ignored.
      if (state_ == RobotState::Fault || state_ == RobotState::EmergencyStop)
        return;
    }
  }

  void handleStateCommand(RobotState requested) {
    if (state_ == RobotState::Fault || state_ == RobotState::EmergencyStop) return;
    if (requested == RobotState::Disabled) {
      transitionDisabled();
    } else if (requested == RobotState::Ready && state_ == RobotState::Disabled) {
      state_ = RobotState::Ready;
    } else if (requested == RobotState::Active && state_ == RobotState::Ready) {
      for (bool valid : reference_valid_) {
        if (!valid) {
          enterFault(FaultCode::CanProtocolError, -1);
          return;
        }
      }
      for (std::size_t i = 0; i < kArmJointCount; ++i) {
        if (!controllers_[i]->setActive(true)) {
          enterFault(FaultCode::InitializationFailed,
                     static_cast<std::int32_t>(i));
          return;
        }
      }
      state_ = RobotState::Active;
    } else if (requested == RobotState::EmergencyStop) {
      state_ = RobotState::EmergencyStop;
      fault_ = FaultCode::EmergencyStopActive;
      stopAll();
      sendFault(-1);
    }
  }

  void runControlLoops(std::uint64_t now) {
    for (std::size_t i = 0; i < kArmJointCount; ++i) {
      if (now < next_control_us_[i]) continue;
      const double dt_s = static_cast<double>(now - previous_sample_us_[i]) /
                          1000000.0;
      double position = 0.0;
      if (!encoders_[i]->readPositionRad(position) || !std::isfinite(position)) {
        enterFault(FaultCode::EncoderInvalid, static_cast<std::int32_t>(i));
        return;
      }
      if (!withinLimits(i, position)) {
        enterFault(FaultCode::LimitActive, static_cast<std::int32_t>(i));
        return;
      }
      measured_velocity_[i] = dt_s > 0.0
          ? (position - previous_position_[i]) / dt_s : 0.0;
      measured_position_[i] = position;
      previous_position_[i] = position;
      previous_sample_us_[i] = now;
      next_control_us_[i] = now + controlPeriodUs(i);
      JointControlResult result{};
      if (!controllers_[i]->update(references_[i], position,
                                    measured_velocity_[i], dt_s, result)) {
        enterFault(result.error_state == PositionErrorState::FollowingError
                       ? FaultCode::FollowingError
                       : FaultCode::PulseGeneratorFault,
                   static_cast<std::int32_t>(i));
        return;
      }
    }
  }

  void transitionDisabled() {
    stopAll();
    if (state_ != RobotState::Fault && state_ != RobotState::EmergencyStop)
      state_ = RobotState::Disabled;
  }

  void stopAll() {
    for (auto* controller : controllers_)
      if (controller != nullptr) controller->setActive(false);
  }

  bool enterFault(FaultCode code, std::int32_t detail) {
    fault_ = code;
    state_ = RobotState::Fault;
    stopAll();
    sendFault(detail);
    return false;
  }

  void sendFeedback() {
    if (state_ == RobotState::Boot || state_ == RobotState::Initializing) return;
    for (std::size_t i = 0; i < kArmJointCount; ++i) {
      const auto position = scaleI32(measured_position_[i], 1000000.0);
      const auto velocity = scaleI16(measured_velocity_[i], 1000.0);
      const std::uint8_t status = state_ == RobotState::Active ? 0x01 : 0x00;
      can_.send(can::encodeJointFeedback(config_.joints[i].id, position,
                                         velocity, status));
    }
  }

  void sendHeartbeat() {
    const auto uptime_ms = static_cast<std::uint32_t>(
        (clock_.nowMicros() - start_us_) / 1000U);
    can_.send(can::encodeHeartbeat(
        {NodeId::Arm, state_, fault_, uptime_ms}));
  }

  void sendFault(std::int32_t detail) {
    can_.send(can::encodeFault({fault_, state_, NodeId::Arm, detail}));
  }

  static std::int32_t scaleI32(double value, double scale) {
    const double scaled = std::round(value * scale);
    const double low = static_cast<double>(can::kInvalidI32) + 1.0;
    return static_cast<std::int32_t>(std::clamp(
        scaled, low,
        static_cast<double>(std::numeric_limits<std::int32_t>::max())));
  }

  static std::int16_t scaleI16(double value, double scale) {
    const double scaled = std::round(value * scale);
    const double low = static_cast<double>(can::kInvalidI16) + 1.0;
    return static_cast<std::int16_t>(std::clamp(
        scaled, low,
        static_cast<double>(std::numeric_limits<std::int16_t>::max())));
  }

  ArmNodeConfig config_;
  IClock& clock_;
  ICanBus& can_;
  std::array<IEncoder*, kArmJointCount> encoders_;
  std::array<JointController*, kArmJointCount> controllers_;
  std::array<JointReference, kArmJointCount> references_{};
  std::array<bool, kArmJointCount> reference_valid_{};
  std::array<double, kArmJointCount> measured_position_{};
  std::array<double, kArmJointCount> measured_velocity_{};
  std::array<double, kArmJointCount> previous_position_{};
  std::array<std::uint64_t, kArmJointCount> previous_sample_us_{};
  std::array<std::uint64_t, kArmJointCount> next_control_us_{};
  RobotState state_{RobotState::Boot};
  FaultCode fault_{FaultCode::None};
  std::uint64_t start_us_{0};
  std::uint64_t last_can_rx_us_{0};
  std::uint64_t next_feedback_us_{0};
  std::uint64_t next_heartbeat_us_{0};
};

}  // namespace robot

