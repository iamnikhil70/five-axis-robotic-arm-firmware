#pragma once

#include <cstddef>

#include "robot/config.hpp"
#include "robot/faults.hpp"
#include "robot/interfaces.hpp"
#include "robot/state.hpp"

namespace robot {

struct BootstrapResult {
  RobotState state{RobotState::Fault};
  FaultCode fault{FaultCode::InitializationFailed};
  bool outputs_enabled{false};
};

inline BootstrapResult initializeNode(const HardwareConfig& hardware,
                                      const JointConfig* joints,
                                      std::size_t joint_count,
                                      ICanBus& can,
                                      IPulseGenerator* const* pulses) {
  for (std::size_t i = 0; i < joint_count; ++i) pulses[i]->disable();
  if (hardware.can_tx_gpio < 0 || hardware.can_rx_gpio < 0 ||
      hardware.can_bitrate == 0 || joints == nullptr) {
    return {RobotState::Fault, FaultCode::ConfigurationInvalid, false};
  }
  for (std::size_t i = 0; i < joint_count; ++i) {
    if (!joints[i].valid())
      return {RobotState::Fault, FaultCode::ConfigurationInvalid, false};
  }
  if (!can.begin(hardware.can_bitrate))
    return {RobotState::Fault, FaultCode::CanInitializationFailed, false};
  for (std::size_t i = 0; i < joint_count; ++i) {
    if (!pulses[i]->begin()) {
      for (std::size_t j = 0; j < joint_count; ++j) pulses[j]->disable();
      return {RobotState::Fault, FaultCode::PulseGeneratorFault, false};
    }
  }
  // Phase 1 has no validated homing/safety chain, so successful bootstrap ends
  // Disabled. A later phase must explicitly authorize output enable.
  return {RobotState::Disabled, FaultCode::None, false};
}

}  // namespace robot

