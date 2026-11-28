#pragma once

#include <cstdint>

namespace robot {

enum class FaultCode : std::uint16_t {
  None = 0x0000,
  ConfigurationInvalid = 0x0001,
  InitializationFailed = 0x0002,
  CanInitializationFailed = 0x0010,
  CanTimeout = 0x0011,
  CanProtocolError = 0x0012,
  EncoderInitializationFailed = 0x0020,
  EncoderInvalid = 0x0021,
  LimitActive = 0x0030,
  FollowingError = 0x0031,
  PulseGeneratorFault = 0x0040,
  WatchdogExpired = 0x0050,
  EmergencyStopActive = 0x0060,
  InternalError = 0x0070,
  Invalid = 0xFFFF
};

constexpr bool isKnownFault(FaultCode code) {
  switch (code) {
    case FaultCode::None:
    case FaultCode::ConfigurationInvalid:
    case FaultCode::InitializationFailed:
    case FaultCode::CanInitializationFailed:
    case FaultCode::CanTimeout:
    case FaultCode::CanProtocolError:
    case FaultCode::EncoderInitializationFailed:
    case FaultCode::EncoderInvalid:
    case FaultCode::LimitActive:
    case FaultCode::FollowingError:
    case FaultCode::PulseGeneratorFault:
    case FaultCode::WatchdogExpired:
    case FaultCode::EmergencyStopActive:
    case FaultCode::InternalError:
      return true;
    default:
      return false;
  }
}

}  // namespace robot

