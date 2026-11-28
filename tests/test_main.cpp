#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>

#include "robot/can_protocol.hpp"
#include "robot/as5600.hpp"
#include "robot/config.hpp"
#include "robot/encoder_layout.hpp"
#include "robot/mocks.hpp"
#include "robot/node_bootstrap.hpp"
#include "robot/differential.hpp"
#include "robot/pid.hpp"

namespace {
int failures = 0;
#define CHECK(x) do { if (!(x)) { std::cerr << __FILE__ << ':' << __LINE__ << " CHECK failed: " #x "\n"; ++failures; } } while (0)

void testEndianAndSignedValues() {
  bool saturated = true;
  const auto frame = robot::can::encodeJointCommand(robot::JointId::J2, -1234567, -321, 0x05, &saturated);
  CHECK(!saturated);
  CHECK(frame.id == 0x201 && frame.dlc == 8 && !frame.extended);
  CHECK(frame.data[0] == 0x79 && frame.data[1] == 0x29 && frame.data[2] == 0xED && frame.data[3] == 0xFF);
  CHECK(frame.data[4] == 0xBF && frame.data[5] == 0xFE && frame.data[7] == 0xFF);
  robot::can::JointCommandPayload decoded{};
  CHECK(robot::can::decodeJointCommand(frame, robot::JointId::J2, decoded) == robot::can::DecodeStatus::Ok);
  CHECK(decoded.position_urad == -1234567 && decoded.velocity_mrad_s == -321 && decoded.flags == 0x05);
}

void testBoundaryAndSaturation() {
  bool saturated = false;
  auto frame = robot::can::encodeJointCommand(robot::JointId::J1,
      std::numeric_limits<std::int64_t>::max(), 999999, 0, &saturated);
  CHECK(saturated);
  robot::can::JointCommandPayload decoded{};
  CHECK(robot::can::decodeJointCommand(frame, robot::JointId::J1, decoded) == robot::can::DecodeStatus::Ok);
  CHECK(decoded.position_urad == std::numeric_limits<std::int32_t>::max());
  CHECK(decoded.velocity_mrad_s == std::numeric_limits<std::int16_t>::max());

  frame = robot::can::encodeJointCommand(robot::JointId::J1,
      std::numeric_limits<std::int64_t>::min(), -999999, 0, &saturated);
  CHECK(saturated);
  CHECK(robot::can::decodeJointCommand(frame, robot::JointId::J1, decoded) == robot::can::DecodeStatus::Ok);
  CHECK(decoded.position_urad == std::numeric_limits<std::int32_t>::min() + 1);
  CHECK(decoded.velocity_mrad_s == std::numeric_limits<std::int16_t>::min() + 1);
}

void testMalformedAndReserved() {
  auto frame = robot::can::encodeJointCommand(robot::JointId::J3, 0, 0, 0);
  robot::can::JointCommandPayload decoded{};
  frame.dlc = 7;
  CHECK(robot::can::decodeJointCommand(frame, robot::JointId::J3, decoded) == robot::can::DecodeStatus::WrongLength);
  frame.dlc = 8; frame.extended = true;
  CHECK(robot::can::decodeJointCommand(frame, robot::JointId::J3, decoded) == robot::can::DecodeStatus::ExtendedFrame);
  frame.extended = false; frame.remote = true;
  CHECK(robot::can::decodeJointCommand(frame, robot::JointId::J3, decoded) == robot::can::DecodeStatus::RemoteFrame);
  frame.remote = false; frame.data[7] = 0;
  CHECK(robot::can::decodeJointCommand(frame, robot::JointId::J3, decoded) == robot::can::DecodeStatus::ReservedBitsSet);
  frame.data[7] = 0xFF;
  robot::can::putI32(frame.data.data(), robot::can::kInvalidI32);
  CHECK(robot::can::decodeJointCommand(frame, robot::JointId::J3, decoded) == robot::can::DecodeStatus::ReservedValue);

  robot::RobotState state{};
  auto state_frame = robot::can::encodeStateCommand(robot::RobotState::Ready);
  CHECK(robot::can::decodeStateCommand(state_frame, state) == robot::can::DecodeStatus::Ok);
  state_frame.data[0] = 0xFF;
  CHECK(robot::can::decodeStateCommand(state_frame, state) == robot::can::DecodeStatus::ReservedValue);
  state_frame.data[0] = 0x42;
  CHECK(robot::can::decodeStateCommand(state_frame, state) == robot::can::DecodeStatus::InvalidValue);
}

void testSyncAndFault() {
  auto sync = robot::can::encodeSync({0x89ABCDEFu, 0x1234});
  robot::can::SyncPayload sync_out{};
  CHECK(robot::can::decodeSync(sync, sync_out) == robot::can::DecodeStatus::Ok);
  CHECK(sync_out.timestamp_us == 0x89ABCDEFu && sync_out.sequence == 0x1234);
  sync.data[6] = 2;
  CHECK(robot::can::decodeSync(sync, sync_out) == robot::can::DecodeStatus::InvalidValue);

  robot::can::FaultPayload fault{robot::FaultCode::CanTimeout, robot::RobotState::Fault,
                                 robot::NodeId::Arm, -17};
  auto fault_frame = robot::can::encodeFault(fault);
  robot::can::FaultPayload fault_out{};
  CHECK(robot::can::decodeFault(fault_frame, robot::NodeId::Arm, fault_out) == robot::can::DecodeStatus::Ok);
  CHECK(fault_out.code == robot::FaultCode::CanTimeout && fault_out.detail == -17);
  fault_frame.data[0] = 0xFE; fault_frame.data[1] = 0x7F;
  CHECK(robot::can::decodeFault(fault_frame, robot::NodeId::Arm, fault_out) == robot::can::DecodeStatus::InvalidValue);

  auto feedback = robot::can::encodeJointFeedback(robot::JointId::J5, -1, -2, 0x80);
  robot::can::JointFeedbackPayload feedback_out{};
  CHECK(robot::can::decodeJointFeedback(feedback, robot::JointId::J5, feedback_out) == robot::can::DecodeStatus::Ok);
  CHECK(feedback_out.position_urad == -1 && feedback_out.velocity_mrad_s == -2 && feedback_out.status == 0x80);
  CHECK(robot::can::decodeJointFeedback(feedback, robot::JointId::J4, feedback_out) == robot::can::DecodeStatus::WrongId);
}

void testConfigAndSafeBootstrap() {
  robot::PIDConfig pid{};
  CHECK(!pid.valid());
  pid = {1.0, 0.2, 0.01, 20.0, -100.0, 100.0, -50.0, 50.0};
  CHECK(pid.valid());
  pid.output_min = pid.output_max;
  CHECK(!pid.valid());

  robot::JointConfig joint{};
  CHECK(!joint.valid());
  robot::HardwareConfig hardware{};
  robot::mock::CanBus can;
  robot::mock::PulseGenerator pulse;
  robot::IPulseGenerator* pulses[]{&pulse};
  pulse.initialized = true;
  pulse.active = true;
  const auto result = robot::initializeNode(hardware, &joint, 1, can, pulses);
  CHECK(result.state == robot::RobotState::Fault);
  CHECK(result.fault == robot::FaultCode::ConfigurationInvalid);
  CHECK(!result.outputs_enabled && !pulse.enabled() && !can.started);
}

void testPortableMathPrimitives() {
  robot::PIDConfig config{1.0, 0.5, 0.0, 0.0, -2.0, 2.0, -1.0, 1.0};
  robot::PIDController pid(config);
  double output = 0.0;
  CHECK(pid.update(10.0, 0.0, 0.1, output));
  CHECK(output == 2.0);
  CHECK(!pid.update(0.0, 0.0, 0.0, output));

  robot::DifferentialConfig unknown{};
  std::array<double, 2> motors{};
  CHECK(!robot::mapWristJoints(unknown, {1.0, 2.0}, motors));
  robot::DifferentialConfig known{};
  known.matrix = {{{{1.0, 1.0}}, {{1.0, -1.0}}}};
  known.offset = {{0.1, -0.2}};
  CHECK(robot::mapWristJoints(known, {2.0, 0.5}, motors));
  CHECK(std::abs(motors[0] - 2.6) < 1e-12);
  CHECK(std::abs(motors[1] - 1.3) < 1e-12);
}

void queueValidAngle(robot::mock::I2cBus& bus, std::uint16_t raw) {
  bus.queueResponse({0x20});
  bus.queueResponse({static_cast<std::uint8_t>((raw >> 8) & 0x0F),
                     static_cast<std::uint8_t>(raw & 0xFF)});
}

void testAs5600InitializationAndWraparound() {
  robot::mock::I2cBus bus;
  CHECK(robot::initializeI2c(bus, {21, 22, 400000}));
  CHECK(bus.started && bus.sda_gpio == 21 && bus.scl_gpio == 22 &&
        bus.frequency_hz == 400000);
  robot::mock::Clock clock;
  robot::As5600Config config{};
  config.multiplexer_channel = 3;
  config.stale_timeout_us = 100;
  robot::As5600Encoder encoder(bus, clock, config);
  bus.queueResponse({0x20});
  CHECK(encoder.begin());
  CHECK(bus.transactions[0].address == 0x70 &&
        bus.transactions[0].written[0] == 0x08);

  queueValidAngle(bus, 4090);
  robot::EncoderReading first{};
  CHECK(encoder.read(first) == robot::EncoderReadStatus::Ok);
  queueValidAngle(bus, 5);
  robot::EncoderReading second{};
  CHECK(encoder.read(second) == robot::EncoderReadStatus::Ok);
  CHECK(second.position_radians > first.position_radians);
  CHECK(std::abs((second.position_radians - first.position_radians) -
                 robot::As5600Encoder::countsToRadians(11)) < 1e-12);
  CHECK(!encoder.isStale());
  CHECK(encoder.healthStatus() == robot::EncoderReadStatus::Ok);
  clock.advance(101);
  CHECK(encoder.isStale());
  CHECK(encoder.healthStatus() == robot::EncoderReadStatus::Stale);
}

void testAs5600OffsetDirectionAndInvalidData() {
  robot::mock::I2cBus bus;
  CHECK(robot::initializeI2c(bus, {4, 5, 100000}));
  robot::mock::Clock clock;
  robot::As5600Config config{};
  config.multiplexer_channel = 1;
  config.zero_offset_rad = robot::kTwoPi / 4.0;
  config.direction = -1;
  robot::As5600Encoder encoder(bus, clock, config);
  bus.queueResponse({0x20});
  CHECK(encoder.begin());
  queueValidAngle(bus, 2048);
  robot::EncoderReading reading{};
  CHECK(encoder.read(reading) == robot::EncoderReadStatus::Ok);
  CHECK(std::abs(reading.position_radians + robot::kTwoPi / 4.0) < 1e-12);

  bus.queueResponse({0x00});
  CHECK(encoder.read(reading) == robot::EncoderReadStatus::MagnetNotDetected);
  bus.queueResponse({0x30});
  CHECK(encoder.read(reading) == robot::EncoderReadStatus::MagnetTooWeak);
  bus.queueResponse({0x28});
  CHECK(encoder.read(reading) == robot::EncoderReadStatus::MagnetTooStrong);
  bus.queueResponse({0x20});
  bus.queueResponse({0xF0, 0x01});
  CHECK(encoder.read(reading) == robot::EncoderReadStatus::InvalidRawAngle);
  bus.read_result = false;
  CHECK(encoder.read(reading) == robot::EncoderReadStatus::BusError);

  robot::As5600Config invalid{};
  robot::As5600Encoder invalid_encoder(bus, clock, invalid);
  CHECK(!invalid_encoder.begin());
}

void testAs5600Calibration() {
  robot::As5600Calibration calibration;
  CHECK(calibration.addRawSample(4090));
  CHECK(calibration.addRawSample(6));
  CHECK(!calibration.addRawSample(4096));
  CHECK(calibration.sampleCount() == 2);
  double offset = 123.0;
  CHECK(calibration.zeroOffsetRadians(0.0, offset));
  CHECK(std::abs(offset) < 1e-12 || std::abs(offset - robot::kTwoPi) < 1e-12);
  int direction = 0;
  CHECK(robot::As5600Calibration::directionFromMovement(4090, 10, true, direction));
  CHECK(direction == 1);
  CHECK(robot::As5600Calibration::directionFromMovement(10, 4090, true, direction));
  CHECK(direction == -1);
  CHECK(!robot::As5600Calibration::directionFromMovement(10, 10, true, direction));

  auto arm = robot::armEncoderPlaceholders();
  CHECK(!robot::validateEncoderLayout(arm));
  for (std::size_t i = 0; i < arm.size(); ++i)
    arm[i].multiplexer_channel = static_cast<int>(i);
  CHECK(robot::validateEncoderLayout(arm));
  arm[2].multiplexer_channel = arm[1].multiplexer_channel;
  CHECK(!robot::validateEncoderLayout(arm));
}
}  // namespace

int main() {
  testEndianAndSignedValues();
  testBoundaryAndSaturation();
  testMalformedAndReserved();
  testSyncAndFault();
  testConfigAndSafeBootstrap();
  testPortableMathPrimitives();
  testAs5600InitializationAndWraparound();
  testAs5600OffsetDirectionAndInvalidData();
  testAs5600Calibration();
  if (failures == 0) std::cout << "All Phase 1 and Phase 2 host tests passed\n";
  return failures == 0 ? 0 : 1;
}

