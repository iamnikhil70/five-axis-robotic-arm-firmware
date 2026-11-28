#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>

#include "robot/can_protocol.hpp"
#include "robot/as5600.hpp"
#include "robot/arm_controller.hpp"
#include "robot/config.hpp"
#include "robot/encoder_layout.hpp"
#include "robot/mocks.hpp"
#include "robot/joint_controller.hpp"
#include "robot/motion_limit.hpp"
#include "robot/step_dir_motor.hpp"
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

  const auto heartbeat = robot::can::encodeHeartbeat(
      {robot::NodeId::Arm, robot::RobotState::Active,
       robot::FaultCode::None, 1234});
  robot::can::HeartbeatPayload heartbeat_out{};
  CHECK(robot::can::decodeHeartbeat(heartbeat, robot::NodeId::Arm,
                                    heartbeat_out) == robot::can::DecodeStatus::Ok);
  CHECK(heartbeat_out.state == robot::RobotState::Active &&
        heartbeat_out.uptime_ms == 1234);
  CHECK(robot::can::decodeStop(robot::can::encodeStop()) ==
        robot::can::DecodeStatus::Ok);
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

robot::JointConfig validJointConfig() {
  robot::JointConfig config{};
  config.id = robot::JointId::J1;
  config.step_gpio = 10;
  config.direction_gpio = 11;
  config.enable_gpio = 12;
  config.encoder_bus_channel = 0;
  config.motor_step_angle_deg = 1.8;
  config.gear_ratio = 10.0;
  config.min_position_rad = -2.0;
  config.max_position_rad = 2.0;
  config.encoder_offset_rad = 0.0;
  config.max_step_rate_hz = 20000.0;
  config.max_velocity_rad_s = 2.0;
  config.max_acceleration_rad_s2 = 10.0;
  config.control_loop_hz = 100.0;
  config.position_tolerance_rad = 0.01;
  config.max_following_error_rad = 0.5;
  config.microsteps = 16;
  config.pid = {2.0, 0.5, 0.25, 0.0, -2.0, 2.0, -1.0, 1.0};
  return config;
}

void testVelocityAccelerationLimiter() {
  robot::VelocityAccelerationLimiter limiter(2.0, 4.0);
  double velocity = 0.0;
  CHECK(limiter.update(10.0, 0.1, velocity));
  CHECK(std::abs(velocity - 0.4) < 1e-12);
  CHECK(limiter.update(10.0, 1.0, velocity));
  CHECK(std::abs(velocity - 2.0) < 1e-12);
  CHECK(limiter.update(-2.0, 0.25, velocity));
  CHECK(std::abs(velocity - 1.0) < 1e-12);
  CHECK(!limiter.update(0.0, 0.0, velocity));
}

void testVelocityPidLawAndAntiWindup() {
  robot::PIDConfig config{2.0, 1.0, 0.5, 0.0, -1.0, 1.0, -0.5, 0.5};
  robot::PIDController pid(config);
  double output = 0.0;
  CHECK(pid.updateVelocityCommand(0.1, 0.2, 0.3, 0.1, output));
  CHECK(std::abs(output - 0.41) < 1e-12);
  pid.reset();
  CHECK(pid.updateVelocityCommand(10.0, 0.0, 0.0, 0.1, output));
  CHECK(output == 1.0);
  CHECK(pid.integralTerm() == 0.0);

  robot::PIDConfig filtered{0.0, 0.0, 1.0, 2.0, -10.0, 10.0, -1.0, 1.0};
  robot::PIDController derivative(filtered);
  CHECK(derivative.updateVelocityCommand(0.0, 0.0, 0.0, 0.01, output));
  CHECK(derivative.updateVelocityCommand(0.0, 1.0, 0.0, 0.01, output));
  CHECK(derivative.filteredMeasuredVelocity() > 0.0 &&
        derivative.filteredMeasuredVelocity() < 1.0);
  CHECK(output < 0.0);
}

void testStepDirMotorAndJointController() {
  const auto joint_config = validJointConfig();
  robot::mock::Gpio gpio;
  robot::mock::PulseGenerator pulses;
  robot::StepDirConfig motor_config{
      joint_config.direction_gpio, joint_config.enable_gpio,
      joint_config.direction_inverted, joint_config.enable_active_low,
      joint_config.motor_step_angle_deg, joint_config.microsteps,
      joint_config.gear_ratio, joint_config.max_step_rate_hz};
  robot::StepDirMotor motor(gpio, pulses, motor_config);
  CHECK(motor.begin());
  CHECK(!motor.enabled() && gpio.values[joint_config.enable_gpio]);
  CHECK(!motor.commandJointVelocity(0.1));
  CHECK(motor.setEnabled(true));
  CHECK(motor.commandJointVelocity(0.1));
  CHECK(gpio.values[joint_config.direction_gpio]);
  CHECK(std::abs(motor.lastStepRateHz() - 509.2958178940651) < 1e-9);
  CHECK(motor.commandJointVelocity(-0.1));
  CHECK(!gpio.values[joint_config.direction_gpio]);
  CHECK(!motor.commandJointVelocity(10.0));
  CHECK(!pulses.enabled() && motor.lastStepRateHz() == 0.0);
  motor.disable();
  CHECK(!motor.enabled() && !pulses.enabled());

  robot::mock::Gpio control_gpio;
  robot::mock::PulseGenerator control_pulses;
  robot::StepDirMotor control_motor(control_gpio, control_pulses, motor_config);
  robot::JointController controller(joint_config, control_motor);
  CHECK(controller.begin());
  CHECK(controller.setActive(true));
  robot::JointControlResult result{};
  CHECK(controller.update({0.1, 0.3}, 0.0, 0.2, 0.01, result));
  CHECK(std::abs(result.requested_velocity_rad_s - 0.4505) < 1e-12);
  CHECK(std::abs(result.limited_velocity_rad_s - 0.1) < 1e-12);
  CHECK(result.error_state == robot::PositionErrorState::Tracking);
  CHECK(result.commanded);

  CHECK(!controller.update({1.0, 0.0}, 0.0, 0.0, 0.01, result));
  CHECK(result.error_state == robot::PositionErrorState::FollowingError);
  CHECK(!controller.active() && !control_motor.enabled());

  robot::PositionErrorMonitor monitor(0.01, 0.5);
  CHECK(monitor.evaluate(0.005) == robot::PositionErrorState::WithinTolerance);
  CHECK(monitor.evaluate(0.1) == robot::PositionErrorState::Tracking);
  CHECK(monitor.evaluate(-0.6) == robot::PositionErrorState::FollowingError);
}

robot::ArmNodeConfig validArmConfig() {
  robot::ArmNodeConfig config{};
  for (std::size_t i = 0; i < robot::kArmJointCount; ++i) {
    config.joints[i] = validJointConfig();
    config.joints[i].id = static_cast<robot::JointId>(i);
    config.joints[i].step_gpio = 20 + static_cast<int>(i) * 3;
    config.joints[i].direction_gpio = 21 + static_cast<int>(i) * 3;
    config.joints[i].enable_gpio = 22 + static_cast<int>(i) * 3;
    config.joints[i].encoder_bus_channel = static_cast<int>(i);
    config.joints[i].max_acceleration_rad_s2 =
        10.0 * static_cast<double>(i + 1);
  }
  config.can_bitrate = 500000;
  config.communication_timeout_us = 50000;
  config.feedback_period_us = 10000;
  config.heartbeat_period_us = 20000;
  return config;
}

robot::StepDirConfig motorConfig(const robot::JointConfig& joint) {
  return {joint.direction_gpio, joint.enable_gpio, joint.direction_inverted,
          joint.enable_active_low, joint.motor_step_angle_deg,
          joint.microsteps, joint.gear_ratio, joint.max_step_rate_hz};
}

struct ArmFixture {
  ArmFixture()
      : config(validArmConfig()),
        motor0(gpio0, pulse0, motorConfig(config.joints[0])),
        motor1(gpio1, pulse1, motorConfig(config.joints[1])),
        motor2(gpio2, pulse2, motorConfig(config.joints[2])),
        controller0(config.joints[0], motor0),
        controller1(config.joints[1], motor1),
        controller2(config.joints[2], motor2),
        encoder_ptrs{{&encoders[0], &encoders[1], &encoders[2]}},
        controller_ptrs{{&controller0, &controller1, &controller2}},
        arm(config, clock, can, encoder_ptrs, controller_ptrs) {}

  void queueReferences(double j1, double j2, double j3) {
    can.received.push_back(robot::can::encodeJointCommand(
        robot::JointId::J1, static_cast<std::int64_t>(j1 * 1000000.0), 0, 0));
    can.received.push_back(robot::can::encodeJointCommand(
        robot::JointId::J2, static_cast<std::int64_t>(j2 * 1000000.0), 0, 0));
    can.received.push_back(robot::can::encodeJointCommand(
        robot::JointId::J3, static_cast<std::int64_t>(j3 * 1000000.0), 0, 0));
  }

  void activate() {
    can.received.push_back(
        robot::can::encodeStateCommand(robot::RobotState::Ready));
    can.received.push_back(
        robot::can::encodeStateCommand(robot::RobotState::Active));
    arm.tick();
  }

  robot::ArmNodeConfig config;
  robot::mock::Clock clock;
  robot::mock::CanBus can;
  std::array<robot::mock::Encoder, 3> encoders;
  robot::mock::Gpio gpio0, gpio1, gpio2;
  robot::mock::PulseGenerator pulse0, pulse1, pulse2;
  robot::StepDirMotor motor0, motor1, motor2;
  robot::JointController controller0, controller1, controller2;
  std::array<robot::IEncoder*, 3> encoder_ptrs;
  std::array<robot::JointController*, 3> controller_ptrs;
  robot::ArmController arm;
};

void testArmThreeAxisOperationAndTelemetry() {
  ArmFixture fixture;
  CHECK(fixture.arm.begin());
  CHECK(fixture.arm.state() == robot::RobotState::Disabled);
  fixture.queueReferences(0.1, 0.2, 0.3);
  fixture.activate();
  CHECK(fixture.arm.state() == robot::RobotState::Active);
  fixture.encoders[0].position_rad = 0.01;
  fixture.encoders[1].position_rad = 0.02;
  fixture.encoders[2].position_rad = 0.03;
  fixture.clock.advance(10000);
  fixture.arm.tick();
  CHECK(fixture.pulse0.enabled() && fixture.pulse1.enabled() &&
        fixture.pulse2.enabled());
  CHECK(fixture.pulse0.rate_hz != fixture.pulse1.rate_hz &&
        fixture.pulse1.rate_hz != fixture.pulse2.rate_hz);

  int feedback_count = 0;
  std::array<std::int32_t, 3> feedback_positions{};
  for (const auto& frame : fixture.can.transmitted) {
    if (frame.id >= robot::can::jointFeedbackId(robot::JointId::J1) &&
        frame.id <= robot::can::jointFeedbackId(robot::JointId::J3)) {
      const auto index = static_cast<std::size_t>(
          frame.id - robot::can::jointFeedbackId(robot::JointId::J1));
      robot::can::JointFeedbackPayload feedback{};
      CHECK(robot::can::decodeJointFeedback(
                frame, static_cast<robot::JointId>(index), feedback) ==
            robot::can::DecodeStatus::Ok);
      feedback_positions[index] = feedback.position_urad;
      ++feedback_count;
    }
  }
  CHECK(feedback_count == 3);
  CHECK(feedback_positions[0] == 10000 && feedback_positions[1] == 20000 &&
        feedback_positions[2] == 30000);
  fixture.clock.advance(10000);
  fixture.arm.tick();
  bool heartbeat_seen = false;
  for (const auto& frame : fixture.can.transmitted) {
    if (frame.id == robot::can::heartbeatId(robot::NodeId::Arm)) {
      robot::can::HeartbeatPayload heartbeat{};
      CHECK(robot::can::decodeHeartbeat(frame, robot::NodeId::Arm, heartbeat) ==
            robot::can::DecodeStatus::Ok);
      CHECK(heartbeat.state == robot::RobotState::Active);
      heartbeat_seen = true;
    }
  }
  CHECK(heartbeat_seen);
  fixture.can.received.push_back(robot::can::encodeStop());
  fixture.arm.tick();
  CHECK(fixture.arm.state() == robot::RobotState::Disabled);
  CHECK(!fixture.pulse0.enabled() && !fixture.pulse1.enabled() &&
        !fixture.pulse2.enabled());
}

void testArmTimeoutAndFollowingErrorFaults() {
  ArmFixture timeout_fixture;
  CHECK(timeout_fixture.arm.begin());
  timeout_fixture.queueReferences(0.1, 0.1, 0.1);
  timeout_fixture.activate();
  timeout_fixture.clock.advance(50001);
  timeout_fixture.arm.tick();
  CHECK(timeout_fixture.arm.state() == robot::RobotState::Fault);
  CHECK(timeout_fixture.arm.fault() == robot::FaultCode::CanTimeout);
  CHECK(!timeout_fixture.pulse0.enabled() && !timeout_fixture.pulse1.enabled() &&
        !timeout_fixture.pulse2.enabled());

  ArmFixture following_fixture;
  CHECK(following_fixture.arm.begin());
  following_fixture.queueReferences(0.1, 0.6, 0.1);
  following_fixture.activate();
  following_fixture.clock.advance(10000);
  following_fixture.arm.tick();
  CHECK(following_fixture.arm.state() == robot::RobotState::Fault);
  CHECK(following_fixture.arm.fault() == robot::FaultCode::FollowingError);
  bool fault_seen = false;
  for (const auto& frame : following_fixture.can.transmitted) {
    if (frame.id == robot::can::faultId(robot::NodeId::Arm)) fault_seen = true;
  }
  CHECK(fault_seen);

  ArmFixture limit_fixture;
  CHECK(limit_fixture.arm.begin());
  limit_fixture.queueReferences(0.1, 3.0, 0.1);
  limit_fixture.arm.tick();
  CHECK(limit_fixture.arm.fault() == robot::FaultCode::LimitActive);

  ArmFixture encoder_fixture;
  CHECK(encoder_fixture.arm.begin());
  encoder_fixture.queueReferences(0.1, 0.1, 0.1);
  encoder_fixture.activate();
  encoder_fixture.encoders[2].read_result = false;
  encoder_fixture.clock.advance(10000);
  encoder_fixture.arm.tick();
  CHECK(encoder_fixture.arm.fault() == robot::FaultCode::EncoderInvalid);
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
  testVelocityAccelerationLimiter();
  testVelocityPidLawAndAntiWindup();
  testStepDirMotorAndJointController();
  testArmThreeAxisOperationAndTelemetry();
  testArmTimeoutAndFollowingErrorFaults();
  if (failures == 0)
    std::cout << "All Phase 1 through Phase 4 host tests passed\n";
  return failures == 0 ? 0 : 1;
}

