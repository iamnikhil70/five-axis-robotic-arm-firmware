# Five-Axis Robotic Arm Firmware

Firmware foundation for a distributed five-axis, stepper-driven arm. Phase 1
provides the portable core and safe-disabled controller targets. Phase 2 adds a
portable AS5600/TCA9548A encoder subsystem with host tests. It does **not**
provide commissioned motor control.

Phase 3 adds portable STEP/DIR conversion, joint velocity control, filtered PID,
velocity/acceleration limiting, following-error monitoring, and an ESP32 RMT
pulse backend. See [docs/motor-control.md](docs/motor-control.md). All motor
configuration remains invalid-by-default and no physical motor test is claimed.

Phase 4 adds the nonblocking J1–J3 arm-node scheduler, local encoder/PID loops,
state supervision, joint/following limits, CAN references, feedback, heartbeat,
timeout handling, fault reporting, and an ESP32 TWAI adapter. See
[docs/arm-controller.md](docs/arm-controller.md).

## Safety and scope

All motor outputs remain disabled. GPIO assignments, motor/driver data, transmission ratios, mechanical limits, encoder offsets, CAN wiring, and wrist differential coefficients are unresolved placeholders. A successful compile or host test is not a hardware test. CAN STOP is not a certified emergency stop; independent physical emergency-stop and power/driver isolation are required.

Phase 1 includes checked data/configuration types, state and fault definitions, Classical CAN serialization, portable PID calculation and differential-mapping primitives, hardware interfaces/mocks, and initialization gating. It intentionally excludes trajectory generation, complete controller loops, kinematics, ROS integration, calibration, homing, RMT/TWAI drivers, and hardware commissioning.

Phase 2 includes explicit ESP32 I2C initialization, TCA9548A channel selection,
AS5600 raw/status reads, radians conversion, multi-turn unwrapping, offset and
direction transforms, stale detection, and circular-mean zero calibration.
Arm and wrist layouts reserve three and two independently multiplexed sensors.
See [docs/encoders.md](docs/encoders.md).

## Structure

    common/include/robot/     portable types, config, protocol, math, interfaces, mocks
    firmware/include/robot/   shared safe bootstrap logic
    firmware/src/master/      master ESP32 entry point
    firmware/src/arm_node/    J1-J3 ESP32 entry point
    firmware/src/wrist_node/  J4-J5 ESP32 entry point
    tests/                    hardware-independent unit tests
    scripts/                  host test runner
    docs/                     architecture, protocol, assumptions, testing and status
    platformio.ini            master, arm_node and wrist_node environments

The PlatformIO board is currently `esp32dev` only as a compilation placeholder. It is not a verified board selection.

## Build and test

With PlatformIO installed:

```sh
pio run -e master
pio run -e arm_node
pio run -e wrist_node
```

Run portable tests without ESP32 hardware or PlatformIO:

```sh
./scripts/run-host-tests.sh
```

The test runner uses `CXX` when set, otherwise `c++`, with C++17 and warnings treated as errors.

## CAN compatibility warning

The proposed contract is Classical CAN 2.0A, 11-bit identifiers, payloads up to 8 bytes, little-endian multi-byte fields, proposed 500 kbit/s, and `0x100` for SYNC. The reference bench repository documents 250 kbit/s and uses `0x100` for motor commands. These systems are **not claimed interoperable**. Do not put them on the same bus until bitrate and identifier ownership are reconciled. See [docs/can-protocol.md](docs/can-protocol.md).

## Status

| Area | Implemented | Compiled | Unit-tested | Simulated | Hardware-tested | Pending verification |
|---|---:|---:|---:|---:|---:|---|
| Portable types/config | Yes | Host: yes | Yes | Mocks only | No | Hardware values |
| CAN encode/decode | Yes, proposed v1 | Host: yes | Yes | No | No | Protocol ownership, bitrate, timing |
| PID calculation primitive | Yes | Host: yes | Yes | No plant model | No | Gains, scheduling, control loop |
| Wrist differential mapper | Yes | Host: yes | Yes | Math only | No | Measured matrix and offsets |
| Hardware interfaces/mocks | Yes | Host: yes | Yes | Mock behavior only | No | ESP32 backends |
| AS5600/TCA9548A subsystem | Yes | Host and all ESP32 targets: yes | Yes | I2C mocks only | No | GPIO/channel assignment and physical validation |
| STEP/DIR and joint controller | Yes | Host and all ESP32 targets: yes | Yes | GPIO/pulse mocks only | No | Final motor data, pins, limits, tuning and commissioning |
| J1–J3 arm controller | Yes, safe-disabled integration | Host and all ESP32 targets: yes | Yes | Three-axis mocks only | No | Hardware configuration and bench validation |
| Controller entry points | Safe-disabled stubs | All three placeholder targets pass | Bootstrap gating host-tested | No | No | Board, GPIO, TWAI/RMT/encoder integration |
| Trajectory/kinematics/ROS | No | No | No | No | No | Later phases |

Detailed evidence and limitations are recorded in [docs/implementation-status.md](docs/implementation-status.md). The architecture and phase boundaries remain in [docs/architecture-plan.md](docs/architecture-plan.md).

## Hardware commissioning (December 2026)

Standalone Arduino bench sketches and user-reported commissioning observations are in [bench/](bench/README.md) and [the commissioning log](docs/hardware-commissioning-dec-2026.md). CAN status reception and initial individual motor rotation were observed, but wrist stalls and gripper H-bridge operation remain unresolved. Production targets remain safe-disabled.
