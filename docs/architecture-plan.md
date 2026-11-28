# Architecture and implementation plan

**Status:** Phase 1 portable foundation implemented, host-tested, and compiled
for the placeholder ESP32 board. Simulation and hardware tests remain unverified;
see `implementation-status.md`.

The Phase 2 AS5600/TCA9548A subsystem is also implemented and mock-tested. It
has not been electrically or physically tested.

The Phase 3 STEP/DIR, RMT pulse-generation, joint PID, limiting, and
following-error primitives are implemented and mock-tested. Motor hardware and
closed-loop physical behavior remain untested.

The Phase 4 J1–J3 arm scheduler, state machine, CAN supervision/telemetry, and
fault handling are implemented and three-axis mock-tested. The high-frequency
loops are local and nonblocking. Physical CAN, encoder, motor, and simultaneous
motion behavior remain untested.

## 1. Repository inspection

The reference repository is [iamnikhil70/ros2-robotic-arm-simulation](https://github.com/iamnikhil70/ros2-robotic-arm-simulation). Its README and selected source files describe two separate milestones:

- A ROS 2 Humble one-joint simulation. The publisher sends Float64 radians to /joint1/command every four seconds; the simulator publishes /joint_states using a first-order response with K=2.0 and dt=0.02 s.
- An ESP32 TWAI dual-stepper bench controller. Its README reports CAN at 250 kbit/s, CAN ID 0x100, one-byte fixed commands, two TB6600-class drivers, 1/16 microstepping, and synchronized two-motor moves. The firmware uses blocking delayMicroseconds loops. These are statements in the source repository; they have not been independently reproduced during this inspection.

The repository began with no source firmware. Phase 1 now implements a proposed,
versioned portable contract while leaving unspecified hardware values invalid by
default and configurable.

## 2. Proposed architecture

Use PlatformIO and C++ with three separately built controller applications and one shared, hardware-independent core:

- Master: robot state machine, command validation, joint-space trajectory generation, CAN coordination, telemetry supervision, fault aggregation, and kinematics extension points.
- Arm node: J1-J3 encoder acquisition, per-joint position loops, bounded step-frequency references, step generation, and local fault reporting.
- Wrist node: J4-J5 joint-space loops and a separate configurable differential transform from joint references to motor references.
- Shared core: explicit-unit data types, configuration, CAN frame encode/decode, PID, trajectory primitives, state/fault definitions, differential mapping, and interfaces for clocks, encoders, CAN, and pulse generation.
- Host-side tests/simulation: exercise portable control, protocol, limits, and differential math without pretending to model real mechanics. A later ROS 2 bridge can connect the existing one-joint demo to the new joint command/feedback interface; it is not part of the first firmware phase.

Suggested layout:

    platformio.ini
    README.md
    docs/{architecture,hardware_assumptions,can_protocol,control,safety,testing,implementation_status}.md
    common/include/robot/{types,config,can_protocol,pid,trajectory,differential,state,faults}.hpp
    master/{include,src}
    arm_node/{include,src}
    wrist_node/{include,src}
    simulation/
    tests/

Keep the three firmware targets independent in PlatformIO and keep control/protocol logic testable without ESP32 headers. Prefer a nonblocking hardware-timed pulse backend such as ESP32 RMT; do not carry forward the reference firmware's blocking pulse loops.

## 3. Hardware assumptions and unresolved inputs

The brief confirms five rotary joints, five stepper motors, a separate unspecified gripper, a J4/J5 wrist differential, AS5600 output encoders, three ESP32 boards, CAN, TB6600-class drivers, a 24 V motor supply, and CANable 2.0 for monitoring.

Do not encode placeholder values as verified. Before hardware integration, obtain:

- Exact ESP32 variants and safe GPIO assignments for TWAI, I2C, step/direction, driver enable/fault, and limits.
- Motor step angle, current, voltage, rated speed, driver model/configuration and input polarity; microstep settings; transmission ratios; directions; and allowable pulse rates per joint.
- Encoder mounting orientation, zero offsets, cable/bus topology, TCA9548A use/address/channels or alternative buses, and measured wraparound behavior.
- Mechanical joint limits, homing method, limit switch placement, gravity-loaded axes, brakes/counterbalance, and safe power-removal behavior.
- The measured J4/J5 differential matrix A and offset b, including sign conventions and whether encoders report the two output joint coordinates independently.
- Gripper actuator, sensing, controller allocation, and reserved CAN behavior.
- CAN transceiver/termination layout, bus length, actual bitrate, message period budget, and verified timeout bounds.
- Verified arm DOF count and joint naming across the simulation and physical design.

## 4. Integration findings and risks

1. **CAN bitrate mismatch:** existing bench docs say 250 kbit/s; the new brief proposes 500 kbit/s. Select one only after checking every node and bus timing.
2. **CAN identifier collision:** existing firmware uses 0x100 for motor commands; the new proposal assigns 0x100 to SYNC. Do not connect the legacy controller and proposed protocol on one bus until this is reconciled.
3. **Axis-count mismatch:** source roadmap mentions a 7-DOF arm, while this brief defines J1-J5 plus a separate gripper. Confirm the physical model before naming interfaces or adding kinematics.
4. **Open-loop legacy motion:** the source firmware reports fixed pulse commands and blocking moves; the new target requires encoder feedback, asynchronous communication, and local closed-loop control. Treat the legacy firmware as a bench reference, not a reusable safety/control implementation.
5. **Unverified geometry and transmission:** forward/inverse kinematics and differential coefficients cannot be finalized without dimensions and calibration.
6. **Safety boundary:** CAN STOP and software state are not a certified E-stop. Independent power/driver isolation, physical E-stop, limit switches, and gravity-load retention must be designed and validated separately.

## 5. Implementation phases

0. Resolve interface questions and record hardware configuration as explicit placeholders; agree on protocol ownership, bitrate, and arm DOF.
1. Build the portable core: units/configuration, checked CAN serialization, fault/state types, PID with measurement derivative/filtering/anti-windup/saturation, and differential mapper. Add host unit tests for boundary, invalid, and wraparound cases.
2. Add mockable hardware interfaces and simulation for encoder status, CAN transport, and pulse scheduling. Confirm commands cannot move the robot before validated initialization/homing.
3. Add node applications: nonblocking CAN receive/transmit, heartbeat/timeouts, watchdog integration, local limits/following-error checks, and RMT pulse output. Keep outputs disabled by default.
4. Add synchronized trapezoidal joint-space trajectories and time-stamped references; test speed/acceleration bounds and interrupted/faulted motion behavior.
5. Add forward/inverse kinematics only when measured geometry and reachable workspace are specified. Keep Cartesian six-dimensional control out of scope unless the actual robot supports it.
6. Integrate against the ROS 2 simulation using an explicit adapter and a versioned command/feedback contract; expand beyond its current one-joint Float64 interface only as a separate, reviewed change.
7. Commission with current-limited bench tests and physical safety hardware. Record build, test, simulation, and hardware evidence independently for every feature.

After each phase, build affected targets, run relevant tests, update docs, and report unverified items. Never infer hardware success from compilation or simulation.

## 6. Current status

| Area | Implemented | Compiled | Unit-tested | Simulated | Hardware-tested | Pending |
|---|---:|---:|---:|---:|---:|---:|
| Repository and planning docs | Yes | N/A | N/A | N/A | N/A | Hardware reconciliation |
| Controller firmware | Safe-disabled stubs | Three placeholder targets pass | Bootstrap only | No | No | Hardware backends and commissioning |
| CAN protocol | Proposed v1 codecs | Host: yes | Yes | No | No | Confirm bitrate, IDs, timing and remaining frames |
| Motion and safety logic | PID primitive and init gating only | Host: yes | Yes | Mocks only | No | Full loops, safety chain and validation |
| ROS 2 integration | No | N/A | No | Existing one-joint source only | Not verified here | Define bridge contract |
