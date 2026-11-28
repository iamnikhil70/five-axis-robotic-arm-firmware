# Phase 1 through Phase 4 implementation status

Evidence recorded on 2026-11-28:

| Feature | Implemented | Compilation | Unit test | Simulation | Hardware test | Remaining |
|---|---:|---|---|---|---|---|
| Shared types/configuration | Yes | g++ 14.2.0: pass | Pass | Not applicable | Not run | Populate verified values |
| States/fault codes | Yes, proposed wire values | Pass | Pass | No | Not run | Owner review and recovery policy |
| CAN serialization | Yes, proposed v1 subset | Pass | Pass | No bus simulation | Not run | Reconcile 250/500 kbit/s and ID `0x100`; finalize remaining frames |
| PID primitive | Yes | Pass | Pass | No plant simulation | Not run | Gains, loop timing, integration |
| Differential mapper | Yes | Pass | Pass | Mathematical test only | Not run | Measured coefficients/calibration |
| Interfaces and mocks | Yes | Pass | Pass | Mock-only | Not run | TWAI, AS5600, clock and RMT backends |
| AS5600 driver and TCA9548A selection | Yes | Host and ESP32 targets pass | Pass: wrap, offset, direction, status, stale, calibration | Mock I2C only | Not run | Verified pins/channels, electrical and physical validation |
| STEP/DIR motor abstraction | Yes | Host and ESP32 targets pass | Pass | Mock GPIO/pulses only | Not run | Pins, driver timing/polarity, motor data |
| RMT pulse generator | Yes, nonblocking adapter | ESP32 targets pass | Portable interface mocked | No timing simulation | Not run | Board-specific rate/timing verification |
| Joint PID and motion limits | Yes | Host and ESP32 targets pass | Pass | Mathematical/mock only | Not run | Per-joint gains, limits and commissioning |
| J1–J3 arm scheduler/state machine | Yes | Host and ESP32 targets pass | Pass | Three-axis mocks only | Not run | Wire verified hardware and commission |
| Arm CAN references/telemetry/faults | Yes | Host and ESP32 targets pass | Pass | Mock CAN only | Not run | Resolve bitrate/ID conflict and bus-test |
| ESP32 TWAI adapter | Yes, 11-bit/250/500 kbit/s | arm target passes | Host interface mocked | No bus simulation | Not run | Pins, transceiver, termination and timing |
| Initialization gating | Yes, shared logic and disabled stubs | Pass on host | Pass | Mock-only | Not run | Hardware safety chain and homing |
| ESP32 targets | Three environments/entry points | PlatformIO 6.2.0: all pass for placeholder `esp32dev` | N/A | No | Not run | Select exact boards and implement backends |
| Trajectory, kinematics, ROS bridge | No | No | No | No | No | Later phases |

Host command result: `./scripts/run-host-tests.sh` → `All Phase 1 through Phase 4 host tests passed` (exit 0).

Firmware command result: `pio run -e master -e arm_node -e wrist_node` with
PlatformIO 6.2.0 / Espressif32 8.0.0 → master SUCCESS, arm_node SUCCESS,
wrist_node SUCCESS (exit 0). The first run took 3m30s including tool downloads.

