# Phase 1 and Phase 2 implementation status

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
| Initialization gating | Yes, shared logic and disabled stubs | Pass on host | Pass | Mock-only | Not run | Hardware safety chain and homing |
| ESP32 targets | Three environments/entry points | PlatformIO 6.2.0: all pass for placeholder `esp32dev` | N/A | No | Not run | Select exact boards and implement backends |
| Trajectory, kinematics, ROS bridge | No | No | No | No | No | Later phases |

Host command result: `./scripts/run-host-tests.sh` → `All Phase 1 and Phase 2 host tests passed` (exit 0).

Firmware command result: `pio run -e master -e arm_node -e wrist_node` with
PlatformIO 6.2.0 / Espressif32 8.0.0 → master SUCCESS, arm_node SUCCESS,
wrist_node SUCCESS (exit 0). The first run took 3m30s including tool downloads.

