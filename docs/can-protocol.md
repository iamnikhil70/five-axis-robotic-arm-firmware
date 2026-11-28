# Proposed CAN protocol v1

## Compatibility status

This is a Phase 1 software contract, not a verified bus configuration. It uses Classical CAN 2.0A standard (11-bit) identifiers and data frames of at most 8 bytes. Multi-byte integers are little-endian and signed values use two's-complement representation.

The proposed bitrate is 500 kbit/s and ID `0x100` is SYNC. The reference bench firmware documents 250 kbit/s and assigns `0x100` to motor commands. The two protocols are not interoperable until both conflicts are resolved.

## Identifiers

| ID/range | Name | Status |
|---|---|---|
| `0x100` | SYNC | Proposed; conflicts with legacy motor command |
| `0x101` | STOP | Zero-length data frame; implemented in arm controller |
| `0x110` | STATE_COMMAND | Implemented codec |
| `0x200`-`0x204` | JOINT_COMMAND J1-J5 | Implemented codec |
| `0x280`-`0x284` | JOINT_FEEDBACK J1-J5 | Implemented codec; transport use pending |
| `0x301`-`0x303` | HEARTBEAT master/arm/wrist | Codec implemented; arm transmission implemented |
| `0x381`-`0x383` | FAULT master/arm/wrist | Implemented codec |

Ranges and payloads beyond SYNC are versioned proposed values because no standalone specification file exists in the repository. They require project-owner review before hardware integration.

## Payloads

| Frame | DLC | Bytes |
|---|---:|---|
| SYNC | 8 | `0..3` timestamp µs `uint32`; `4..5` sequence `uint16`; `6` protocol version (`1`); `7` reserved `0xFF` |
| STATE_COMMAND | 2 | `0` `RobotState`; `1` reserved `0xFF` |
| JOINT_COMMAND | 8 | `0..3` position µrad `int32`; `4..5` velocity mrad/s `int16`; `6` flags; `7` reserved `0xFF` |
| JOINT_FEEDBACK | 8 | `0..3` position µrad `int32`; `4..5` velocity mrad/s `int16`; `6` status; `7` reserved `0xFF` |
| FAULT | 8 | `0..1` `FaultCode`; `2` `RobotState`; `3` `NodeId`; `4..7` signed detail `int32` |
| HEARTBEAT | 8 | `0` `NodeId`; `1` `RobotState`; `2..3` `FaultCode`; `4..7` uptime ms `uint32` |
| STOP | 0 | No payload |

Physical values are converted before encoding: radians × 1,000,000 for position and rad/s × 1,000 for velocity. The current low-level encoder accepts integer scaled values so rounding policy remains an application concern.

`INT32_MIN` and `INT16_MIN` are reserved invalid sentinels for joint position and velocity. The encoder saturates out-of-range inputs to one above each negative sentinel or to the positive type maximum and reports saturation to the caller. Decoders reject sentinels, wrong IDs/DLCs, extended or remote frames, bad protocol versions, unknown enum values, and incorrect reserved bytes. Decoding never silently modifies an output into a valid value on failure.

## States and faults

States: Boot, Initializing, Disabled, Ready, Homing, Active, Stopping, Fault, EmergencyStop; `0xFF` is invalid/reserved.

Faults cover invalid configuration/initialization, CAN initialization/timeout/protocol, encoder initialization/data, limit/following error, pulse generation, watchdog, emergency stop, and internal error. `0xFFFF` is invalid/reserved. These wire values are implemented and unit-tested, while the detection and recovery policies are later-phase work.

