# AS5600 encoder subsystem

## Implemented behavior

`As5600Encoder` is portable C++ and accesses hardware through `II2cBus` and
`IClock`. `Esp32I2cBus` adapts Arduino `TwoWire`; host tests use mocks.

Each read performs these operations:

1. Select exactly one configured TCA9548A channel using a one-hot control byte.
2. Read AS5600 STATUS (`0x0B`) and require magnet-detected (`MD`). By default,
   magnet-too-weak (`ML`) and magnet-too-strong (`MH`) are rejected.
3. Read the 12-bit RAW ANGLE registers (`0x0C`/`0x0D`). Reserved high bits or
   values outside 0–4095 are rejected.
4. Convert counts to radians using `2π / 4096`, unwrap changes across the
   0/4095 boundary, subtract the configured zero offset, and apply direction
   (`+1` or `-1`).
5. Timestamp the valid reading. `isStale()` becomes true when no valid sample
   exists or the configured timeout has elapsed since the last valid sample.

Failed reads do not update unwrap state or the last-valid timestamp.

## Wiring requirements

- Every AS5600 uses fixed 7-bit I2C address `0x36`. Multiple AS5600 sensors
  must not be placed directly on one un-multiplexed bus.
- Connect the ESP32 SDA/SCL pair to the TCA9548A upstream SDA/SCL pins. Connect
  each AS5600 to a separate downstream channel. The arm requires three unique
  channels for J1–J3; the wrist requires two unique channels for J4–J5.
- Configure the TCA9548A address (`0x70` by default, address pins may select
  `0x70`–`0x77`) and the unique channel for each sensor.
- Use a common ground and voltage levels compatible with the exact ESP32,
  multiplexer, and encoder modules. Verify whether breakout boards already
  contain pull-ups; size pull-ups for bus voltage, capacitance, wiring length,
  and selected clock rate. Do not blindly parallel multiple strong pull-ups.
- Keep encoder wiring away from motor/driver switching conductors and validate
  grounding, shielding, and noise margins on the actual assembly.
- GPIOs and channel assignments remain `-1` placeholders in this repository.
  No wiring map is claimed or enabled.

## Calibration procedure

1. Keep motor drivers disabled and make the joint mechanically safe.
2. Verify only the intended multiplexer channel is selected and confirm STATUS
   reports a detected magnet without weak/strong warnings throughout a full
   joint movement.
3. Move the joint to a repeatable mechanical reference whose joint angle is
   known. Collect several raw samples without crossing an unintended reference.
4. Feed samples to `As5600Calibration`. It uses a circular mean, so samples
   around count 0/4095 do not average incorrectly near half a turn.
5. Call `zeroOffsetRadians(known_position_rad, offset)` and store the result as
   that encoder's configured zero offset.
6. Move the joint a small known positive distance. Set direction to `+1` if the
   reported position increases, otherwise `-1`. The
   `directionFromMovement()` helper handles a single wrap boundary and rejects
   zero or exactly half-turn ambiguous motion.
7. Exercise the permitted joint range slowly and verify unwrap continuity,
   repeatability, limits, stale timeout behavior, and magnet status before any
   closed-loop use.

Calibration utilities calculate candidate values only. Persistent storage,
mechanical reference quality, and acceptance tolerances are pending. No
physical sensor or wiring test has been performed in this repository.

