# Hardware configuration placeholders

No final pin mapping or mechanical/electrical constant is encoded in Phase 1. Unknown floating-point values default to NaN, GPIOs to `-1`, and CAN bitrate to `0`; validation rejects all of them.

Required before hardware work:

- exact ESP32 board variants and safe TWAI, I2C, step, direction, enable, fault and limit GPIOs;
- transceivers, termination, topology, bus length and reconciled CAN bitrate;
- motor step angle/current/rated speed, driver model/polarity, microstepping and safe pulse rates;
- gear ratios, direction conventions, joint limits, homing method and gravity-load retention;
- AS5600 orientation, offsets, wrap behavior and bus/multiplexer topology;
- measured J4/J5 2×2 differential matrix and two offsets;
- physical emergency stop, power isolation, limit switches and safe commissioning procedure;
- gripper actuator/sensing/interface and confirmed physical DOF naming.

`esp32dev` in `platformio.ini` is a toolchain placeholder, not a final board selection. The firmware entry points do not configure output pins.

All five AS5600 devices have fixed address `0x36`. The implemented layout
therefore requires a TCA9548A (or an explicitly reviewed equivalent isolation
scheme) with a unique channel per encoder. See `encoders.md`; channel and GPIO
placeholders intentionally fail validation until populated.

Phase 3 additionally requires verified STEP/DIR/enable GPIOs and polarity,
motor full-step angle, microstep switch settings, transmission ratio, driver
minimum pulse width, maximum reliable pulse frequency, and joint velocity and
acceleration bounds. Compilation does not validate any of these values.

