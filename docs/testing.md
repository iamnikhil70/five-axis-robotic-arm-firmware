# Build and test procedure

## Host tests

Run `./scripts/run-host-tests.sh`. It compiles one C++17 executable with strict warnings and tests:

- little-endian byte layout and negative two's-complement values;
- signed minima/maxima, saturation and reserved sentinel avoidance;
- wrong DLC/ID, extended/remote frames, reserved bytes and protocol versions;
- known/unknown robot states and fault codes;
- default-invalid and valid PID/joint configuration behavior;
- safe bootstrap with output disable before configuration checks;
- mock interfaces, PID output saturation and configurable differential math.
- I2C initialization and TCA9548A one-hot channel selection;
- AS5600 wraparound, offset, direction, magnet/error status and stale timing;
- circular-mean encoder calibration across the raw-angle boundary.
- velocity/acceleration limiting and invalid timing;
- the specified joint velocity PID law, filtering, saturation and anti-windup;
- STEP/DIR polarity, enable safety, gear/microstep conversion and rate rejection;
- position tolerance, maximum following error, and fault-driven disable behavior.
- simultaneous independent J1–J3 scheduling and pulse commands;
- arm state transitions, references, feedback, heartbeat, STOP-compatible codec;
- CAN timeout, following-error, joint-limit, and encoder-failure shutdown.

These tests do not simulate mechanics, bus timing, ESP32 peripherals, electrical behavior or safety hardware.

## Firmware builds

Use `pio run -e master`, `pio run -e arm_node`, and `pio run -e wrist_node`. A build only proves compilation for the selected placeholder PlatformIO board/framework. It does not verify pins, peripherals, timing or motion safety.

