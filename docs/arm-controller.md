# J1–J3 arm controller

## Design

`ArmController` is a portable, nonblocking scheduler for three independent
joint controllers. Its `tick()` method drains a bounded number of CAN frames,
runs each due local position loop once, and schedules feedback and heartbeat
frames. It never waits for a CAN response and never generates STEP pulses in a
software delay loop.

Each J1–J3 channel has its own:

- CAN joint reference and validity flag;
- output encoder and position/velocity sample history;
- control-loop rate and next-run deadline;
- position PID, velocity/acceleration limiter, STEP/DIR motor, and RMT pulse
  generator;
- position limits, tolerance, and maximum following error.

When multiple deadlines are due, all three channels are processed during the
same `tick()`. PID closure remains entirely on the arm ESP32. CAN carries
references and telemetry, not high-frequency feedback-loop traffic.

## State machine

- `Boot` → `Initializing` during `begin()`.
- Successful CAN, encoder, motor, and initial-position validation enters
  `Disabled`; outputs remain disabled.
- A valid CAN state command moves `Disabled` → `Ready`.
- `Ready` → `Active` requires valid references for all three joints and enables
  all three local controllers.
- STOP or a Disabled command stops all axes and returns to `Disabled`.
- EmergencyStop disables every axis and reports `EmergencyStopActive`.
- Configuration, CAN, encoder, limit, following-error, scheduling, or pulse
  failures disable every axis and latch `Fault`.

Fault/E-stop recovery is intentionally not automatic. A later reviewed reset
policy and physical safety chain are required.

## CAN behavior

The controller receives J1–J3 `JOINT_COMMAND` frames plus state and STOP frames.
It rejects malformed frames, references outside configured joint/velocity
limits, and activation without all three references. Relevant valid traffic
refreshes communication supervision. Timeout while Ready or Active stops all
axes and reports `CanTimeout`.

It transmits:

- independent J1–J3 feedback frames on a configurable period;
- an arm-node heartbeat containing node, state, fault, and uptime;
- a fault frame containing the latched fault and joint index/detail.

The ESP32 TWAI adapter accepts only Classical 11-bit frames and explicitly
supports 250 or 500 kbit/s. That does not resolve the documented legacy/new
protocol conflict; the final bus bitrate and ID ownership remain pending.

## Integration status

The arm scheduler, protocol handling, and three-axis behavior are compiled and
host-tested with mocked CAN, encoders, GPIO, and pulse generators. The firmware
entry point remains safe-disabled because final GPIOs, encoder channels, motor
constants, PID gains, limits, CAN wiring/bitrate, and RMT timing have not been
provided. No physical encoder, motor, CAN bus, simultaneous motion, or fault
response test has been performed.

