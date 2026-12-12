# Standalone Arduino bench sketches

See [commissioning log](../docs/hardware-commissioning-dec-2026.md) for wiring, CAN payloads, test results and unresolved faults. Open one matching .ino folder at a time in Arduino IDE (ESP32 core 3.3.8 used in conversation). These are not production targets.

- motor_a_original / motor_b_original: archived original successful individual 100 Hz test patterns; automatically repeat after startup. Use only mechanically unloaded with independent power cutoff; upload with motor power off.
- wrist_serial_test: consolidated finite constant-speed diagnostic, optional cosine ramp disabled by default. Serial 115200, commands 1/2/3/4/f/r/0.
- wrist_can_test: consolidated bench TWAI protocol, disabled motor pulses by default. Diagnostic counters and timeout. Not an exact archive of every intermediate sketch. No acceleration or joint limits; leave motor output disabled pending physical verification.
- gripper_ibt2_test: consolidated time-limited PWM test, disabled by default; previous H-bridge tests failed. Confirm reverse-current issue, supply and logic levels before enabling.
 
No new sketch was compiled or hardware-tested by the committer. Previously observed results refer to conversation versions, not these consolidated variants. Never use these sketches to run loaded or gravity-sensitive mechanisms without validated safety provisions.
