# Hardware commissioning log — 11–13 December 2026

Source: internship bench observations reported in the project conversation. These are not certified tests or independently measured results. Production firmware remains safe-disabled.

## CAN
- Hardware: two ESP32s, two SN65HVD-type transceivers, one CANable 2.0, SavvyCAN LAWICEL/SLCAN COM5. One ESP32 and CANable suffice for the bench.
- Provisional pins: TX GPIO21 → CTX, RX GPIO22 → CRX; common GND; verified 3.3 V supply for SN65HVD230 only. CANH→CANH, CANL→CANL; 120 ohms at each end, approximately 60 ohms across unpowered bus. Exact board/module and resistance readings not recorded.
- Initial bitrate mismatch (50,000 vs 500,000) and BUS OFF observed; diagnostics showed TEC 128 snapshot, REC 0, seven failed transmissions. Later screenshots showed RUNNING, zero errors, 82 accepted transmissions and status frames. Exact physical fix not recorded.
- Bench uses 500 kbit/s, standard 11-bit Classical CAN, not the older 250 kbit/s motor protocol. Production 0x100 is SYNC; do not mix protocols.
- Bench command 0x123 DLC2 signed bytes pitch and roll in pulses/s; A=p+r, B=p-r, each input +/-100; uncalibrated. 0x124 stop. 0x125 DLC7: p,r,A int16 LE,B int16 LE, flags (bit0 timeout, bit1 fault, bit2 pulses disabled). 500 ms watchdog, status every 250 ms. Example 05 FB gives A=0 B=10; 19 19 gives A=50 B=0; 32 00 both +50; 00 32 A=+50 B=-50; 00 00 stop. Disable repeated commands before stop. Status 00 00 00 00 00 00 05 observed; command reception not conclusively documented.
- SavvyCAN sender: bus 0, standard data frame, ID 0x123, length 2, hex bytes, optional 100ms repeat only with motor power off during diagnostics. CAN STOP is not an E-stop.

## Wrist motors and mechanical tests
- TB6600 A STEP25 DIR26; B STEP32 DIR33. Common signal ground; direct 3.3 V interface worked previously but compatibility remains unverified. Match input current/voltage to exact driver; do not assume buffer is mandatory.
- Both motors initially ran independently with 5000 us high/low, 100 pulses/s, 200 pulses each direction and 2 s pauses. Motor A low RPM noted. Simultaneous ramped tests stalled; constant speed tests moved both but suspected skipped steps. Later individual and driver-swap tests stalled on both motors/drivers; final wrist fault unresolved. Repeated linker errors missing setup()/loop() were addressed by fresh sketches; exact cause unconfirmed.
- Motor A drives small pulley → large intermediate pulley/gear → medium output gear. Assembly reported freely movable by hand unpowered; load stall persisted. Tooth counts, coupling type, ratios, microstep/current DIP settings, motor ratings and supply ratings unknown. No calibrated differential matrix or verified joint motion.
- Smooth-motion trials: 25–100 pulses/s cosine-shaped ramp, 100 pulses, 40 ramp pulses; stall reported. Baseline tests also used 25–50 Hz. Do not increase current blindly. Check winding pairs by resistance, not continuity alone for six-wire center taps; isolate unused taps and verify winding current rating. Never disconnect motor wires energized.
- Next: isolate load, verify common ground, actual supply under load, driver input signal, winding resistance and DIP settings; restore reliable single-axis operation before coupled tests.

## Gripper
- Johnson 300 RPM brushed DC geared motor, IBT-2/BTS7960. Proposed RPWM GPIO16, LPWM GPIO17, both EN GPIO23; regulated logic supply per module (typically 5 V), common ground, separate rated motor supply B+/B-, motor M+/M-. R_IS/L_IS unused. Confirm exact ESP32 variant and module logic compatibility. VN/GPIO39 is not a power output; VIN/5V availability depends on board. Never power motor from ESP32.
- PWM (10 kHz, 8 bit, duty 100/255) and digital full-duty 500 ms tests did not run the motor. Actual motor supply unspecified; user did not use SMPS and had no multimeter.
- Direct motor forward succeeded; reverse initially drew high current at low voltage. Possible diode, wiring or mechanical fault; cause unknown. User later reported motor ran, but reverse current and fix not documented. Do not reconnect H-bridge until bidirectional unloaded operation and acceptable current are confirmed. Inspect for polarity-dependent diode; never bypass current protection.
- Gripper H-bridge control, end stops, stall/current protection and CAN integration not verified.

## Safety and follow-up
Use supported/unloaded mechanics, verified rated current-limited/fused supplies, independent motor cutoff and hardware enable biasing. No live rewiring. Bench sketches are separate from PlatformIO production targets and are open loop; no encoder limits, PID, kinematics or certified safety. AS5600 integration/calibration remains pending. Test results should be recorded with measured values before enabling production firmware.
