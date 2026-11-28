# Stepper motor and joint control

## Implemented control path

Phase 3 provides portable `StepDirMotor`, `JointController`,
`PIDController`, `VelocityAccelerationLimiter`, and `PositionErrorMonitor`
classes. The ESP32 adapter uses RMT continuous-loop transmission, so pulse
generation does not use `delay()` or a blocking per-step loop.

The implemented joint-space control law is:

    q_dot_command = q_dot_reference
                    + Kp * position_error
                    + Ki * integral_error
                    - Kd * filtered_measured_joint_velocity

This output is a joint velocity. It is saturated, acceleration-limited, then
converted to STEP frequency using:

    step_rate = abs(q_dot_command) * gear_ratio
                * (360 / motor_step_angle_deg) * microsteps / (2*pi)

The DIR level represents the velocity sign with an optional configured
inversion. This is not torque control: TB6600-class drivers accept STEP/DIR
commands and do not expose commanded motor torque through this interface.

## Safety behavior and configuration

PID gains, motor pins, step angle, microstepping, gear ratio, pulse-rate limit,
joint velocity/acceleration limits, loop rate, tolerances, and following-error
limits default to invalid or unassigned values. Initialization fails and the
driver stays disabled until all are explicitly configured.

The controller disables the motor when:

- position error exceeds the configured maximum following error;
- loop `dt` is invalid or exceeds twice the configured nominal period;
- a velocity, limiter, GPIO, or pulse-generator command fails; or
- the controller is explicitly made inactive.

Position tolerance distinguishes settled/tracking status but does not invent a
hold policy. Mechanical limits, homing, limit switches, E-stop wiring, driver
fault inputs, gravity-load retention, watchdog integration, and commissioning
remain separate required work.

The ESP32 RMT backend requires a configured STEP GPIO, RMT tick frequency,
minimum STEP pulse width, and maximum step rate. Actual minimum/maximum usable
rates depend on RMT counter width, the chosen tick frequency, the exact ESP32,
and the stepper driver's timing requirements. These values are intentionally
not guessed in the node applications.

## Safe single-joint tuning procedure

Do not tune on an unrestricted or gravity-loaded mechanism. Use a physical
E-stop, current-limited supply, verified driver current and microstep settings,
hard travel protection, a low safe velocity/acceleration limit, and a second
person when the risk assessment requires it.

1. Disconnect or mechanically unload the joint where practical. Verify STEP,
   DIR, enable polarity, encoder direction, gear ratio, microstepping, and one
   commanded low-speed revolution with closed-loop correction disabled.
2. Verify encoder position increases for a positive command. Correct the
   configured direction rather than compensating with a PID gain sign.
3. Set `Ki = 0` and `Kd = 0`. Start with `Kp = 0`, a low output limit, a low
   acceleration limit, and a conservative maximum following error that still
   catches incorrect motion promptly.
4. Command a small position step away from mechanical limits. Increase `Kp`
   gradually until response is firm but not oscillatory. Stop immediately for
   wrong-direction motion, missed steps, excessive noise, limit approach, or
   growing following error.
5. Add measured-velocity damping (`Kd`) only if needed. Start small and use the
   derivative filter to avoid amplifying encoder quantization/noise. This term
   acts on measured joint velocity, not on setpoint derivative.
6. Add `Ki` last and only if repeatable steady-state position error remains.
   Increase slowly; verify output saturation and conditional anti-windup by
   commanding bounded disturbances and interrupted motion.
7. Repeat across the intended speed, direction, load, and range while logging
   position error, measured velocity, requested/limited velocity, step rate,
   saturation, and faults. Establish acceptance limits before enabling another
   joint.

This repository supplies software primitives and host mocks only. No motor,
TB6600, RMT timing, load, or physical closed-loop test has been performed.

