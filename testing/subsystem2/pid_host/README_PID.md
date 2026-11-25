# S2 bounded-motion PID replacement — commissioning version

## Scope and source
Prepared from zhiyu-l/inf2004-robot-car, prof-template, read on 25 Nov 2026.
Read source blobs:
- motion_control.c: 9e869b2909f810f4386ad9be1a763411b7f83523
- motion_control.h: 0ffd028d1ca802add762a223302edc835446cdb2
- encoder.h: 6c7e59f24ca7ec43cf82577ef095eab00e4ef25e

This is a replacement for bounded motion, NOT a conversion of every drive path.
No files have been pushed to GitHub. No local checkout has been modified.
The existing motor.c/.h and encoder.c/.h stay unchanged.

Replace:
  app_program/subsystem2/motion_control.c
  app_program/subsystem2/motion_control.h
Add:
  app_program/subsystem2/motion_pid_config.h
  app_program/subsystem2/motion_pid_core.h
The new helpers are header-only, so no extra .c build registration is needed.
Tests reside under testing/subsystem2/pid_host/; do not add these host stubs to
firmware include paths.

## Exact coverage
- Closed-loop signed wheel-speed estimates and independent wheel PID states.
- Existing bounded forward/back/turn APIs keep their names and units.
- Inner speed updates occur at >=50 ms, using actual elapsed time.
- Existing distance-completion rule is retained: average wheel-travel magnitude.
- Logical speed sign is forward positive for each wheel. Left raw encoder
  forward sign is -1; right is +1, following the existing odometer calibration.
- Separate continuous odometry survives per-command encoder reset.
- Motor writes remain in the owning task. No extra task or ISR motor writes.
- Manual handheld driving that calls motor_set_duty directly remains OPEN LOOP.
- A direct-duty AUTO routine outside motion_update also remains open loop.
- Existing heading/compass corrections outside S2 are not redesigned.

## Controller
The PWM request is directional feedforward plus P, integral and filtered D.
D is on measured speed, limiting target-step derivative kick. Set KD=0 for PI.
Conditional integration and an integral bound limit saturation windup.
The controller never commands opposite drive merely to brake overspeed.
The old encoder-distance duty corrections are removed, not stacked on PID.
The old direction-specific trims are retained ONLY as feedforward estimates.
Turns reduce the speed target over their final 25 mm of average wheel travel.
No assertion of angle accuracy or optimal braking is made.

## IMPORTANT behaviour/interface changes
1. The speed setting is now a wheel-speed target, not merely a duty mapping.
   Previous speeds of 2-3 cm/s may behave very differently. Retune physically.
2. Duties are capped at 60% during commissioning. Requested speeds up to
   50 cm/s remain accepted but may be unreachable, especially with this cap.
3. Changing speed during a move takes effect on the next due speed update.
4. Stop, fault, reset and new movement reset PID memory. Feedback speed_valid
   is false before the first sample, after stop, or if a sample is stale.
5. Feedback retains the +/-500 mm/s speed format. If either measured speed
   exceeds that range, speed_valid is false rather than silently overflowing.
   motion_get_pid_feedback provides float-valued diagnostics for logging.
6. Fault mask grows from THREE to FOUR bits. New MOTION_FAULT_CONTROL (bit 3)
   means time service failure, an observed >250 ms update gap, or >=1000 ms
   without count progress on either commanded wheel. It is not a diagnosis of
   the exact physical cause. Existing bits 0..2 preserve their meanings.
   TEAM.md/interface documentation and any 3-bit external serializers MUST
   be reviewed before integration. Do not transmit raw feedback structs.
7. Time/no-progress checks work only when motion_update executes. This is NOT
   an independent watchdog and cannot stop outputs while the owner is stuck.
8. Stopped-state motion_reset_encoders is explicit recovery and clears the
   new control latch too, after a successful motor stop. It does NOT authorise
   clearing ESTOP/overturn latches in the shared controller.
9. Odometry now uses unsigned modular subtraction for cumulative wrap-safe
   differences and saturates the uint32 mm result rather than wrapping it.
10. Every owner path that allows bounded movement must call motion_update
    frequently (recommend 10-20 ms). Existing AUTO paths must be audited:
    blocking scanner operations while motors are active must not starve it.
11. On disarm/ESTOP/ownership change, cancel active bounded motion using
    motion_stop as well as stopping hardware. A bare motor_stop_all does not
    clear motion.busy and cannot, by itself, cancel future PID updates.
    The shared controller must NOT call motion_update after an external stop
    unless it has cancelled the bounded motion. Existing single-owner safety
    responsibility remains with the controller; this package does not rewrite
    the shared app_main.c or claim to audit all its paths.
12. Automatic completion is not the same as successful movement: callers must
    inspect state/faults, not only !motion_is_busy().

## Host tests
Run from the package or after copying its files into the repository:
  python testing/subsystem2/pid_host/run_tests.py
Requires GCC with undefined-behaviour sanitizer (tested in a Linux host).
The script compiles the REAL replacement motion_control.c against fake motor,
encoder and clock APIs. It tests validation, busy/reset rules, speed signs,
turn directions, completion, fault latches/recovery, motor errors, time errors,
missed updates, no-edge timeout, timer wrap, stale feedback, cumulative travel,
anti-windup and a simplified first-order wheel-model convergence check.
This is NOT a Pico cross-build, hardware timing test, or real-car tuning.

## Before installing
1. Back up your current working tree. Compare with the source blob hashes;
   do not blindly overwrite local changes or a different revision.
2. Copy the four app_program files into the matching repository locations.
3. Run the host tests and your existing S2/integration tests. Some old tests
   asserting speed_valid=0 or only three fault bits require updated assertions.
4. Audit shared controller cancellation and AUTO update cadence as above.
5. Use your normal car build (REST=server WIFI_ONLY=0 REMOTE_DRIVE_TEST=1
   TEST=0 SMP=0, and any other existing required project build options).
   Do a clean target build. Host success does not prove that target linking
   or resource use is acceptable. No target build was possible here.

## Hardware commissioning — REQUIRED
Use a clear supervised area and an accessible way to remove motor power.
Begin raised-wheel at limited output and verify BOTH encoder signs before any
floor test. Wrong signs create positive feedback. A missing pulse stream only
triggers no-progress protection when updates keep running; noisy incorrect
pulses can defeat that check.
Log elapsed time, left/right target speed, measured speed, applied duty and
faults. Do not log excessively inside the real-time path.
Start with small forward/back targets, then turns. Confirm STOP/ESTOP/disarm
and mode transitions cancel active bounded motion and cannot restart it.
Tune each wheel under real floor load; the shared default gains are starting
values, not measured values. Change low-speed feedforward and gains carefully;
a high deadband feedforward can produce stop/start behaviour near crawl speed.
Recheck the no-edge threshold at the slowest supported speed. Hardware and
load may make the full requested speed range impossible.
Do not claim regulated handheld driving, calibrated distance/turn accuracy,
PID tuning completion, or safety certification on the basis of this package.

## Deliberate next integration step
Converting handheld control requires mapping its packed throttle/direction
commands into signed wheel-speed targets, routing them through this same owner,
and handling all manual stop/timeout/handover paths. Do not simply call this
bounded-motion controller concurrently with manual direct-duty writes.
