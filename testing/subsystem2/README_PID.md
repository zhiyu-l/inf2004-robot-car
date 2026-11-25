# S2 compatibility-first motion controller

## What changed
This package modifies the uploaded PID replacement, not a complete repository
checkout. It contains four firmware files, host-only test stubs/tests, and this
document. No GitHub writes, target cross-build, flashing or hardware tests were
performed. app_main.c, motor.c and encoder.c are NOT modified.

## Default: legacy duty mode
S2_PID_ENABLED defaults to 0 in motion_pid_config.h. Existing 2-3 cm/s AUTO
settings retain their old duty-label meaning, NOT true regulated crawl speed.
The compatibility branch restores speed*0.30 duty per mm/s, minimum 20,
maximum 100, forward right trim 2, reverse right trim 16, straight travel
balance (one duty point/5 mm, capped +/-8), turn approach taper over the final
25 mm (floor 16 plus trim), and the existing signed turn correction formula.
It preserves that formula rather than claiming to fix or validate turn control.
Completion still uses mean wheel-travel magnitude. Speed feedback is invalid
in legacy mode. Changing speed mid-move immediately reapplies base duties.
The new PID clock/gap/no-edge faults are not active in legacy mode; retain the
shared application's existing timeouts and safety checks. The 60% PID cap is
NOT a legacy cap. Legacy mode can command 100%, as the former mapping did.
This is compatibility of control policy, not a byte-for-byte restoration of
the old source or its struct ABI. Four-bit faults, diagnostic API and modular
odometry remain from the uploaded package.

## Opt-in experimental PID
Set S2_PID_ENABLED to 1 (or compile ALL relevant units with
-DS2_PID_ENABLED=1). This is commissioning only, not an AUTO-ready upgrade.
The minimum accepted target is 100 mm/s (10 cm/s). This is an engineering
restriction, NOT a measured minimum sustainable speed. Smaller speed requests
return MOTION_INVALID_PARAM and preserve the previous setting. Callers MUST
check this return value and must not begin movement on rejection. Existing
AUTO 2-3 cm/s requests therefore cannot be used unchanged in this mode.
Do NOT simply raise approach/crawl constants: sensing cadence, stopping,
turning, cancellation and approach distances require physical revalidation.
Default legacy mode is the intended compatibility choice for existing AUTO.

Experimental feedforward is target_mm_s*0.11 plus the old direction trims.
0.11 is only a candidate informed by unloaded endpoint ratios, not a measured
local slope or calibrated map. Running output has no mandatory minimum.
Initial per-wheel startup floors are left 20, right-forward 22, right-reverse
36 duty points, bounded by the PID cap. Each floor is removed after the first
observed encoder-count change for that wheel OR 200 ms, whichever occurs first.
They are inherited starting guesses, not measured breakaway thresholds.
There is no repeated kick or automatic retry. Any count change counts as
progress; this is not a direction/plausibility fault detector. Startup floor
clipping is outside the core's integral anti-windup logic; its bounded brief
transient has NOT been physically validated.
Turn target taper never deliberately falls below the configured experimental
minimum speed. This changes turn approach behaviour and requires testing.
PID final output is capped at 60%. Requests up to 500 mm/s remain accepted
but need not be achievable. No opposite-direction braking is commanded.

Gains remain KP=0.08, KI=0.12, KD=0.001 and are UNVALIDATED defaults, not
calculated from this car. Independent wheel state gives independent outputs.
9.3 mm/s/duty and 34 ms are not established motor parameters. An assumed
fast/weak model is included as a regression stress case ONLY. Passing that
model does not establish hardware stability, friction behaviour or tuning.

## Installation
Back up local changes. Replace app_program/subsystem2/motion_control.c and
motion_control.h; add/replace motion_pid_config.h and motion_pid_core.h.
Do NOT copy testing/subsystem2/pid_host/include into firmware include paths.
The fake motor.h uses test IDs 0/1; the real firmware motor.h remains unchanged.
The pasted tkernel.h is included only as a host clock/type stub.
Run: python testing/subsystem2/pid_host/run_tests.py
The runner builds BOTH modes with GCC warnings-as-errors and UBSan.
Then perform a clean Pico build using your actual project configuration.
Existing firmware tests remain necessary; their compatibility is not proven
by the host suite. No target build has been performed here.

## Integration obligations retained
One owner task/core only. Stop/disarm/ESTOP/ownership handover must cancel
bounded motion with motion_stop(), not only motor_stop_all(). Otherwise later
motion_update calls can reapply duty (in either mode). This package does not
audit or rewrite all app_main.c safety paths. Preserve scanner/overturn/link
safety overrides. Do not allow manual and motion paths to compete for outputs.
Handheld direct motor_set_duty driving remains OPEN LOOP.
Review serializers/masks for the four-bit fault field; never transmit raw
feedback structs. Callers must inspect faults/state as well as !busy.
In PID mode service motion_update frequently (10-20 ms recommended); observed
gaps >250 ms, clock failure, or >=1000 ms without encoder progress latch the
control fault. These are polling checks, NOT an independent watchdog.
Explicit stopped-state encoder reset clears motion faults; it must not clear
external ESTOP or inversion latches. No physical performance/safety claim is
made. Begin supervised raised-wheel tests and revalidate under floor load.
