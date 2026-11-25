# Subsystem 2 - test log

Subsystem: Motion control (motor tests only; encoder, fault and floor-accuracy tests are not covered here) · Student ID: 2500648 · Code: `app_program/subsystem2/`

See `testing/README.md` for how to run tests and record results.

## Test cases

All cases are automated: one test image runs them in sequence and prints `[TEST] ID PASS|FAIL` lines on the console. Define a test here before running it. Test IDs never change; IDs S2-U27 to S2-U33 were dropped before any run and are not used.

| ID | What is tested | Requirement / interface | Steps / how | Expected result |
|---|---|---|---|---|
| S2-U01 | motor_set_duty rejects invalid motor IDs | FR4, IF-05 | After motor_init, call with motor 0, 3 and 255, duty 10. | All three return E_PAR; both PWM compare registers stay 0. |
| S2-U02 | motor_set_duty rejects duty outside -100..+100 | FR4, IF-05 | Duty 101, -101, 1000, -1000 on both motors. | All return E_PAR; compare registers stay 0. |
| S2-U03 | motor_set_duty before motor_init is refused | FR4, IF-05 | First check after boot, before motor_init: motor_set_duty(MOTOR_1, 10). | Returns E_OBJ. |
| S2-U04 | Boundary duties -100, 0, +100 are accepted | FR4, IF-05 | Each duty on both motors, then motor_stop_all. | All return E_OK. |
| S2-U05 | motor_stop_all zeroes both outputs | FR4, IF-05 | Both motors at 40, motor_stop_all, read compare registers (slices 4 and 5). | Returns E_OK; both compare registers read 0. |
| S2-U06 | Motor 2 positive duty maps to the correct PWM level | FR4 | motor_set_duty(MOTOR_2, +50); read slice 5 compare register. | Register = 3125 (50% of 6250). |
| S2-U07 | Motor 2 negative duty selects the opposite channel | FR4 | motor_set_duty(MOTOR_2, -50); read slice 5 compare register. | Register = 3125 << 16 (low half 0, high half 3125). |
| S2-U08 | Motor 1 direction is inverted relative to its request | FR4 | motor_set_duty(MOTOR_1, +50) then -50; read slice 4 compare register. | +50 gives high half 3125; -50 gives low half 3125. |
| S2-U09 | Full-scale duty reaches 100% PWM level | FR4 | +100 on motor 2 and motor 1; read compare registers. | Motor 2 low half = 6250; motor 1 high half = 6250. |
| S2-U10 | Low base speed is clamped to the 20% minimum duty | FR4, IF-05 | motion_set_base_speed(3.0), move_forward(10), read compare registers, motion_stop. | Motor 1 = 20% inverted (high half 1250); motor 2 = 22% (20 + trim 2, low half 1375). |
| S2-U11 | Base speed maps proportionally to duty (3 duty per cm/s) | FR4, IF-05 | motion_set_base_speed(10.0), move_forward(10), read registers, motion_stop. | Motor 1 = 30% (high half 1875); motor 2 = 32% (low half 2000). |
| S2-U12 | Duty is capped at 100% at maximum base speed | FR4, IF-05 | motion_set_base_speed(50.0), move_forward(10), read registers, motion_stop. | Motor 1 high half 6250; motor 2 low half 6250. |
| S2-U13 | Backward drive applies the right-motor trim (+16) | FR4, IF-05 | Base speed 3.0, move_backward(10), read registers, motion_stop. | Motor 1 = low half 1250; motor 2 = high half 2250 (36%). |
| S2-U14 | Turns apply the per-wheel trims | FR4, IF-05 | Base speed 3.0; turn_left(90) then turn_right(90), read registers after each, motion_stop. | Left turn: motor 1 low half 1250, motor 2 low half 1375. Right turn: motor 1 high half 1250, motor 2 high half 2250. |
| S2-U15 | A new command is refused while a move is active | IF-05 | Start move_forward(10), then motion_execute(CMD_BACKWARD, 10); read registers. | Second call returns MOTION_BUSY; compare registers unchanged. |
| S2-U16 | motion_stop zeroes outputs and clears busy | IF-05, IF-06 | Start a move, motion_stop, read registers and state. | Both compare registers 0; not busy; state STOPPED. |
| S2-U17 | Invalid base speeds are rejected and the old setting is kept | IF-05 | Set 5.0, then NaN, 0, 50.1 and -1; read motion_get_base_speed. | Each bad value returns MOTION_INVALID_PARAM; getter still returns 5.0. |
| S2-U18 | PWM slices are configured at start-up | FR4 | After motor_init, read slices 4 and 5. | Both enabled, DIV 16, TOP 6249, compare 0. |
| S2-U19 | Motors stay still from power-on until the first command | FR4 | After init and before any command, sample encoder counts and busy flag every 50 ms for 3 s. | Both counts stay 0 and the controller never reports busy. |
| S2-U20 | Forward 60 cm: completes, encoder signs and distance are correct | FR4, IF-06 | Wheels raised. Base speed 3.0; forward 60 cm with a 750 ms per-wheel inactivity check and 30 s timeout. | Completes; left count negative, right positive; encoder distance 570-630 mm. |
| S2-U21 | Backward 60 cm: completes, no stall on the weak right motor | FR4, IF-06 | Wheels raised. Backward 60 cm, same supervision. | Completes; left count positive, right negative; 570-630 mm; no inactivity stop. |
| S2-U22 | Left spin: completes with both counts rising together | FR4, IF-06 | Wheels raised. Left 90. | Completes; left and right counts both positive; no inactivity stop. |
| S2-U23 | Right spin: completes with both counts falling together | FR4, IF-06 | Wheels raised. Right 90. | Completes; left and right counts both negative; no inactivity stop. |
| S2-U24 | Left and right motors are balanced at the same drive level (forward) | FR4, IF-06 | From the S2-U20 run, compare the absolute left and right final counts. | Difference at most 5.0% of the mean (proposed limit). |
| S2-U25 | Repeatability of the motor drive | FR4, IF-06 | Three forward 60 cm runs in a row. | Per wheel, every run within 3.0% of the three-run mean (proposed limit). |
| S2-U26 | Wheels are stationary 0.5 s after a stop command | FR4 | Start a forward move, stop it after at least 100 mm, read counts at stop, +0.5 s and +1.0 s. | No count change (at most 2 counts) between +0.5 s and +1.0 s; coast counts are reported. |

## Running the tests

Commit `app_program/subsystem2/subsystem2_test.c`, so the commit hash in the results matches the code that ran.

Build from the repo root: `make -C build_make TEST=1 SMP=0 WIFI_ONLY=0 REMOTE_DRIVE_TEST=0 "LINK=arm-none-eabi-gcc -Wl,--wrap=usermain" -j8`. The linker option hands start-up to the test image, so no other source file changes. Convert the ELF to UF2 and flash the `_test` image.

Put the car on a stand with all wheels off the ground and connect motor power. The tests start about 10 s after boot and take about a minute.

Save the console output unedited in `testing/subsystem2/logs/` and add one row per test to the Results table below.

## Limits and scope

The 570-630 mm window and the 5.0% balance, 3.0% repeatability and 2-count stop limits are proposed by the subsystem owner and not yet agreed with the team. A limit is fixed before the first run, never after.

With the wheels raised, encoder counts measure wheel rotation only. S2-U20 and S2-U21 stop when the encoder distance reaches 600 mm, so they show that the stop logic and encoder signs work, not that the car travels 60 cm on the floor. Floor distance, turn angle and unplugged-motor behaviour are not tested here.

## Prior observations (not recorded test runs)

Bench work before this log was kept produced the notes below. They have no saved logs, dates or commits, so none counts as a test result.

- The right wheel once ran in reverse, making the car spin right.
- Left and right drive was unequal; straight-line duty trims were added.
- A commanded 90 degree left turn first produced about 135 degrees; the turn calibration was later reported as corrected, with no measurement recorded.
- A left motor failing to run was seen once; no resolution was confirmed.

## Results

Add a new row for every run. Never edit or delete old rows. The S2-U24 row of run 1 was corrected once because a pipe character in its notes had cut the cell off.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| 2026-11-23 | S2-U01 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: -17 -17 -17 (E_PAR x3); CC4=CC5=0; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U02 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: bad count 0; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U03 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: returned -41 (E_OBJ); wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U04 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: bad count 0; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U05 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: CC4=0, CC5=0; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U06 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: CC5=3125; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U07 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: CC5 low16=0, high16=3125; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U08 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: +50 high16=3125; -50 low16=3125; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U09 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: M2 low16=6250; M1 high16=6250; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U10 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: CC4=81920000 (1250<<16), CC5=1375; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U11 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: CC4=122880000 (1875<<16), CC5=2000; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U12 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: CC4=409600000 (6250<<16), CC5=6250; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U13 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: CC4=1250, CC5=147456000 (2250<<16); wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U14 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: left CC4=1250 CC5=1375; right CC4>>16=1250 CC5>>16=2250; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U15 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: second call returned MOTION_BUSY (1); wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U16 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: CC4=0, CC5=0, state=5; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U17 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: bad count 0; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U18 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: TOP4=6249, TOP5=6249, CC4=0, CC5=0; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U19 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: counts L=0 R=0 over 3 s; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U20 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: L=-1620 R=1648 mm=602 in 3100 ms; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U21 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: L=1548 R=-1730 mm=604 in 2320 ms; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U22 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: L=219 R=252 mm=86 in 500 ms; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U23 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: L=-163 R=-304 mm=86 in 380 ms; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U24 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: left 1620, right 1648 counts, difference 1.7%; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U25 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: runs L/R: -1620/1648, -1618/1646, -1622/1649; worst 0.1% both wheels; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U26 | `c5f198d` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run1.txt` | Run 1: coast L=17 R=16 counts; rest L=0 R=0; wheels raised; automated image; console output pasted from a serial monitor attached after boot |
| 2026-11-23 | S2-U01 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: -17 -17 -17 (E_PAR x3); CC4=CC5=0; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U02 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: bad count 0; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U03 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: returned -41 (E_OBJ); wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U04 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: bad count 0; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U05 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: CC4=0, CC5=0; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U06 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: CC5=3125; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U07 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: CC5 low16=0, high16=3125; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U08 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: +50 high16=3125; -50 low16=3125; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U09 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: M2 low16=6250; M1 high16=6250; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U10 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: CC4=81920000 (1250<<16), CC5=1375; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U11 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: CC4=122880000 (1875<<16), CC5=2000; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U12 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: CC4=409600000 (6250<<16), CC5=6250; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U13 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: CC4=1250, CC5=147456000 (2250<<16); wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U14 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: left CC4=1250 CC5=1375; right CC4>>16=1250 CC5>>16=2250; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U15 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: second call returned MOTION_BUSY (1); wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U16 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: CC4=0, CC5=0, state=5; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U17 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: bad count 0; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U18 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: TOP4=6249, TOP5=6249, CC4=0, CC5=0; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U19 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: counts L=0 R=0 over 3 s; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U20 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: L=-1620 R=1647 mm=602 in 3100 ms; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U21 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: L=1545 R=-1728 mm=603 in 2320 ms; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U22 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: L=220 R=250 mm=86 in 500 ms; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U23 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: L=-171 R=-320 mm=90 in 400 ms; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U24 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: left 1620, right 1647 counts, difference 1.6%; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U25 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: runs L/R: -1620/1647, -1618/1646, -1618/1644; worst 0.1% both wheels; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |
| 2026-11-23 | S2-U26 | `9c0ac60` | 2500648 | PASS | `logs/2026-11-23_s2_auto_run2.txt` | Run 2: coast L=17 R=18 counts; rest L=0 R=0; wheels raised; automated image; console output pasted from a serial monitor that started at the 7 s countdown, so the build banner is missing |

## Observations from runs 1 and 2 (not pass/fail)

- Left and right wheels were not equal in some moves, and the pattern repeated. Backward 60 cm counted 1548 left and 1730 right in run 1, and 1545 and 1728 in run 2 (about 11% apart). The right spin counted 163 and 304 in run 1, and 171 and 320 in run 2. No test limits these, since S2-U24 covers forward only. Check them on the floor before relying on the trims.
- The right spin ended at 86 mm average travel in run 1 and 90 mm in run 2.
- 60 cm took about 3 s, around 19 cm/s, far above the 3 cm/s base speed, because the wheels carry no load at the 20% minimum duty.
- After the stop command the wheels coasted about 17 counts (about 6 mm) before stopping, in both runs.
