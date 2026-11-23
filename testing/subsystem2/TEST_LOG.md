Subsystem 2 - test log
Subsystem: Motion control (motor tests in this revision; encoder and fault tests are separate) · Student ID: 2500648 · Code: app_program/subsystem2/

See testing/README.md for how to run tests and record results.

Test cases
Define a test here before running it. Test IDs never change.

ID	What is tested	Requirement / interface	Method	Steps / how	Expected result
S2-U01	motor_set_duty rejects invalid motor IDs	FR4, IF-10	auto	Automated image. After motor_init, call with motor 0, 3 and 255, duty 10.	All three return E_PAR; both PWM compare registers stay 0. [TEST] S2-U01 PASS
S2-U02	motor_set_duty rejects duty outside -100..+100	FR4, IF-10	auto	Automated image. Duty 101, -101, 1000, -1000 on both motors.	All return E_PAR; compare registers stay 0. [TEST] S2-U02 PASS
S2-U03	motor_set_duty before motor_init is refused	FR4, IF-10	auto	Automated image. First check after boot, before motor_init: motor_set_duty(MOTOR_1, 10).	Returns E_OBJ. [TEST] S2-U03 PASS
S2-U04	Boundary duties -100, 0, +100 are accepted	FR4, IF-10	auto	Automated image. Each duty on both motors, then motor_stop_all.	All return E_OK. [TEST] S2-U04 PASS
S2-U05	motor_stop_all zeroes both outputs	FR4, IF-10	auto	Automated image. Both motors at 40, motor_stop_all, read compare registers (channels 4 and 5).	Returns E_OK; both compare registers read 0. [TEST] S2-U05 PASS
S2-U06	Motor 2 positive duty maps to the correct PWM level	FR4	auto	Automated image. motor_set_duty(MOTOR_2, +50); read slice 5 compare register.	Register = 3125 (50% of 6250). [TEST] S2-U06 PASS
S2-U07	Motor 2 negative duty selects the opposite channel	FR4	auto	Automated image. motor_set_duty(MOTOR_2, -50); read slice 5 compare register.	Register = 3125 << 16 (low half 0, high half 3125). [TEST] S2-U07 PASS
S2-U08	Motor 1 direction is inverted relative to its request	FR4	auto	Automated image. motor_set_duty(MOTOR_1, +50) then -50; read slice 4 compare register.	+50 gives high half 3125; -50 gives low half 3125. [TEST] S2-U08 PASS
S2-U09	Full-scale duty reaches 100% PWM level	FR4	auto	Automated image. +100 on motor 2 and motor 1; read compare registers.	Motor 2 low half = 6250; motor 1 high half = 6250. [TEST] S2-U09 PASS
S2-U10	Low base speed is clamped to the 20% minimum duty	FR4, IF-10	auto	Automated image. motion_set_base_speed(3.0), move_forward(10), read compare registers, motion_stop.	Motor 1 = 20% inverted (high half 1250); motor 2 = 22% (20 + trim 2, low half 1375). [TEST] S2-U10 PASS
S2-U11	Base speed maps proportionally to duty (3 duty per cm/s)	FR4, IF-10	auto	Automated image. motion_set_base_speed(10.0), move_forward(10), read registers, motion_stop.	Motor 1 = 30% (high half 1875); motor 2 = 32% (low half 2000). [TEST] S2-U11 PASS
S2-U12	Duty is capped at 100% at maximum base speed	FR4, IF-10	auto	Automated image. motion_set_base_speed(50.0), move_forward(10), read registers, motion_stop.	Motor 1 high half 6250; motor 2 low half 6250. [TEST] S2-U12 PASS
S2-U13	Backward drive applies the right-motor trim (+16)	FR4, IF-10	auto	Automated image. Base speed 3.0, move_backward(10), read registers, motion_stop.	Motor 1 = low half 1250; motor 2 = high half 2250 (36%). [TEST] S2-U13 PASS
S2-U14	Turns apply the per-wheel trims	FR4, IF-10	auto	Automated image. Base speed 3.0; turn_left(90) then turn_right(90), read registers after each, motion_stop.	Left turn: motor 1 low half 1250, motor 2 low half 1375. Right turn: motor 1 high half 1250, motor 2 high half 2250. [TEST] S2-U14 PASS
S2-U15	A new command is refused while a move is active	IF-10	auto	Automated image. Start move_forward(10), then motion_execute(CMD_BACKWARD, 10); read registers.	Second call returns MOTION_BUSY; compare registers unchanged. [TEST] S2-U15 PASS
S2-U16	motion_stop zeroes outputs and clears busy	IF-10, IF-11	auto	Automated image. Start a move, motion_stop, read registers and state.	Both compare registers 0; not busy; state STOPPED. [TEST] S2-U16 PASS
S2-U17	Invalid base speeds are rejected and the old setting is kept	IF-10	auto	Automated image. Set 5.0, then NaN, 0, 50.1 and -1; read motion_get_base_speed.	Each bad value returns MOTION_INVALID_PARAM; getter still returns 5.0. [TEST] S2-U17 PASS
S2-U18	PWM slices are configured at start-up	FR4	auto	Automated image. After motor_init, read slices 4 and 5.	Both enabled, DIV 16, TOP 6249, compare 0. [TEST] S2-U18 PASS
S2-U19	Motors stay still from power-on until the first command	FR4	auto	Automated image. After init and before any command, sample encoder counts and busy flag every 50 ms for 3 s.	Both counts stay 0 and the controller never reports busy. [TEST] S2-U19 PASS
S2-U20	Forward 60 cm: completes, encoder signs and distance are correct	FR4, IF-11	auto	Automated image, wheels raised. Base speed 3.0; CMD_FORWARD 60 cm with the bench's 750 ms per-wheel inactivity check and 30 s timeout.	Completes; left count negative, right positive; encoder distance 570-630 mm. [TEST] S2-U20 PASS
S2-U21	Backward 60 cm: completes, no stall on the weak right motor	FR4, IF-11	auto	Automated image, wheels raised. CMD_BACKWARD 60 cm, same supervision.	Completes; left count positive, right negative; 570-630 mm; no inactivity stop. [TEST] S2-U21 PASS
S2-U22	Left spin: completes with both counts rising together	FR4, IF-11	auto	Automated image, wheels raised. CMD_LEFT 90.	Completes; left and right counts both positive; no inactivity stop. [TEST] S2-U22 PASS
S2-U23	Right spin: completes with both counts falling together	FR4, IF-11	auto	Automated image, wheels raised. CMD_RIGHT 90.	Completes; left and right counts both negative; no inactivity stop (right motor weak in reverse). [TEST] S2-U23 PASS
S2-U24	Left and right motors are balanced at the same drive level	FR4, IF-11	auto	Automated image. From the S2-U20 run, compare	left
S2-U25	Repeatability of the motor drive	FR4, IF-11	auto	Automated image. Three forward 60 cm runs in a row.	Per wheel, every run within 3.0% of the three-run mean (proposed limit). [TEST] S2-U25 PASS
S2-U26	Wheels are stationary 0.5 s after a stop command	FR4	auto	Automated image. Start a forward move, stop it after at least 100 mm, read counts at stop, +0.5 s and +1.0 s.	No count change (at most 2 counts) between +0.5 s and +1.0 s; coast counts are reported. [TEST] S2-U26 PASS
S2-U27	Straight forward travel on the floor (motor trim check)	FR3, FR4	manual	Floor setup. Forward 100 cm on a marked line, 3 runs; measure distance and sideways offset with a tape. Needs a local edit of BENCH_COMMAND_VALUE in the bench build.	Distance within 5% of 100 cm; sideways offset at most 5 cm (proposed limit).
S2-U28	Straight backward travel on the floor (reverse trim check)	FR3, FR4	manual	Floor setup. Backward 100 cm, 3 runs; measure as S2-U27. Needs a local BENCH_COMMAND edit.	Distance within 5%; sideways offset at most 5 cm (proposed limit).
S2-U29	90 degree left turn on the floor	FR3, FR4	manual	Floor setup. CMD_LEFT 90, 3 runs; protractor on the floor.	Each turn 90 +/- 5 degrees; no encoder-inactivity abort.
S2-U30	90 degree right turn on the floor	FR3, FR4	manual	Floor setup. CMD_RIGHT 90, 3 runs; protractor on the floor.	Each turn 90 +/- 5 degrees; no encoder-inactivity abort.
S2-U31	Motor 1 disconnected: the move is stopped	FR4, IF-11	manual	Bench build, wheels raised. Power off, unplug motor 1's lead, power on, run forward 60 cm. Tests the bench inactivity check in app_main.c, not the driver.	BENCH encoder inactivity after about 750 ms; the other motor stops.
S2-U32	Motor 2 disconnected: the move is stopped	FR4, IF-11	manual	As S2-U31 with motor 2's lead unplugged.	As S2-U31.
S2-U33	PWM waveform on the motor pins (optional, needs a scope)	FR4	manual	Bench build, wheels raised. Probe GP8-GP11 during a run and at stop.	About 1.25 kHz (assuming a 125 MHz system clock), one pin of the active pair toggling, the other low; all four low after stop.
Method: auto = checked by code and printed on the console as [TEST] ID PASS|FAIL;
manual = a person observes or measures the result (tape, protractor, scope).

Running the automated tests (S2-U01 to S2-U26)
One test image runs all of them in sequence and prints a report:

Commit app_program/subsystem2/subsystem2_test.c first, so the commit hash in the results matches the code that ran.

Build (UCRT64 shell, repo root): make -C build_make TEST=1 SMP=0 WIFI_ONLY=0 REMOTE_DRIVE_TEST=0 "LINK=arm-none-eabi-gcc -Wl,--wrap=usermain" -j8. The linker option hands start-up to the test image; no other source file changes.

Flash the _test image. Put the car on a stand with all wheels off the ground and connect motor power.

Run py testing\subsystem2\s2_autotest_logger.py auto --append, then plug the USB in. The tests start about 10 s after boot and take a few minutes.

S2-U27 to S2-U33 need a person with a tape measure, protractor, unplugged lead or scope, so the image reports them as SKIP (not run).

Limits to agree before running
The 5% distance and 5 degree turn limits come from the team requirement FR3. The balance (5.0%), repeatability (3.0%), stop (2 counts), sideways offset (5 cm) and 570-630 mm window limits are proposed by the subsystem owner and are not yet agreed. A limit is fixed before the first run, never after. Encoder counts measure wheel rotation; with the wheels raised they say nothing about floor distance or slip.

Prior observations (not recorded test runs)
Bench work before this log was kept produced the notes below. They have no saved logs, dates or commits, so none counts as a test result.

The right wheel once ran in reverse, making the car spin right.

Left and right drive was unequal; straight-line duty trims were added.

A commanded 90 degree left turn first produced about 135 degrees; the turn calibration was later reported as corrected, with no measurement recorded.

A left motor failing to run was seen once; no resolution was confirmed.

Results
Add a new row for every run. Never edit or delete old rows.

Date	Test ID	Commit	Tester	Result	Log / evidence	Notes
