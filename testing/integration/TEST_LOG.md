# Integration: test log

**Scope:** whole car, Buddy 1 (WiFi), Buddy 2 (motion), Buddy 4 (IMU), Buddy 5 (obstacle)  ·  **Written by:** 2500648  ·  **Code:** `app_program/` (all subsystems), `testing/integration/run_integration.py`

See `testing/README.md` for how to run tests and record results.

## Test cases

> **How these tests work.** The laptop plays the remote. It sends REST commands to the car and reads the car's telemetry, so each automated test follows one signal through several subsystems: for example laptop -> S1 (REST) -> controller -> S2 (motors, encoders) -> S1 (telemetry `distance_mm`). The car runs its normal image with the wheels off the ground. The runner uses `tools/wifi_tool.py` for packing commands and unpacking the 19-byte frame, so it stays in step with the firmware.

> **Revised 2026-11-23.** INT-03 to INT-09 called a laptop tool that is not on this branch and only checked HTTP replies. They were never run and are superseded by INT-23 to INT-31, which check what the car does. INT-11 and INT-12 were subsystem 1 evidence and are retired. INT-01 and INT-02 were template examples for the old sample pipeline and were never run. Old IDs are not reused.

> **Limits.** The thresholds in the runner (30 mm movement in 3 s, 10 mm per mode in 2 s, 10 mm still window over 1.5 s) and the bypass limits in INT-20 and INT-21 (4 of 5 runs, 5 cm, 10 degrees) are proposed and not yet agreed with the team. Fix them before the first run, never after. Wheels raised means encoders measure wheel rotation only, so these tests do not show floor distance or turn angle.

Define a test here before running it. Test IDs never change.

Run from the repo root, laptop on the car's WiFi, car on a stand: `python testing/integration/run_integration.py --repo . --host <car ip> --tester <student id>` with `--include-estop` for INT-31, `--obstacle` for INT-32 and `--manual` for INT-13 to INT-22.

| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |
|---|---|---|---|---|---|
| INT-03 | **Superseded by INT-23 (it called a tool that is not on this branch)** Laptop reaches the car REST server | IF-06, IF-07 | auto | `rest-status` | HTTP 200 |
| INT-04 | **Superseded by INT-23** Telemetry frames keep arriving and advance | IF-06 | auto | `rest-telemetry` twice | second frame differs |
| INT-05 | **Superseded by INT-24** PING is answered with a telemetry frame | IF-07 | auto | `rest-cmd ping` | HTTP 200 and a frame |
| INT-06 | **Superseded by INT-24** Valid STOP reaches the controller | IF-07 | auto | `rest-cmd stop --arg 7` | HTTP 204 |
| INT-07 | **Superseded by INT-24 and INT-25** Malformed DRIVE is rejected and nothing moves | IF-07 | auto | four bad DRIVE args | HTTP 400 each |
| INT-08 | **Superseded by INT-26 and INT-28** Valid DRIVE accepted, then STOP (wheels raised) | IF-07, controller, S2 | auto | DRIVE then STOP | 204 then 204 |
| INT-09 | **Superseded by INT-31** ESTOP accepted and latches | IF-07, IF-08 | auto | `rest-cmd estop` | HTTP 204 |
| INT-10 | Host regression suite (13 harnesses, protocol selftest) | all host logic | auto | `run_repo_tests.py host --repo <repo>` | exit code 0, 16 top-level results pass |
| INT-11 | **Retired** (this is subsystem 1 evidence and belongs in `testing/subsystem1/TEST_LOG.md`): Car TEST=1 capture shows subsystem1 27 passed, 0 failed | S1 | auto | `pico-log --role car` | exit code 0 |
| INT-12 | **Retired** (subsystem 1 evidence, as INT-11): Remote TEST=1 capture shows subsystem1 26 passed, 0 failed | S1 | auto | `pico-log --role remote` | exit code 0 |
| INT-13 | Remote START arms the car and tilts drive the right modes | IF-07, remote IMU, S2 | manual | Wheels raised. Power car, then remote. Press START, tilt through all 7 modes, small then large | Car logs MANUAL armed by START; Mode follows each tilt; throttle rises with tilt; wheel directions match the mode |
| INT-14 | STOP and ESTOP stop the wheels, including during AUTO | IF-07, IF-08, IF-09 | manual | Wheels raised. Dashboard STOP while driving; STOP during an AUTO run; ESTOP while driving | Wheels stop at once; STOP cancels AUTO; ESTOP latches until car reset |
| INT-15 | Remote power loss stops the car | IF-07 | manual | Drive from the remote, unplug it | Wheels stop within 1 s of the last DRIVE |
| INT-16 | Hotspot loss stops the car and both boards reconnect | IF-08 | manual | Drive, switch hotspot off for 20 s, switch on | Wheels stop at once; both boards report reconnects=1; car comes back DISARMED |
| INT-17 | AUTO takeover and handback | IF-09, IF-07 | manual | Wheels raised. Drive at an obstacle with the remote | Car MANUAL -> AUTO takeover; remote DRIVE paused; handback to MANUAL; remote needs neutral then a fresh command |
| INT-18 | Obstacle under 20 cm requests a stop that reaches the wheels | IF-09, S5, S2 | manual | Wheels raised. Drive forward, put a board 15 cm in front of the sensor | S5 stop request logged; both wheels stop; no restart until a new command |
| INT-19 | Encoder stall stops the car | IF-09, S5, S2 | manual | Wheels raised. Hold one wheel still during motion | Motors stop after 750 ms without encoder progress; AUTO does not continue |
| INT-20 | Left-side bypass completes (5 runs) | IF-09, S5, S2, S1 | manual | Floor, fixed obstacle, marked line, operator at power cutoff. Record offset and heading each run | At least 4 of 5 complete; final path offset <= 5 cm; heading error <= 10 deg (proposed limits, team to agree) |
| INT-21 | Right-side bypass completes (5 runs) | IF-09, S5, S2, S1 | manual | As INT-20, obstacle on the other side | As INT-20 |
| INT-22 | Blocked route or avoidance fault stops the car and hands control back | IF-09 | manual | Floor. Block both sides of the obstacle | Car stops safely, no collision, control returns to MANUAL DISARMED; remote needs neutral then a fresh command |
| INT-23 | Car is on the network and its telemetry is alive | IF-06, S1 | auto | GET `/` and `/telemetry` over 3 s | HTTP 200; frame is 19 bytes; link CONNECTED; WiFi-loss bit clear; `seq` advances |
| INT-24 | Command rules hold over REST: PING 200 with a frame, STOP 204, malformed DRIVE 400 | IF-07 | auto | PING, STOP, then DRIVE with mode 7, STOP+throttle, moving+throttle 0, bit 7 set | 200 + 19-byte frame; 204; 400 for each bad DRIVE |
| INT-25 | A disarmed car ignores DRIVE | IF-07, controller, S2 | auto | STOP (disarms), then DRIVE forward for 2 s | distance_mm changes by at most 10 mm |
| INT-26 | START arms the car and DRIVE reaches the wheels (command to motor to encoder to telemetry) | IF-07, controller, S2, IF-06 | auto | START, then DRIVE forward every 0.25 s for 3 s, read distance_mm before and after | START 204; owner MANUAL; distance_mm rises by at least 30 mm |
| INT-27 | **Retired** (spins cancel out in the distance counter, and S5 took the car over to AUTO during the first runs. Replaced by INT-34): Every DRIVE mode moves the wheels | IF-07, controller, S2, IF-06 | auto | Armed car. Each of reverse, spin_left, spin_right, forward_left, forward_right for 2 s | distance_mm rises by at least 10 mm in each mode |
| INT-28 | STOP halts the wheels and disarms | IF-07, controller, S2 | auto | While driving, send STOP; wait 1.5 s; read distance twice 1.5 s apart; then DRIVE without START | distance steady within 10 mm; the later DRIVE does not move the wheels |
| INT-29 | Command silence stops the wheels (700 ms DRIVE timeout) | IF-07, controller, S2 | auto | Drive 2 s, then send nothing | distance steady within 10 mm over the 1.5 s that starts 1.5 s after the last DRIVE |
| INT-30 | SET_MODE changes the car owner reported in telemetry, and the motors stop | IF-07, controller, IF-06 | auto | SET_MODE auto, then SET_MODE manual | state AUTO within 3 s with distance steady; then state MANUAL |
| INT-31 | ESTOP latches: the car refuses START and DRIVE afterwards (opt-in) | IF-07, IF-08 | auto | ESTOP, then START and DRIVE for 2 s | ESTOP 204; distance steady; reset the car afterwards |
| INT-32 | Obstacle in front: S5 detection reaches the controller and telemetry (opt-in) | IF-09, S5, S2, IF-06 | auto | Board 10-19 cm in front of the sensor. SET_MODE auto, then arm | live range under 200 (x10); obstacle_status leaves IDLE within 15 s; STOP then holds the wheels still |
| INT-33 | Ultrasonic reading reaches the telemetry frame | IF-09, S5, IF-06 | auto | Read obstacle_live_cm_x10 from `/telemetry` | present bit set and value between 30 and 4000 (3 cm to 400 cm) |
| INT-34 | Reverse, forward_left and forward_right move the wheels and the car stays in MANUAL | IF-07, controller, S2, S5, IF-06 | auto | Armed car, 1 m clear in front and at the sides. Each mode for 2 s | distance_mm rises by at least 10 mm in each mode; owner is still MANUAL after each |

*Method:* **auto** = the runner checks the car's replies and telemetry; **manual** = a person observes the car and enters the verdict at a prompt.

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
