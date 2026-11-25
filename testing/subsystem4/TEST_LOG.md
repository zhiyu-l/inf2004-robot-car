# Subsystem 4 — test log

**Subsystem:** IMU-based handheld tilt remote and car lift/overturn detection (Buddy 4)  ·  **Student ID:** 2500372  ·  **GitHub:** `andrew086`  ·  **Code:** `app_program/subsystem4/` and `app_program/overturn/robot_lift_overturn.h`

See `testing/README.md` for how to run tests and record results. Pico #1 is the handheld (`REST=client`); Pico #2 is the car (`REST=server`). S4 uses I2C0 on both boards.

## Test ID conventions

The old **Monitor (example)** tests previously labelled S4-U01/S4-U02 have been removed with the unused template code. The IDs below refer to the **current IMU test suite**, not those obsolete template tests. Each current test has one unique ID. Older evidence filenames have been retained even when the filename number differs from its test ID.

## Test cases

These are hardware/integration tests of manual IMU driving, inversion safety and communication. Keep complete console recordings in `logs/`; note that motor-output logs do not independently measure physical wheel speed or response time.

| ID | Test | Interface / requirement | Test procedure | Expected result |
|---|---|---|---|---|
| S4-U01 | Handheld IMU manual movement | IF-07, S4 ↔ S1 | Connect both Picos, arm MANUAL; tilt through forward, reverse, spins and forward diagonals, then neutral. Compare controller and car logs. | Correct movement-mode commands (0–6), bounded throttle (0–15), corresponding motor outputs, and STOP at neutral. |
| S4-U02 | Car inversion detection | Car-side IMU safety | Calibrate upright, support car and invert until the detector triggers. | Car reports an inversion event and enters end-of-run STOP. |
| S4-U03 | Motor shutdown and restart lockout | Car-side safety / motor control | With wheels securely clear, command movement; invert car, then return upright and attempt restart before reboot. | Motors command zero output, car is disarmed, and restart remains blocked before reboot. |
| S4-U04 | Neutral tilt STOP | IF-07, S4 ↔ S1 | From forward, reverse and turn commands, repeatedly release controller to neutral; compare Mode 0 and motor zero-output lines. | Neutral is represented as Mode 0, throttle 0 and both motor outputs zero. |
| S4-U05 | Repeated direction changes | IF-07, S4 ↔ S1 | Repeat forward → neutral → reverse → neutral → left/right steering → neutral; capture controller and car output. | Direction changes are reflected in motor outputs, with no persistent motion after STOP. |
| S4-U06 | Wi-Fi disconnection safety | IF-07; S1 network / S4 command gating | While in MANUAL with wheels safely elevated and an independent power cutoff available, interrupt the tested Wi-Fi link and watch both consoles. | Handheld pauses DRIVE transmission; car reaches STOP and disarmed state. |
| S4-U07 | Proportional forward throttle response | IF-07, S4 ↔ S1 | While in MANUAL Mode 1, gradually increase the handheld controller's forward tilt from low to maximum; compare controller throttle values with car motor duty targets. | Increasing forward tilt produces increasing throttle levels (1–15), with corresponding increases in motor duty targets. |
| S4-U08 | Maximum throttle boundary | IF-07, S4 ↔ S1 | Tilt the handheld controller forward until maximum throttle is reached; monitor controller output and car motor commands. | Controller throttle reaches 15 without exceeding the maximum value; car receives and applies the valid command. |
| S4-U09 | Left/right spin direction mapping | IF-07, S4 ↔ S1 | With both wheels safely elevated, tilt the controller to activate Mode 2 (SPIN LEFT), return to neutral, then activate Mode 4 (SPIN RIGHT); compare left and right motor targets. | Mode 2 produces negative left and positive right motor targets; Mode 4 produces positive left and negative right motor targets. |
| S4-U10 | Reverse throttle response | IF-07, S4 ↔ S1 | While in MANUAL, gradually increase the handheld controller's backward tilt and observe the controller and car serial outputs. | Mode 6 is generated with increasing throttle levels, and both motor targets remain negative during reverse movement. |
| S4-U11 | Forward-to-reverse transition | IF-07, S4 ↔ S1 | With wheels safely elevated, tilt forward, return to neutral, then tilt backward; compare controller and car logs. | Controller transitions from Mode 1 to Mode 0 to Mode 6; car motor targets change from positive to zero to negative. |
| S4-U12 | Drive command acknowledgement | IF-07, S4 ↔ S1 | While both Picos are connected over Wi-Fi, tilt the controller to generate several movement commands and monitor the handheld REST logs. | DRIVE commands receive HTTP 204 responses from the car, confirming successful request handling. |
| S4-U13 | Motor duty response to throttle reduction | IF-07, S4 ↔ S1 | With wheels elevated, begin at high forward throttle and gradually reduce the controller's forward tilt; compare car target motor duty values. | Decreasing throttle produces decreasing motor duty targets without changing the forward movement mode. |
| S4-U14 | STOP command after spin | IF-07, S4 ↔ S1 | With wheels elevated, tilt sideways to activate Mode 2 or Mode 4, then return the controller to neutral; observe the car motor outputs. | Controller generates Mode 0 with throttle 0 after spinning, and both motor outputs return to zero. |

## Results

**Recorded hardware tests:** The U04/U05/U06 observations below use the same latest pair of serial recordings. The Wi-Fi test demonstrates a loss of the **shared link**, not an isolated controller-only outage. The earlier inversion recording supports U02 and U03; restart rejection was additionally confirmed by the tester's physical observation. Exact command latency, wheel speed, inversion angle and inversion confirmation duration were not measured in these recordings.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Observed result |
|---|---|---|---|---|---|---|
| 2026-11-25 | S4-U01 | '4323138' | Andrew | PASS | `logs/S4-U02_manual_controller.txt`, `logs/S4-U01_manual_car.txt` | Controller generated modes 0–6 and car logged matching commanded motor output, including STOP. |
| 2026-11-25 | S4-U02 | '4323138' | Andrew | PASS | `logs/S4-U03_inversion.txt` | `[LIFT] overturned; end-of-run stop` observed during physical inversion. |
| 2026-11-25 | S4-U03 | '4323138' | Andrew | PASS | `logs/S4-U03_inversion.txt` and tester observation | Motors went to zero and car disarmed; tester attempted restart before reboot and movement remained inhibited. |
| 2026-11-25 | S4-U04 | '4323138' | Andrew | PASS | `logs/S4_additional_controller.txt`, `logs/S4_additional_car.txt` | Repeated Mode 0 / throttle 0 commands and zero car motor outputs after movement. |
| 2026-11-25 | S4-U05 | '4323138' | Andrew | PASS | `logs/S4_additional_controller.txt`, `logs/S4_additional_car.txt` | Multiple movement-mode changes and neutral STOP outputs observed. Exact number of complete prescribed cycles not verified. |
| 2026-11-25 | S4-U06 | '4323138' | Andrew | PASS | `logs/S4_additional_controller.txt`, `logs/S4_additional_car.txt` | Both Wi-Fi link states changed from CONNECTED to JOINING; handheld logged `Connection lost; DRIVE paused`, and car logged zero motor outputs and `Armed=0`. |
| 2026-11-25 | S4-U07 | '4323138' | Andrew | PASS | `logs/S4-U07_controller_excerpt.txt`, `logs/S4-U07_car_excerpt.txt` | Mode 1 throttle progression from 3 to 15 was observed; car forward target duty increased accordingly. |
| 2026-11-25 | S4-U08 | '4323138' | Andrew | PASS | `logs/S4-U08_controller_excerpt.txt`, `logs/S4-U08_car_excerpt.txt` | Controller reached maximum throttle 15 (`Packed:121`), and car received Mode 1 throttle 15. No throttle value exceeded 15 in the recorded test. |
| 2026-11-25 | S4-U09 | '4323138' | Andrew | PASS | `logs/S4-U09_controller_excerpt.txt`, `logs/S4-U09_car_excerpt.txt` | Controller generated Modes 2 and 4; car confirmed opposite wheel directions with targets `L=-16 R=16` and `L=16 R=-16`. |
| 2026-11-25 | S4-U10 | '4323138' | Andrew | PASS | `logs/S4_U07-U09_original_car_log.txt`, `logs/S4_additional_controller.txt` | Controller generated Mode 6 with throttle values 1 and 3; car produced corresponding negative left and right motor targets. |
| 2026-11-25 | S4-U11 | '4323138' | Andrew | PASS | `logs/S4_U07-U09_original_car_log.txt`, `logs/S4_additional_controller.txt` | Controller generated forward, neutral and reverse commands; car motor targets transitioned from positive to zero to negative. |
| 2026-11-25 | S4-U12 | '4323138' | Andrew | PASS | `logs/S4_additional_controller.txt` | Multiple DRIVE POST requests received HTTP 204 responses, confirming successful request handling by the car. |
| 2026-11-25 | S4-U13 | '4323138' | Andrew | PASS | `logs/S4_U07-U09_original_car_log.txt` | Forward throttle decreased from 15 to 12; car target motor duty decreased from L=30/R=34 to L=24/R=27. |
| 2026-11-25 | S4-U14 | '4323138' | Andrew | PASS | `logs/S4_U07-U09_original_car_log.txt`, `logs/S4_additional_controller.txt` | Mode 2 and Mode 4 spin commands were followed by Mode 0 STOP, with both motor outputs returning to zero. |