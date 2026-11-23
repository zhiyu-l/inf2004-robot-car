# Integration — test log

Tests that two or more subsystems work together across the whole car, run as one group. Each test names the interfaces from TEAM.md section 5 that it exercises. Owners on both sides sign off a result.

See `testing/README.md` for how to run tests and record results.

**Retired:** INT-01 and INT-02 were template examples for the old S2/S3/S4 sample pipeline. They were never run. IDs are not reused, so this log starts at INT-03.

**Note on DRIVE:** TEAM.md IF-07 still describes the old move/steer argument. The current argument is mode (bits 0-2) + throttle (bits 3-6), bit 7 = 0 (S1-U27, U28).

## How to run

Car: normal image (`REST=server WIFI_ONLY=0`), wheels raised, remote off for INT-03 to INT-09. Laptop on the same hotspot.

```
python testing/integration/run_integration.py --repo . --host <car ip> --tester <name> \
    [--manual] [--include-estop] [--suite <folder with run_repo_tests.py>] \
    [--car-log car.txt] [--remote-log remote.txt]
```

The runner writes `testing/integration/logs/<timestamp>_int/` with `results.json` and `rows.md`. Review `rows.md`, paste the rows into the Results table below, and commit them with the log folder. Commit before testing.

## Test cases

Define a test here before running it. Test IDs never change. INT-13 to INT-22 are prompted: the runner shows the steps and records the operator's verdict.

| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |
|---|---|---|---|---|---|
| INT-03 | Laptop reaches the car REST server | IF-06, IF-07 | auto | `rest-status --host <ip>` | Command succeeds and prints a status |
| INT-04 | Telemetry frames keep arriving and advance | IF-06 | auto | `rest-telemetry` twice, 2.5 s apart | Both replies non-empty; second differs from first (seq or distance moved) |
| INT-05 | PING is answered with a telemetry frame | IF-07 | auto | `rest-cmd ping` | HTTP 200 and a frame in the reply |
| INT-06 | Valid STOP reaches the controller | IF-07 | auto | `rest-cmd stop --arg 7` | HTTP 204 |
| INT-07 | Malformed DRIVE is rejected and nothing moves | IF-07 | auto | DRIVE args: mode 7; STOP with throttle; mode 1 with throttle 0; bit 7 set | Each answered HTTP 400; telemetry still advances afterwards |
| INT-08 | Valid DRIVE accepted, then STOP (wheels raised) | IF-07, controller, S2 | auto | DRIVE mode 1 throttle 1, wait 1 s, STOP | DRIVE answered 200 or 204, STOP answered 204; operator confirms wheels turned then stopped |
| INT-09 | ESTOP accepted and latches (opt-in, needs car reset afterwards) | IF-07, IF-08 | auto | `rest-cmd estop` | HTTP 204; a later DRIVE has no effect on the wheels until the car is reset |
| INT-10 | Host regression suite (13 harnesses, protocol selftest) | all host logic | auto | `run_repo_tests.py host --repo <repo>` | Exit code 0, 16 top-level results pass |
| INT-11 | Car TEST=1 capture shows subsystem1 27 passed, 0 failed | S1 | auto | `run_repo_tests.py pico-log --role car --log <file>` | Exit code 0 |
| INT-12 | Remote TEST=1 capture shows subsystem1 26 passed, 0 failed | S1 | auto | `run_repo_tests.py pico-log --role remote --log <file>` | Exit code 0, capture shows link CONNECTED first |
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


*Method:* **auto** = the runner checks the reply or exit code; **manual** = a person observes the car and enters the verdict.

Acceptance limits in INT-20 and INT-21 (4 of 5 runs, 5 cm, 10 degrees) are proposals. The team must agree them before a result counts as a formal pass.

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
