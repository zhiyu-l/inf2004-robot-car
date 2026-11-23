# Integration — test log

Tests that two or more subsystems work together across the whole car, run as one group. Each test names the interfaces from TEAM.md section 5 that it exercises. Owners on both sides sign off a result.

See `testing/README.md` for how to run tests and record results.

> **Note on DRIVE.** TEAM.md IF-07 still describes the old move/steer argument. The current argument is mode (bits 0-2) + throttle (bits 3-6), bit 7 = 0 (S1-U27, U28).

## How to run

Car: normal image (`WIFI=cyw43 NET=lwip MQTT=0 REST=server WIFI_ONLY=0 REMOTE_DRIVE_TEST=1 TEST=0 SMP=0`), wheels raised. Laptop on the same hotspot as the car. Power-cycle the car before the run, and keep 1 m clear in front and at the sides for INT-09.

```text
python testing/integration/run_integration.py --repo . --host <car ip> --tester <name> --yes \
    [--include-estop] [--only INT-04,INT-05]
```

The runner writes `testing/integration/logs/<timestamp>_int/` with `results.json` and `rows.md`. Review `rows.md`, paste the rows into the Results table below, and commit them with the log folder. Commit before testing. `--include-estop` runs INT-10 last, which latches the car, so power-cycle the car afterwards.

## Test cases

Define a test here before running it. Test IDs never change. All tests are automated: the runner checks the replies and the distance counter in the telemetry.

| ID | What is tested | Requirement / interface | Steps / how | Expected result |
|---|---|---|---|---|
| INT-01 | Car is on the network and its telemetry is alive | IF-06, S1 | GET `/` and `/telemetry` over 3 s | HTTP 200; frame is 19 bytes; link CONNECTED; WiFi-loss bit clear; `seq` advances |
| INT-02 | Command rules hold over REST: PING 200 with a frame, STOP 204, malformed DRIVE 400 | IF-07 | PING, STOP, then DRIVE with mode 7, STOP+throttle, moving+throttle 0, bit 7 set | 200 + 19-byte frame; 204; 400 for each bad DRIVE |
| INT-03 | A disarmed car ignores DRIVE | IF-07, controller, S2 | STOP (disarms), then DRIVE forward for 2 s | distance_mm changes by at most 10 mm |
| INT-04 | START arms the car and DRIVE reaches the wheels (command to motor to encoder to telemetry) | IF-07, controller, S2, IF-06 | START, then DRIVE forward every 0.25 s for 3 s, read distance_mm before and after | START 204; owner MANUAL; distance_mm rises by at least 30 mm |
| INT-05 | STOP halts the wheels and disarms | IF-07, controller, S2 | While driving, send STOP; wait 1.5 s; read distance twice 1.5 s apart; then DRIVE without START | distance steady within 10 mm; the later DRIVE does not move the wheels |
| INT-06 | Command silence stops the wheels (700 ms DRIVE timeout) | IF-07, controller, S2 | Drive 2 s, then send nothing | distance steady within 10 mm over the 1.5 s that starts 1.5 s after the last DRIVE |
| INT-07 | SET_MODE changes the car owner reported in telemetry, and the motors stop | IF-07, controller, IF-06 | SET_MODE auto, then SET_MODE manual | state AUTO within 3 s with distance steady; then state MANUAL |
| INT-08 | Ultrasonic reading reaches the telemetry frame (after the car has driven) | IF-09, S5, IF-06 | Read obstacle_live_cm_x10 from `/telemetry` | present bit set and value between 30 and 4000 (3 cm to 400 cm) |
| INT-09 | Reverse, forward_left and forward_right move the wheels and the car stays in MANUAL | IF-07, controller, S2, S5, IF-06 | Armed car, 1 m clear in front and at the sides. Each mode for 2 s | distance_mm rises by at least 10 mm in each mode; owner is still MANUAL after each |
| INT-10 | ESTOP latches: the car refuses START and DRIVE afterwards (opt-in, runs last, needs car reset afterwards) | IF-07, IF-08 | ESTOP, then START and DRIVE for 2 s | ESTOP 204; distance steady; reset the car afterwards |

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|