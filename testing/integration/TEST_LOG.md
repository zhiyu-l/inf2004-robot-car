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
| 2026-11-23 | INT-01 | `1756771` | 2500648 | FAIL | `testing/integration/logs/2026-11-23_221541_int/results.json` | GET / -> None; telemetry missing or wrong length. First request after a power-cycle got no reply; rerun passed (next INT-01 row). |
| 2026-11-23 | INT-02 | `1756771` | 2500648 | PASS | `testing/integration/logs/2026-11-23_221541_int/results.json` | ping 200 (19 B), stop 204, mode7 400, STOP+throttle 400, moving+throttle0 400, bit7 400 |
| 2026-11-23 | INT-03 | `1756771` | 2500648 | PASS | `testing/integration/logs/2026-11-23_221541_int/results.json` | distance 0->0 mm while disarmed |
| 2026-11-23 | INT-04 | `1756771` | 2500648 | PASS | `testing/integration/logs/2026-11-23_221541_int/results.json` | start 204, owner 1->1 (1=MANUAL, 2=AUTO), distance 0->277 mm |
| 2026-11-23 | INT-05 | `1756771` | 2500648 | PASS | `testing/integration/logs/2026-11-23_221541_int/results.json` | moved 0->115 mm before stop; stop 204, steady 169->169 mm, drive after stop 169->169 mm |
| 2026-11-23 | INT-06 | `1756771` | 2500648 | PASS | `testing/integration/logs/2026-11-23_221541_int/results.json` | moved 0->147 mm while driving; after the last DRIVE 250->250 mm |
| 2026-11-23 | INT-07 | `1756771` | 2500648 | PASS | `testing/integration/logs/2026-11-23_221541_int/results.json` | set_mode auto 204, owner 2 (2=AUTO), steady 250->250 mm; set_mode manual 204, owner 1 |
| 2026-11-23 | INT-08 | `1756771` | 2500648 | PASS | `testing/integration/logs/2026-11-23_221541_int/results.json` | obstacle_live_cm_x10 = 380 |
| 2026-11-23 | INT-09 | `1756771` | 2500648 | PASS | `testing/integration/logs/2026-11-23_221541_int/results.json` | reverse 169 mm, owner 1; forward_left 111 mm, owner 1; forward_right 197 mm, owner 1 (owner 1=MANUAL, 2=AUTO means S5 took over) |
| 2026-11-23 | INT-10 | `1756771` | 2500648 | PASS | `testing/integration/logs/2026-11-23_221541_int/results.json` | estop 204; distance 197->197 mm; RESET THE CAR NOW |
| 2026-11-23 | INT-01 | `1756771` | 2500648 | PASS | `testing/integration/logs/2026-11-23_221719_int/results.json` | link=4 (4=CONNECTED), fault=0x0000, seq 0->1 |