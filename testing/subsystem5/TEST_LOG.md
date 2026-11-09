# Subsystem 5 — test log

**Subsystem:** <name>  ·  **Student ID:** <student ID>  ·  **Code:** `app_program/subsystem5/`

See `testing/README.md` for how to run tests and record results.

## Test cases

Define a test here before running it. Test IDs never change.

| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |
|---|---|---|---|---|---|
| S5-U01 | example: runs in a task context | | auto | `subsystem5_test.c` | `[TEST] S5-U01 PASS` |
| S5-U02 | | | manual | 1. … 2. … | |
| S5-U19 | Turn-clearance diagnostic metrics | Scan-derived footprint clearance | auto | `subsystem5_test.c` | Diagnostic reports a limiting sample at the selected turn angle with minimum clearance meeting the required clearance |
| S5-U24 | Servo calibration knots and endpoint estimates | Scan pulse-to-bearing mapping | auto | `subsystem5_test.c` | All fourteen configured pulse/bearing knots match the current calibration table |
| S5-U25 | Interpolated servo bearings | Scan pulse-to-bearing mapping | auto | `subsystem5_test.c` | 1600 µs maps to 7.5° |
| S5-U26 | Out-of-range servo pulses | Scan pulse-to-bearing mapping | auto | `subsystem5_test.c` | Pulses outside the configured 950-2050 µs map are uncalibrated |
| S5-U27 | Coarse fallback chooses a clearly open left side | Incomplete dense scan direction fallback | auto | `subsystem5_test.c` | 199.3 cm left vs 19.0 cm right prefers LEFT |
| S5-U28 | Coarse fallback rejects ambiguous side ranges | Incomplete dense scan direction fallback | auto | `subsystem5_test.c` | 20.6 cm left vs 18.4 cm right remains NONE |
| S5-U29 | No preference defaults the turn to RIGHT | Turn direction selection | auto | `subsystem5_test.c` | RIGHT selected and default use is reported |
| S5-U30 | Clear preference overrides the RIGHT default | Turn direction selection | auto | `subsystem5_test.c` | LEFT preference remains LEFT; default is not used |
| S5-M01 | Physical servo bearing and backlash | GP15 servo / ultrasonic transducer axis | manual | Run `make SMP=0 TEST=1`; measure the transducer angle at each logged pulse on both sweeps, especially the estimated 950 and 2050 us endpoints | Readings are recorded relative to chassis-forward; replace the provisional endpoint estimates if needed |
| S5-M02 | Supervised offset-only motion stage | Bounded turn, forward offset, counterturn, encoder-balance correction | manual | Use the regular `SMP=0 TEST=0` bench image with a fixed lightweight object on a clear, flat floor; supervise and keep power cutoff ready | Motion occurs only with a valid plan; the measured initial and counterturn angles are logged; a mismatch of at least 0.5 degree triggers a bounded correction of at most 15 degrees; robot stops after the offset stage for inspection |
| S5-M03 | Supervised scan-and-advance clearance stage | Stopped forward/obstacle-side scans between bounded motion segments | manual | Use the regular `SMP=0 TEST=0` bench image in a clear, flat, supervised area with a fixed lightweight obstacle; keep power cutoff ready | While the obstacle side is present, the car advances at most 4 cm between scans. If unobserved with a clear forward path, it requires two consecutive scans before moving, makes two separate 4 cm safety steps with one complete stopped scan after each step, then makes the bounded 24 cm vehicle-length verification advance (subject to the 100 cm cumulative limit). After verification, two consecutive forward-only centre checks must be clear before the return maneuver; no side sweep is performed after the 24 cm advance. A positively observed side becoming clear also requires two scans and the bounded vehicle-length verification advance. A side obstacle requires two adjacent near side-scan positions, rejecting isolated echoes. After confirmation, it performs the bounded opposite-turn, same-offset-distance, counterturn return maneuver with encoder correction; it remains stopped if the forward path is blocked, on scan fault, or at the cumulative clearance limit. Object width and depth are derived from the scan; only robot geometry and safety margins are fixed |

*Method:* **auto** = `TEST_CHECK` in code, result printed on the console;
**manual** = a person observes the result (LED, scope, meter, phone app…).

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| YYYY-MM-DD | S5-U01 | `abc1234` | | PASS / FAIL | `logs/YYYY-MM-DD_….txt` | |
