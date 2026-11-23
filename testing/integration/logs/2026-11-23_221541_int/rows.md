| 2026-11-23 | INT-01 | `1756771` | 2500648 | FAIL | `testing/integration/logs/2026-11-23_221541_int/results.json` | GET / -> None; telemetry missing or wrong length |
| 2026-11-23 | INT-02 | `1756771` | 2500648 | PASS | `testing/integration/logs/2026-11-23_221541_int/results.json` | ping 200 (19 B), stop 204, mode7 400, STOP+throttle 400, moving+throttle0 400, bit7 400 |
| 2026-11-23 | INT-03 | `1756771` | 2500648 | PASS | `testing/integration/logs/2026-11-23_221541_int/results.json` | distance 0->0 mm while disarmed |
| 2026-11-23 | INT-04 | `1756771` | 2500648 | PASS | `testing/integration/logs/2026-11-23_221541_int/results.json` | start 204, owner 1->1 (1=MANUAL, 2=AUTO), distance 0->277 mm |
| 2026-11-23 | INT-05 | `1756771` | 2500648 | PASS | `testing/integration/logs/2026-11-23_221541_int/results.json` | moved 0->115 mm before stop; stop 204, steady 169->169 mm, drive after stop 169->169 mm |
| 2026-11-23 | INT-06 | `1756771` | 2500648 | PASS | `testing/integration/logs/2026-11-23_221541_int/results.json` | moved 0->147 mm while driving; after the last DRIVE 250->250 mm |
| 2026-11-23 | INT-07 | `1756771` | 2500648 | PASS | `testing/integration/logs/2026-11-23_221541_int/results.json` | set_mode auto 204, owner 2 (2=AUTO), steady 250->250 mm; set_mode manual 204, owner 1 |
| 2026-11-23 | INT-08 | `1756771` | 2500648 | PASS | `testing/integration/logs/2026-11-23_221541_int/results.json` | obstacle_live_cm_x10 = 380 |
| 2026-11-23 | INT-09 | `1756771` | 2500648 | PASS | `testing/integration/logs/2026-11-23_221541_int/results.json` | reverse 169 mm, owner 1; forward_left 111 mm, owner 1; forward_right 197 mm, owner 1 (owner 1=MANUAL, 2=AUTO means S5 took over) |
| 2026-11-23 | INT-10 | `1756771` | 2500648 | PASS | `testing/integration/logs/2026-11-23_221541_int/results.json` | estop 204; distance 197->197 mm; RESET THE CAR NOW |
