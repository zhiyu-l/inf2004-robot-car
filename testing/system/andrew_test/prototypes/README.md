# Archived AUTO prototypes

Early AUTO-mode logic (andrew086, phases 5B–9A), moved here from
`app_program/auto/` on 24 Nov 2026 because no firmware includes it.
The shipped AUTO path is in `app_program/app_main.c` and Subsystem 5.

| Header | What it was |
|---|---|
| `robot_auto_dryrun.h` | AUTO session simulated without motors |
| `robot_auto_gate.h` | Session ticket: invalidated by STOP / ESTOP / mode switch / WiFi loss |
| `robot_auto_forward_probe.h` | Classifies one front ultrasonic reading (obstacle / clear / invalid) |
| `robot_auto_side_scan.h` | Side-scan decision built on the forward probe |

They stay here, rather than being deleted, so the host tests in the folder
above (`robot_auto_*_test.c`) still build and run. Do not include them from
`app_program/`; if one is needed again, move it back into the subsystem or
shared folder that owns it.
