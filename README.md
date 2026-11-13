# Phase 7C — steering-priority ramp (Pico #2 / REST server ONLY)

Baseline: inf2004-robot-car(8).zip; patch touches ONLY the existing MANUAL
ramp block in app_program/app_main.c, plus adds a pure header and host test.
Current local motor duty constants can remain unchanged.

WHY: During FORWARD -> FORWARD_LEFT the motor target is L=9 R=16,
but application keeps applying L=20 R=20, then L=18 R=18, etc.
The priority ramp makes the inner wheel decelerate and/or the outer wheel
accelerate faster ONLY for forward diagonals; normal step remains 2,
priority step is 6. Stop is unchanged and immediate. Direction reversal
still goes through zero. No changes to IMU, Wi-Fi, command bit format,
auto worker or teammate motor driver.

POWER DOWN MOTOR BATTERY BEFORE EDIT/FLASH. Keep wheels raised for first test.

From repo root in PowerShell (extract this zip first):
  $kit = "$env:USERPROFILE\Downloads\robot_phase7c_steering_priority"
  git apply --check "$kit\robot_phase7c_steering_CRLF.patch"
  git apply "$kit\robot_phase7c_steering_CRLF.patch"
If check fails due to line endings, use the LF patch instead, ONE only.
Do not force or use --reject. Stop if neither --check passes.

Host test from repo root:
  gcc -std=c11 -Wall -Wextra -Werror tests/robot_manual_steer_ramp_test.c -o robot_manual_steer_ramp_test.exe
  .\robot_manual_steer_ramp_test.exe
Expected: PASS: steering-priority ramp, mirrored turns, reverse guard

WSL build_make server:
  make -j8 WIFI=cyw43 NET=lwip MQTT=0 REST=server WIFI_ONLY=0 REMOTE_DRIVE_TEST=1 TEST=0 SMP=0 PICO_SDK_PATH=/mnt/c/Users/User/.pico-sdk/sdk/2.3.1

Flash ONLY Pico #2 server UF2. Pico #1 is unchanged from Phase 7B.
Test with WHEELS RAISED and power disconnect immediately accessible.
Start car first, then handheld neutral. Check Armed=1. Hold forward then
switch to forward-left; first log should show Applied R > Applied L.
Also check forward-right mirror, neutral immediate STOP, spin/reverse and
loss-of-link stop. Do not floor-drive before stop/failsafe checks pass.

If you need to undo ONLY this patch:
  git apply -R "$kit\robot_phase7c_steering_CRLF.patch"
(or LF as applied). Be aware -R fails if you later edit these lines.
