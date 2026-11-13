Phase 7B — Controlled forward-diagonal throttle assist

Based on ZIP (8), preserving all local motor-duty tuning in app_main.c.
Source touched: app_program/subsystem4/imu.c (two small insertions only).
New files: app_program/robot_manual_diagonal.h and tests/robot_manual_diagonal_test.c.

From repo root in PowerShell:
  git status --short
  git apply --check <PATH_TO_PATCH>
  git apply <PATH_TO_PATCH>

Use robot_phase7b_diagonal_CRLF.patch for files saved with CRLF endings.
If that check fails, try robot_phase7b_diagonal_LF.patch instead.
Do NOT apply both. If both fail, stop; local imu.c differs from ZIP (8).

Test:
  gcc -std=c11 -Wall -Wextra -Werror tests/robot_manual_diagonal_test.c -o robot_manual_diagonal_test.exe
  .\robot_manual_diagonal_test.exe

Build Pico #1 client (in build_make, WSL):
  make -j8 WIFI=cyw43 NET=lwip MQTT=0 REST=client WIFI_ONLY=1 REMOTE_DRIVE_TEST=0 TEST=0 SMP=0 PICO_SDK_PATH=/mnt/c/Users/User/.pico-sdk/sdk/2.3.1

Test in standalone IMU mode first (IMU_DIAGNOSTIC_ONLY=1). Later restore to 0
and rebuild Pico #1 to send commands to Pico #2. Car is NOT reflashed.
Before motor tests: wheels raised, low-duty configuration, neutral STOP
and physical power disconnect ready. Do not increase motor values yet.
