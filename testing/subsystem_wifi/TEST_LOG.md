# WiFi subsystem: test log

**Subsystem:** WiFi, commands and telemetry (Buddy 1)  ·  **Student ID:** 2501129  ·  **Code:** `app_program/subsystem_wifi/`

See `testing/README.md` for how to run tests and record results.

## Test cases

Define a test here before running it. Test IDs never change.

| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |
|---|---|---|---|---|---|
| W-U01 | Tests run in a task context | | auto | `make NET=lwip MQTT=1 TEST=1` | `[TEST] W-U01 PASS` |
| W-U02 | Publish rejects an invalid topic | `wifi_telemetry_publish` | auto | as above | `[TEST] W-U02 PASS` |
| W-U03 | Valid publish is queued and counted | `wifi_telemetry_publish` | auto | as above | `[TEST] W-U03 PASS` |
| W-U04 | Command poll rejects NULL | `wifi_command_poll` | auto | as above | `[TEST] W-U04 PASS` |
| W-U05 | `stop 7` on `car22/cmd` becomes STOP, arg 7 | MQTT -> `wifi_command_poll` | auto | as above | `[TEST] W-U05 PASS` |
| W-U06 | Commands case-insensitive, `estop` not read as `stop` | MQTT -> `wifi_command_poll` | auto | as above | `[TEST] W-U06 PASS` |
| W-U07 | Other topics and unknown commands ignored | MQTT -> `wifi_command_poll` | auto | as above | `[TEST] W-U07 PASS` |
| W-I01 | Telemetry reaches the broker | `car22/telemetry/#` | manual | `mosquitto_sub -h <broker> -t "car22/#" -v` | `car22/telemetry/distance` counts up once a second |
| W-I02 | Command round trip | `car22/cmd` | manual | `mosquitto_pub -h <broker> -t car22/cmd -m ping` | `car22/telemetry/state` = 4 (CONNECTED) |
| W-I03 | Reconnect after broker restart | link recovery | manual | stop and restart mosquitto | state goes CONNECTED -> CONNECTING -> CONNECTED, reconnects=1 |

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| 2026-10-27 | W-I01 | 2859576 | zhiyu-l | PASS | serial + mosquitto -v screenshots | Pico W standalone, broker on laptop (Windows). `car22/telemetry/distance` 1/s, heartbeat round trip, published=161 sent=160 dropped=0 failed=0. Messages queued while joining WiFi were flushed on connect. |
| 2026-10-27 | W-I02 | 2859576 | zhiyu-l | PASS | serial screenshot | `ping` -> RX on car22/cmd, cmds=1; `stop 7` -> `command 1 arg=7 seq=2 queued`. |
| 2026-10-27 | W-I01 | 2859576 | zhiyu-l | PASS | serial screenshot | Repeated with Pico mounted on Robo Pico alongside S5 obstacle scan: CONNECTED, dropped=0 failed=0. |
| 2026-10-27 | W-I03 | 2859576 | zhiyu-l | FAIL | serial screenshot | Broker loss detected, but reconnect flooded `mqtt_client_connect() failed, err=-10` (ERR_ISCONN): poll loop and retry timer both called mqtt_utk_start(). Fixed in 48f13ee. |
| 2026-10-27 | W-I03 | 48f13ee | zhiyu-l | PASS | serial screenshots | Broker stopped: `status 256`, CONNECTED -> CONNECTING, calm retries, telemetry dropped (not blocked) once the 16-slot queue filled. Broker restarted: CONNECTING -> CONNECTED, both topics resubscribed, backlog flushed (sent 16 -> 39), reconnects=1, failed=0. |
| 2026-10-27 | W-U01..W-U07 | 7953aed | zhiyu-l | PASS | serial screenshot | `make NET=lwip MQTT=1 TEST=1`, Pico on Robo Pico. `subsystem_wifi SUMMARY 7 passed, 0 failed`. Same test image: subsystem5 8/8 passed. |
