# Subsystem 1 (WiFi): test log

**Subsystem:** WiFi, commands and telemetry (Buddy 1)  ·  **Student ID:** 2501129  ·  **Code:** `app_program/subsystem1/`

See `testing/README.md` for how to run tests and record results.

## Test cases

> **Renamed 2026-10-28.** The WiFi code moved from `subsystem_wifi/` to `subsystem1/`, and the test IDs changed from `W-` to `S1-` to match the other subsystems. Each ID keeps its number: `W-U08` is now `S1-U08`, `W-I03` is now `S1-I03`. Results rows recorded before the move keep their original `W-` IDs, because old rows are never edited.

Define a test here before running it. Test IDs never change.

| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |
|---|---|---|---|---|---|
| S1-U01 | Tests run in a task context | | auto | `make NET=lwip MQTT=1 TEST=1` | `[TEST] S1-U01 PASS` |
| S1-U02 | Publish rejects an invalid topic | `wifi_telemetry_publish` | auto | as above | `[TEST] S1-U02 PASS` |
| S1-U03 | Valid publish is queued and counted | `wifi_telemetry_publish` | auto | as above | `[TEST] S1-U03 PASS` |
| S1-U04 | Command poll rejects NULL | `wifi_command_poll` | auto | as above | `[TEST] S1-U04 PASS` |
| S1-U05 | **Retired** (text commands replaced by binary, change requirement): `stop 7` on `car22/cmd` becomes STOP, arg 7 | MQTT -> `wifi_command_poll` | auto | as above | `[TEST] S1-U05 PASS` |
| S1-U06 | **Retired** (text commands): commands case-insensitive, `estop` not read as `stop` | MQTT -> `wifi_command_poll` | auto | as above | `[TEST] S1-U06 PASS` |
| S1-U07 | **Retired** (text commands; replaced by S1-U10): other topics and unknown commands ignored | MQTT -> `wifi_command_poll` | auto | as above | `[TEST] S1-U07 PASS` |
| S1-U08 | 3-byte binary STOP (seq 9, arg 7) is decoded | Change req.: binary command payload | auto | `make NET=lwip MQTT=1 TEST=1` | `[TEST] S1-U08 PASS` |
| S1-U09 | Max seq (31) and negative arg (-1) survive packing | Change req.: 5-bit seq, 16-bit arg | auto | as above | `[TEST] S1-U09 PASS` |
| S1-U10 | Bad length, empty payload, id NONE, id out of range rejected and counted; other topics ignored | Change req.: binary command payload | auto | as above | `[TEST] S1-U10 PASS` |
| S1-U11 | `WIFI_COMMAND` queue message is 4 bytes (was 12) | Change req.: inter-task queue messages | auto | as above | `[TEST] S1-U11 PASS` |
| S1-U12 | Telemetry values outside their bit range are rejected (`E_PAR`) | Change req.: field uses only its valid range | auto | as above | `[TEST] S1-U12 PASS` |
| S1-U13 | Telemetry frame is 71 bits = 9 bytes | Change req.: MQTT telemetry payload | auto | as above | `[TEST] S1-U13 PASS` |
| S1-U14 | Frame round trip with every field at its maximum | Change req.: masks and shifts packing | auto | as above | `[TEST] S1-U14 PASS` |
| S1-U15 | Frame round trip with every field at 0 (no bleed between fields) | as S1-U14 | auto | as above | `[TEST] S1-U15 PASS` |
| S1-U16 | Frame round trip with alternating bit patterns | as S1-U14 | auto | as above | `[TEST] S1-U16 PASS` |
| S1-U17 | ESTOP sets `WIFI_EVT_ESTOP_REQ` on the shared flag at once and is still queued | Change req.: shared fault bitmask; tribunal e-stop path | auto | as above | `[TEST] S1-U17 PASS` |
| S1-U18 | Another subsystem's fault bit reaches the frame; WiFi-loss bit matches the link | Change req.: shared fault bitmask, safe RMW | auto | as above | `[TEST] S1-U18 PASS` |
| S1-I01 | **Superseded by S1-I04** (text payloads): telemetry reaches the broker | `car22/telemetry/#` | manual | `mosquitto_sub -h <broker> -t "car22/#" -v` | `car22/telemetry/distance` counts up once a second |
| S1-I02 | **Superseded by S1-I05** (text payloads): command round trip | `car22/cmd` | manual | `mosquitto_pub -h <broker> -t car22/cmd -m ping` | `car22/telemetry/state` = 4 (CONNECTED) |
| S1-I03 | Reconnect after broker restart | link recovery | manual | stop and restart mosquitto | state goes CONNECTED -> CONNECTING -> CONNECTED, reconnects=1 |
| S1-I04 | Binary telemetry frame reaches the broker | `car22/telemetry` | manual | `mosquitto_sub -h <broker> -t car22/telemetry -t mtk3smp-pico/heartbeat -F "%t %x" \| python tools/wifi_mqtt_tool.py decode` | one 9-byte frame per second, `distance_cm` counts up, seq increments; heartbeat every 5 s |
| S1-I05 | Binary command round trip | `car22/cmd` | manual | `python tools/wifi_mqtt_tool.py cmd stop --arg 7 --out cmd.bin` then `mosquitto_pub -h <broker> -t car22/cmd -f cmd.bin`; repeat with `ping` | serial report `cmds` +1 for stop; `ping` makes an extra frame appear |
| S1-I06 | WiFi-loss bit while the broker is down | `car22/telemetry` fault field | manual | stop mosquitto for 10 s, restart, watch the decoder | frames queued while down show `fault=0x8000 (WIFI_LOSS)`; bit clears once CONNECTED |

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
