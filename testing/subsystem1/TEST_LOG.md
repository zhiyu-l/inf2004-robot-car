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
| S1-U13 | **Retired** (distance is now 14-bit mm, replaced by S1-U23): telemetry frame is 71 bits = 9 bytes | Change req.: MQTT telemetry payload | auto | as above | `[TEST] S1-U13 PASS` |
| S1-U14 | Frame round trip with every field at its maximum | Change req.: masks and shifts packing | auto | as above | `[TEST] S1-U14 PASS` |
| S1-U15 | Frame round trip with every field at 0 (no bleed between fields) | as S1-U14 | auto | as above | `[TEST] S1-U15 PASS` |
| S1-U16 | Frame round trip with alternating bit patterns | as S1-U14 | auto | as above | `[TEST] S1-U16 PASS` |
| S1-U17 | ESTOP sets `WIFI_EVT_ESTOP_REQ` on the shared flag at once and is still queued | Change req.: shared fault bitmask; tribunal e-stop path | auto | as above | `[TEST] S1-U17 PASS` |
| S1-U18 | Another subsystem's fault bit reaches the frame; WiFi-loss bit matches the link | Change req.: shared fault bitmask, safe RMW | auto | as above | `[TEST] S1-U18 PASS` |
| S1-I01 | **Superseded by S1-I04** (text payloads): telemetry reaches the broker | `car22/telemetry/#` | manual | `mosquitto_sub -h <broker> -t "car22/#" -v` | `car22/telemetry/distance` counts up once a second |
| S1-I02 | **Superseded by S1-I05** (text payloads): command round trip | `car22/cmd` | manual | `mosquitto_pub -h <broker> -t car22/cmd -m ping` | `car22/telemetry/state` = 4 (CONNECTED) |
| S1-I03 | Reconnect after broker restart | link recovery | manual | stop and restart mosquitto | state goes CONNECTED -> CONNECTING -> CONNECTED, reconnects=1 |
| S1-I04 | Binary telemetry frame reaches the broker | `car22/telemetry` | manual | `mosquitto_sub -h <broker> -t car22/telemetry -t mtk3smp-pico/heartbeat -F "%t %x" \| python tools/wifi_mqtt_tool.py decode` | one 9-byte frame per second, `distance_mm` counts up, seq increments; `obstacle_status` is decoded by name and value when present; heartbeat every 5 s |
| S1-I05 | Binary command round trip | `car22/cmd` | manual | `python tools/wifi_mqtt_tool.py cmd stop --arg 7 --out cmd.bin` then `mosquitto_pub -h <broker> -t car22/cmd -f cmd.bin`; repeat with `ping` | serial report `cmds` +1 for stop; `ping` makes an extra frame appear |
| S1-I06 | WiFi-loss bit while the broker is down | `car22/telemetry` fault field | manual | stop mosquitto for 10 s, restart, watch the decoder | frames queued while down show `fault=0x8000 (WIFI_LOSS)`; bit clears once CONNECTED |
| S1-U19 | REST `POST /cmd` hook: 3-byte STOP queued for the controller (204), bad length rejected (400), PING answered with a frame (200) | REST `POST /cmd` -> `wifi_command_poll` | auto | `make NET=lwip REST=server WIFI_ONLY=1 TEST=1` | `[TEST] S1-U19 PASS` |
| S1-U20 | REST `GET /telemetry` hook returns one 9-byte frame | REST `GET /telemetry` | auto | as S1-U19 | `[TEST] S1-U20 PASS` |
| S1-U21 | `wifi_command_send` rejects id NONE / out of range, queues a valid id | `wifi_command_send` | auto | `make NET=lwip REST=client WIFI_ONLY=1 TEST=1` | `[TEST] S1-U21 PASS` |
| S1-U22 | `wifi_command_send` returns `E_NOSPT` in any image that is not the REST client | `wifi_command_send` | auto | `make NET=lwip MQTT=1 TEST=1` (or the REST=server test image) | `[TEST] S1-U22 PASS` |
| S1-U23 | **Retired** (barcode field removed, replaced by S1-U30): telemetry frame is 79 bits = 10 bytes (`distance_mm` 14 bits, 0..16383, same as Buddy 2 `motion_feedback_t.distance_mm`; includes 3-bit Buddy 5 obstacle status) | Change req.: telemetry payload | auto | any `TEST=1` build | `[TEST] S1-U23 PASS` |
| S1-U24 | ESTOP with the controller queue full: request bit still raised, drop counted, reported as accepted (REST=server image: `POST /cmd` answers 204, not 503) | `accept_command`, tribunal e-stop path | auto | any `TEST=1` build | `[TEST] S1-U24 PASS` |
| S1-U25 | A WiFi-loss bit left wrong on the shared flag is corrected by `wifi_task` within 300 ms | `wifi_attach_fault_flag`, shared fault bitmask | auto | any `TEST=1` build | `[TEST] S1-U25 PASS` |
| S1-U26 | Detaching the fault flag clears WiFi's loss bit and leaves other subsystems' bits | `wifi_attach_fault_flag(0)` | auto | any `TEST=1` build | `[TEST] S1-U26 PASS` |
| S1-U27 | DRIVE (id 5) decoded: forward+left as 3 bytes, stop+straight as 1 byte | `WIFI_CMD_DRIVE`, `WIFI_DRIVE_ARG` (used by S4 `imu_task`) | auto | any `TEST=1` build | `[TEST] S1-U27 PASS` |
| S1-U28 | DRIVE with steering 3, arg 8 or arg -1 rejected and counted | `WIFI_CMD_DRIVE` arg uses only 3 bits | auto | any `TEST=1` build | `[TEST] S1-U28 PASS` |
| S1-U29 | `wifi_command_send` rejects a bad DRIVE arg, queues forward+right | `wifi_command_send` | auto | `make NET=lwip REST=client WIFI_ONLY=1 TEST=1` | `[TEST] S1-U29 PASS` |
| S1-U30 | Telemetry frame is 72 bits = 9 bytes (barcode field and its `present` bit removed: Buddy 3 left the team; keeps the 3-bit Buddy 5 obstacle status) | Change req.: telemetry payload | auto | any `TEST=1` build | `[TEST] S1-U30 PASS` |
| S1-I07 | Car REST server answers the laptop (no second Pico yet) | REST server | manual | flash `..._rest_server_wifionly.uf2`, note `rest: server listening on http://<ip>:8080`; on the laptop: `python tools/wifi_mqtt_tool.py rest-status --host <ip>`, `rest-telemetry --host <ip> --watch`, `rest-cmd stop --arg 7 --host <ip>`, `rest-cmd ping --host <ip>`, `rest-cmd drive --move forward --steer left --host <ip>`, `rest-cmd drive --arg 6 --host <ip>` | status line printed; one frame per second with `distance_mm` counting up; `stop` and the good `drive` -> `204 accepted`, `drive --arg 6` -> `400 rejected`, `ping` -> `200` + a frame; car console logs each request as `rest: RX ...` |
| S1-I08 | Two-board REST link: controller Pico polls telemetry and sends commands to the car Pico | REST client -> server | manual | car: `..._rest_server_wifionly.uf2`; controller: put the car's IP in `REST_SERVER_IP`, build and flash `..._rest_client_wifionly.uf2`; watch both consoles | controller: `rest: server <ip> reachable`, then `rest: TX GET /telemetry -> car replied 200: seq=... dist=...mm` once a second with dist counting up, and `rest: TX POST /cmd PING ... -> car replied 200` every 5 s; car: matching `rest: RX GET /telemetry from <controller ip> ... -> replied 200` and `rest: RX POST /cmd ... (1 B body) -> replied 200` lines; both report `wifi: state ... -> CONNECTED` |
| S1-I09 | Controller recovers when the car restarts | REST client recovery | manual | during S1-I08, press reset on (or unplug) the car Pico for ~10 s, then let it boot | controller prints `unreachable`, demo PINGs show `-> no reply after 3 tries, dropped`, no crash; once the car is back: `reachable` again and telemetry resumes without reflashing the controller |
| S1-I10 | Car runs REST and MQTT together | REST + MQTT on one image | manual | flash `make NET=lwip MQTT=1 REST=server WIFI_ONLY=1`; repeat S1-I04 (mosquitto) and S1-I07 (laptop REST) at the same time | both pass: MQTT frames 1/s on `car22/telemetry` and REST answers; `failed=0` in the 10 s report. MQTT `seq` skips a number for each REST frame (they share one counter), and `sent` counts both transports |
| S1-I11 | Buddy 5 obstacle status reaches WiFi telemetry | `WIFI_TOPIC_OBSTACLE_STATUS` | manual | Set `BENCH_WIFI_ENABLE` to `1U` in `app_program/bench_config.h`, build and flash the regular bench image, then decode `car22/telemetry` with the S1-I04 command while supervising a Buddy 5 obstacle run | The decoded `obstacle_status` shows the named status and numeric value when published; status is sampled into frames at the normal 1-second telemetry interval, so brief phases may not appear |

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
| 2026-11-01 | S1-U01..S1-U04, S1-U08..S1-U12, S1-U14..S1-U20, S1-U22..S1-U26 | e4e38a7 | zhiyu-l | PASS | serial screenshot | `make NET=lwip REST=server WIFI_ONLY=1 TEST=1` (car image), Pico W standalone. `subsystem1 SUMMARY 21 passed, 0 failed`. Link was JOINING during the run, so S1-U18/S1-U25 checked the not-CONNECTED case. |
| 2026-11-01 | S1-U01..S1-U04, S1-U08..S1-U12, S1-U14..S1-U18, S1-U21, S1-U23..S1-U26 | e4e38a7 | zhiyu-l | PASS | serial screenshot | `make NET=lwip REST=client WIFI_ONLY=1 TEST=1` (remote image), Pico W standalone. `subsystem1 SUMMARY 19 passed, 0 failed`. Link was JOINING during the run. |
| 2026-11-01 | S1-U01..S1-U04, S1-U08..S1-U12, S1-U14..S1-U20, S1-U22..S1-U28 | 07ee0da | zhiyu-l | PASS | serial screenshot | `make NET=lwip REST=server WIFI_ONLY=1 TEST=1` (car image, new prof-template app_main WIFI_ONLY path), Pico W standalone. `subsystem1 SUMMARY 23 passed, 0 failed`. Adds DRIVE (S1-U27, S1-U28). Link was JOINING during the run; afterwards CONNECTED, server listening on :8080. |
| 2026-11-01 | S1-U01..S1-U04, S1-U08..S1-U12, S1-U14..S1-U18, S1-U21, S1-U23..S1-U29 | 07ee0da | zhiyu-l | PASS | serial screenshot | `make NET=lwip REST=client WIFI_ONLY=1 TEST=1` (remote image), Pico W standalone. `subsystem1 SUMMARY 22 passed, 0 failed`. Adds DRIVE (S1-U27..S1-U29). Afterwards got an IP and pointed at the car server. |
