# Subsystem 1: WiFi Commands and Telemetry Guide

This guide describes how Subsystem 1 (Buddy 1) links the handheld remote, the car and the laptop over WiFi: how the two Picos find each other, how commands reach the car's motors, how telemetry comes back, and what happens when the link fails.

## 1. The two Picos and their roles

| Pico | Build | REST role | What S1 does on it |
|---|---|---|---|
| Car | `REST=server WIFI_ONLY=0 REMOTE_DRIVE_TEST=1` | server on port 8080 | Receives commands, queues them for the car's drive task, and serves the telemetry frame |
| Handheld remote | `REST=client WIFI_ONLY=1` | client | Sends the IMU task's commands to the car, polls the car's telemetry, and tells the remote whether the car is in MANUAL |

The laptop can act as a second client at the same time (`tools/pico_dashboard.py`, `tools/wifi_tool.py`). Both Picos join the same hotspot, set in `config/wifi_secrets.h`. Full build commands are in the main `README.md`, section 4.

**Implemented in:** [`subsystem1.c`](./subsystem1.c), [`subsystem1.h`](./subsystem1.h), and the REST layer [`rest_utk_server.c`](../../lib/liblwip/sysdepend/pico_rp2040/rest_utk_server.c) / [`rest_utk_client.c`](../../lib/liblwip/sysdepend/pico_rp2040/rest_utk_client.c).

## 2. Who owns what

The radio and the TCP/IP stack (lwIP) belong to the kernel's WiFi service task, `cyw43_utk_task`. No other task may call radio, lwIP or REST functions. Subsystem 1 is split in two so that rule holds:

- **REST hooks** (`rest_utk_app_*` in `subsystem1.c`) run *inside* `cyw43_utk_task`. They never wait: message buffers are used with `TMO_POL`.
- **`wifi_task`** (priority 22, the lowest band, so WiFi never delays control) runs every 100 ms. It tracks the link state, keeps the WiFi-loss fault bit correct, and prints a statistics line every 10 s.

Other subsystems only use the public API in `subsystem1.h`:

| Function | Used by | Purpose |
|---|---|---|
| `wifi_telemetry_publish(topic, value)` | car drive task (`app_main.c`) | Store the latest value of one telemetry field |
| `wifi_command_poll(&cmd)` | car drive task | Take the next command, `E_TMOUT` if none |
| `wifi_attach_fault_flag(flgid)` | car startup (`app_main.c`) | Connect the shared fault / ESTOP event flag |
| `wifi_command_send(id, arg)` | remote IMU task (S4) | Queue a command for the car |
| `wifi_car_manual_selected()`, `wifi_car_reported_mode()` | remote IMU task | Is the car in MANUAL? Which mode does the status LED show? |
| `wifi_get_state()` | both | Current link state |

These are interfaces IF-01, IF-02, IF-03 and IF-07 in `TEAM.md`, section 5.

## 3. Overall flow

```mermaid
flowchart LR
    subgraph Remote["Handheld remote (REST client)"]
        IMU["imu_task (S4)<br/>tilt -> DRIVE"] -->|wifi_command_send| OUT[("mbf_cmd_out<br/>8 commands")]
        OUT --> CLI["REST client<br/>100 ms tick"]
        CLI -->|decode STATE| MODE["car mode<br/>(trusted 5 s)"]
        MODE --> IMU
    end
    subgraph Car["Car (REST server)"]
        SRV["REST server :8080"] -->|accept_command| RX[("mbf_wifi_rx<br/>8 commands")]
        RX -->|wifi_command_poll| DRV["robot_cmd_test_task<br/>(drive task)"]
        DRV -->|wifi_telemetry_publish| LAT[("latest values<br/>mtx_wifi_data")]
        LAT -->|wifi_build_frame| SRV
        SRV -.->|ESTOP: bit 16| FLG[("fault flag")]
        FLG -.-> DRV
    end
    CLI -- "POST /cmd" --> SRV
    SRV -- "GET /telemetry<br/>19-byte frame" --> CLI
    LAP["Laptop dashboard"] -- "POST /cmd, GET /telemetry" --> SRV
```

## 4. Start-up and finding the car

1. Each Pico joins the hotspot. `wifi_task` reports every link-state change on the console, for example `wifi: state JOINING -> WAIT_IP`.
2. The car starts its REST server (`rest: server listening on http://<ip>:8080`) and sends a 1-byte discovery beacon (team number 22) on UDP port 5141 every second.
3. The remote listens for that beacon and points its client at the sender (`rest: found car at <ip> (beacon)`), so the car's IP never has to be typed in. `REST_SERVER_IP` in `wifi_secrets.h` is only an optional first guess.
4. The link is **CONNECTED** when the REST layer works. On the car, that means the server is listening. On the remote, it means the car is answering.

| Link state | Meaning |
|---|---|
| INIT | Radio not ready yet |
| JOINING | Joining the hotspot |
| WAIT_IP | Joined, waiting for an IP address |
| CONNECTING | Has an IP; REST not working yet (remote: car not answering) |
| CONNECTED | REST working |
| RECOVERING | Not currently reported by `wifi_task`; reserved |
| RADIO_FAULT | The radio failed to start |

## 5. Command path (remote or laptop to car)

1. The remote's IMU task calls `wifi_command_send(id, arg)`. S1 checks the id and argument (`E_PAR` if bad), adds a 5-bit sequence number, and queues it in `mbf_cmd_out`. It never waits on the network (`E_TMOUT` if 8 commands are already waiting).
2. Every 100 ms the REST client sends one request. **Commands go first**, so a STOP never waits behind telemetry. A DRIVE command is resent with every IMU sample (every 200 ms). It is treated as a stream, so a telemetry poll that is due may go before it, which keeps the car's mode report fresh.
3. Each request has a **1 s timeout**. A command is tried **3 times**, then dropped. After **4 failed requests in a row**, the remote reports the car unreachable.
4. On the car, `POST /cmd` is checked by `accept_command()`:

| Reply | When |
|---|---|
| `204` | Command valid and queued for the drive task (queued, not yet acted on) |
| `200` + telemetry frame | `PING`: answered by S1 itself, never queued |
| `400` | Wrong length, unknown id, or a bad DRIVE / SET_MODE argument |
| `503` | Drive task's queue full (never for ESTOP, see section 7) |

5. The drive task calls `wifi_command_poll()` and acts on the command.

### Command format

The body is 1 byte, or 3 bytes with an argument:

| Byte | Bits | Field |
|---|---|---|
| 0 | 0-2 | Command id |
| 0 | 3-7 | Sequence number (0-31) |
| 1-2 | | Optional signed 16-bit argument, little-endian |

| Id | Command | Argument |
|---|---|---|
| 1 | STOP | none |
| 2 | START | none (arms MANUAL) |
| 3 | PING | none |
| 4 | ESTOP | none (latches until the car is reset) |
| 5 | DRIVE | mode bits 0-2 (STOP, FORWARD, SPIN_LEFT, FORWARD_LEFT, SPIN_RIGHT, FORWARD_RIGHT, REVERSE) + throttle bits 3-6 (1-15; 0 only with STOP); bit 7 = 0 |
| 6 | SET_MODE | 0 = MANUAL, 1 = AUTO (disarmed), 2 = arm AUTO |

DRIVE is rejected for mode 7, bit 7 set, STOP with a throttle, or a moving mode with throttle 0. `WIFI_DRIVE_ARG(mode, throttle)` in `subsystem1.h` packs the argument.

## 6. Telemetry path (car to remote and laptop)

1. The car's drive task calls `wifi_telemetry_publish(topic, value)` whenever a value changes. Each value is checked against its bit range (`E_PAR` if out of range) and stored under the mutex `mtx_wifi_data`. The latest value wins.
2. `GET /telemetry` builds a fresh 19-byte frame from the latest values.
3. The remote polls `GET /telemetry` every second and decodes only the owner field (`STATE`). The dashboard decodes all of it.

### Frame layout (149 bits = 19 bytes, packed LSB-first)

| Bits | Field | Range / meaning |
|---|---|---|
| 0-7 | seq | Frame counter, wraps at 255 |
| 8-10 | link | Car's link state |
| 11-24 | present | 1 bit per field: has a value been published yet? |
| 25-27 | state | Motor owner: 0 unknown, 1 MANUAL, 2 AUTO |
| 28-41 | distance_mm | Session distance, START to STOP |
| 42-55 | move_mm | Current or last move |
| 56-69 | bypass_mm | Current or last AUTO bypass |
| 70-81 | obstacle_cm_x10 | Obstacle range at detection, 0.1 cm |
| 82-93 | obstacle_live_cm_x10 | Latest live ultrasonic range, 0.1 cm |
| 94-101 | obstacle_width_cm | 0 = not measured |
| 102-103 | obstacle_edges | Bit 0 left edge seen, bit 1 right edge seen |
| 104-106 | obstacle_status | Buddy 5 bypass phase |
| 107-108 | bypass_side | 0 none, 1 left, 2 right |
| 109-118 | bypass_offset_cm_x10 | Planned sideways offset, 0.1 cm |
| 119-121 | bypass_result | 0 none, 1 running, 2 complete, 3 stall, 4 heading, 5 no plan, 6 cancelled, 7 other |
| 122-132 | heading_err_x10 | Compass error, 0.1 deg, sent with +1024 bias |
| 133-148 | fault | 16-bit system fault word (bit 15 = WiFi loss) |

`tools/wifi_tool.py` uses the same layout. If a `WIFI_BITS_*` value changes, update `FRAME_FIELDS` in the tool and reflash **both** Picos, because the remote checks the frame length.

### How the remote uses the car's mode

The remote trusts the car's reported mode for **5 s** (`WIFI_CAR_MODE_MAX_AGE_MS`). It sends DRIVE only while a fresh report says MANUAL. If the car reports AUTO, or the report is older than 5 s, DRIVE pauses (`[IMU MODE] car=AUTO; DRIVE paused`). The remote's GP28 LED shows the mode: green MANUAL, blue AUTO, blinking red unknown or no link.

## 7. Safety behaviour

| Event | What happens |
|---|---|
| WiFi link lost on the car | `wifi_task` sets fault bit 15 (WiFi loss) within 100 ms. The drive task stops the motors and **disarms**. After reconnecting, the car needs START again. |
| Remote goes silent | The drive task stops the wheels if no DRIVE arrives for 700 ms. |
| ESTOP | S1 sets bit 16 on the shared fault flag *before* queueing the command, so it still works if the queue is full (the reply is still 204). The drive task clears the bit and latches ESTOP; only a car reset clears it. |
| Car in AUTO | The remote stops sending DRIVE until the car reports MANUAL again. |
| Bad command | Rejected with 400 and counted; the car ignores it. |

## 8. Recovery

- **Car resets or loses power:** the remote prints `rest: server <ip> unreachable` after 4 failed requests and keeps trying. When the car's beacon returns, it reconnects (`reachable`) without a reflash.
- **Hotspot drops:** both Picos go back through JOINING, WAIT_IP and CONNECTING to CONNECTED, and `reconnects` in the 10 s statistics line goes up by 1.
- **Why the timeout is 1 s:** it was 3 s, the same as lwIP's TCP SYN retry time. One lost packet then cost a 3 s stall and paused IMU driving. With 1 s, the next tick opens a fresh connection instead.

## 9. Change requirement: minimum-bit data

Every field is stored in exactly the bits its valid range needs (`WIFI_BITS_*` and `WIFI_MAX_*` in `subsystem1.h`):

- A command on the queue is 4 bytes (id 3 bits, seq 5 bits, arg 16 bits), down from 12.
- REST bodies are compact binary, packed with explicit masks and shifts, not by copying a bit-field struct. The compiler chooses bit-field layout, but the laptop needs a fixed wire format.
- Packed values shared between tasks are read and written only while holding `mtx_wifi_data`. Writing one bit-field rewrites the whole word around it.

## 10. Console messages to look for

| Message | Meaning |
|---|---|
| `wifi: state A -> B` | Link state changed |
| `wifi: CONNECTED published=… sent=… failed=… cmds=… rejected=… cmd_dropped=… reconnects=…` | Statistics, every 10 s |
| `rest: server listening on http://<ip>:8080` | Car: server up (note the IP) |
| `rest: found car at <ip> (beacon)` | Remote: found the car |
| `rest: server <ip> reachable` / `unreachable` | Remote: car answering or not |
| `rest: RX POST /cmd from <ip> (N B body) -> replied 204` | Car: received a command |
| `[IMU MODE] car=MANUAL; DRIVE allowed` | Remote: car mode changed |
| `rest: telemetry has N bytes, expected 19` | The two Picos run different firmware: reflash both |

## 11. Laptop tools

```sh
python tools/pico_dashboard.py                                    # both consoles, car state, START/STOP/ESTOP/AUTO, keyboard driving
python tools/wifi_tool.py rest-telemetry --host <car-ip> --watch  # decode telemetry once a second
python tools/wifi_tool.py rest-cmd start --host <car-ip>
python tools/wifi_tool.py rest-cmd drive --mode forward --throttle 8 --host <car-ip>
python tools/wifi_tool.py selftest                                # decoder matches the frame layout
```

## 12. Tests

Unit tests are in [`subsystem1_test.c`](./subsystem1_test.c) (build with `TEST=1`). Hardware tests and results are in [`testing/subsystem1/TEST_LOG.md`](../../testing/subsystem1/TEST_LOG.md).

## 13. Demo explanations

- **"How does the remote find the car?"** The car sends a beacon every second; the remote connects to whoever sent it. No IP is typed in.
- **"Why doesn't the car move when I tilt the remote?"** It boots disarmed. START arms it, and the remote only drives while the car reports MANUAL.
- **"What if WiFi drops?"** The car stops at once and disarms. It never keeps driving on an old command.
- **"Why binary, not JSON?"** The change requirement asks for the minimum number of bits: a whole command is 1 or 3 bytes, and all telemetry fits in 19.
- **"Can STOP get stuck behind other traffic?"** No. Commands go before telemetry, and ESTOP raises its flag before it is even queued.
