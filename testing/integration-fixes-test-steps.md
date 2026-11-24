# Test steps — `integration-fixes` branch

How to build and run the tests for the integration-fixes branch. Everything
runs in **WSL (Ubuntu)**, which already has `arm-none-eabi-gcc` 13.2,
`make`, `gcc`, `python3` and `~/pico/pico-sdk` (with lwip).

Open an Ubuntu terminal (or run `wsl` in PowerShell) and go to the repo:

```bash
cd "/mnt/c/SIT_Uni_(Local)/Y2T1/ESP/inf2004-robot-car"
git branch --show-current     # must print: integration-fixes
```

---

## 1. Tests that don't need a Pico

```bash
python3 tools/wifi_tool.py selftest

cd testing/system/andrew_test
for f in *.c; do
  gcc -std=c99 -Wall -o /tmp/t "$f" -lm && /tmp/t > /dev/null \
    && echo "PASS $f" || echo "FAIL $f"
done
cd ../../..
```

**Expected**
- `selftest: OK (frame 149 bits = 19 bytes, no hump peak; commands match the C tests)`
- 13 `PASS` lines, one per `robot_*_test.c`

---

## 2. Build the two test images

```bash
cd build_make
SDK=~/pico/pico-sdk

# Car, TEST=1
make -j8 WIFI=cyw43 NET=lwip REST=server WIFI_ONLY=0 REMOTE_DRIVE_TEST=1 TEST=1 SMP=0 PICO_SDK_PATH=$SDK

# Controller (handheld), TEST=1
make -j8 WIFI=cyw43 NET=lwip REST=client WIFI_ONLY=1 REMOTE_DRIVE_TEST=0 TEST=1 SMP=0 PICO_SDK_PATH=$SDK
```

**Output files** (in `build_make/`)
- `mtk3pico_smp0_usb_cdc_wifi_lwip_rest_server_remote_drive_test.uf2`
- `mtk3pico_smp0_usb_cdc_wifi_lwip_rest_client_wifionly_test.uf2`

To open the folder in Windows Explorer and drag the files onto the Pico,
run `explorer.exe .`. Ignore any `mtk3pico_smp1_…` files there; they
are stale builds from before.

---

## 3. Run the car's tests

> **No network needed.** The tests inject commands and build frames
> locally, so they pass with or without the hotspot. On the hotspot,
> make sure **nothing else sends commands to the car** during the run:
> keep the handheld off (or on its test image) and don't press anything
> in the dashboard. Watching its console is fine. Outside commands land
> in the same queue the tests read and cause false FAILs in S1-U08–U10,
> U27, U28, U31 and U32.

1. Hold **BOOTSEL** on the car's Pico W, plug in USB, release. A drive
   called **RPI-RP2** appears in Windows.
2. Copy `mtk3pico_smp0_usb_cdc_wifi_lwip_rest_server_remote_drive_test.uf2`
   onto it. The Pico reboots by itself.
3. On Windows, open the Pico's COM port at **115200 baud** (VS Code
   *Serial Monitor* or PuTTY), or watch the console in
   `python tools/pico_dashboard.py`. WSL can't see USB serial ports by
   default.
4. Check for these lines:
   - `[ROBOT] TEST build: drive task not started (motors idle)`
   - `[TEST] link CONNECTED after … ms wait`. The test image waits up
     to 20 s for WiFi. `NOT connected (offline tests)` is also fine, but
     run once **connected** too, so S1-U18/S1-U25 cover both cases.
   - `[TEST] === test run start ===`
   - one `[TEST] S1-Uxx PASS …` line per test
   - **`[TEST] subsystem1 SUMMARY 27 passed, 0 failed`**
   - `[TEST] === test run end ===`

In `TEST=1` builds the drive task is not started. The motors stay idle
even though the tests inject START / DRIVE / SET_MODE commands.

---

## 4. Run the controller's tests

> **Before you start, check the handheld hardware:**
> - **Pico W orientation on the Maker Pi Pico.** The Pico's USB port must
>   be at the same end as the USB / Pico outline printed on the board
>   (pin 1, GP0, matches the board's pin 1). Plugged in backwards it still
>   boots, because the GND pins line up, but the board's 3V3 rail and
>   Grove pins are on the wrong Pico pins. The IMU then gets no power and
>   never answers (`[MAG PROBE] ACK=0`), and the board's GPIO LEDs stay
>   dark.
> - **IMU on Grove 3 (GP4/GP5):** GND → GND, 3V3 → VIN, GP4 → SDA,
>   GP5 → SCL. Leave the GY-511's 3.3V pin empty. Wire with USB unplugged.
> - **Healthy boot lines:** `[MAG PROBE] ACK=1 ID=48-34-33`, no
>   `[IMU] Read failed` lines, and a `[PROTO TEST] Mode=…` line each time
>   a tilt changes the mode. Without the IMU you get `[IMU] Read failed`
>   every 200 ms; the tests still pass.
> - **Need per-sample IMU values?** Set `#define IMU_VERBOSE 1` in
>   `app_program/subsystem4/imu.c` and rebuild the remote. You then get
>   `[IMU RAW]` (and the compass lines) every 200 ms.

1. Flash `mtk3pico_smp0_usb_cdc_wifi_lwip_rest_client_wifionly_test.uf2`
   onto the handheld Pico W the same way.
2. Open its COM port at 115200 baud.
3. Check for **`[TEST] subsystem1 SUMMARY 26 passed, 0 failed`**

On the controller, `CONNECTED` means **the car is answering**, not just
"on the hotspot". For a connected run, power the car first (normal
firmware, wheels off the ground) and let it reach `CONNECTED`.

The controller runs S1-U21 and S1-U29 instead of the car's S1-U19,
S1-U20 and S1-U22. If the car is powered, these tests really send a
PING and a DRIVE STOP to it. That's harmless.

---

## What each test checks

| ID | Image | Checks |
|---|---|---|
| S1-U01 – U04 | both | task context, publish/poll API basics |
| S1-U08 – U10 | both | binary command decoding, bad length/id rejected |
| S1-U27 | both | DRIVE FORWARD_LEFT throttle 9 (3 bytes) and STOP (1 byte) decoded |
| S1-U28 | both | DRIVE rejects STOP+throttle, mode 7, moving with throttle 0, bit 7, -1 |
| S1-U31 | both | DRIVE modes 1–6 accepted at throttle 1 and 15 |
| S1-U32 | both | SET_MODE 0/1/2 accepted, 3 and -1 rejected |
| S1-U33 | both | car mode kept up to 3000 ms old, UNKNOWN after |
| S1-U11, U12 | both | 4-byte command message, telemetry range limits |
| S1-U30, U34 | both | frame is 149 bits / 19 bytes, 14 topics, no hump peak |
| S1-U14 – U16 | both | telemetry frame round trips |
| S1-U17, U18, U24 – U26 | both | ESTOP request bit, shared fault flag |
| S1-U19, U20 | car | REST POST /cmd and GET /telemetry hooks |
| S1-U22 | car | `wifi_command_send` refused outside the controller |
| S1-U21, U29 | controller | `wifi_command_send` checks ids and DRIVE/SET_MODE args |

---

## If something fails

- A failing test prints
  `[TEST] S1-Uxx FAIL  <description>   (<file>:<line>)`.
  Copy every `FAIL` line and the `SUMMARY` line.
- S1-U18 and S1-U25 compare the WiFi-loss bit with the live link state.
  They pass online or offline, but can rarely fail if WiFi connects or
  drops during the test. Re-run once before treating it as a real failure.
- Car fails among S1-U08–U32: check that nothing else (handheld,
  dashboard) was sending commands to the car during the run.
- If there's no output at all, rebuild with `CRASH_REPORT=1` and read
  GP0 (TX) at 115200 baud with a USB-serial adapter (see README
  section 3).

---

## 5. Flash the normal firmware

The four images in `build_make/` are always the two test images and the
two normal ones. To rebuild only the normal ones:

```bash
# Car
make -j8 WIFI=cyw43 NET=lwip REST=server WIFI_ONLY=0 REMOTE_DRIVE_TEST=1 TEST=0 SMP=0 PICO_SDK_PATH=$SDK
# Controller
make -j8 WIFI=cyw43 NET=lwip REST=client WIFI_ONLY=1 REMOTE_DRIVE_TEST=0 TEST=0 SMP=0 PICO_SDK_PATH=$SDK
```

- Car: `mtk3pico_smp0_usb_cdc_wifi_lwip_rest_server_remote_drive.uf2`
- Controller: `mtk3pico_smp0_usb_cdc_wifi_lwip_rest_client_wifionly.uf2`

> **Keep the car's wheels off the ground for the first power-up.** The
> normal image drives the motors.

Flash order: **car first**, wait for `wifi: state … -> CONNECTED` on
its console, **then the remote**. The remote looks for the car's beacon
and sends START once the car answers.

---

## 6. Dashboard (Python, on Windows)

`tools/pico_dashboard.py` shows both Picos' consoles over WiFi, tracks
the car's state and sends commands to the car. You don't need the serial
monitor for the hardware check.

### Start it

```powershell
cd "C:\SIT_Uni_(Local)\Y2T1\ESP\inf2004-robot-car"
python tools/pico_dashboard.py --log $env:USERPROFILE\pico_live.log
```

- **Use Windows Python, not WSL.** WSL is behind its own virtual network
  and doesn't receive the Picos' UDP broadcasts (console on 5140, car
  beacon on 5141).
- **Join the laptop to the same hotspot** as the Picos.
- **First run:** allow Python through the Windows firewall ("Private
  networks"), or no packets arrive.
- **Start it before powering the Picos** to catch their boot lines.
- **Close `tools/netlog_listen.py`** if it's running; only one program
  can own UDP 5140.
- `--log FILE` appends every console line as it arrives, so someone else
  (or Claude) can follow the run live. Leave it on for test sessions.

### Read the window

| Part | What it tells you |
|---|---|
| Banner (top) | Are both Picos heard, and is the remote talking to the right car IP |
| **Car state bar** (under the banner) | `MANUAL` / `AUTO`, `ARMED` / `DISARMED`, `ESTOP LATCHED`, and **what to press next**. Updates from the car's console; shows `?` until the car's first status line (every few seconds) |
| Car / Remote cards | IP, WiFi and link state, who the remote is talking to, restarts and lost packets |
| **Last reply** (under the buttons) | **OK**: the car did it. **IGNORED**: the car refused it (reason given). **NOT CONFIRMED**: the car received it but didn't say it acted within 3 s |
| Console | Both Picos' output. Routine chatter (drive packets, telemetry, scan steps) is hidden; untick **hide routine chatter** to see it. **key events only** leaves mode changes, AUTO runs and errors. Red = error / incomplete / ignored, green = armed / complete |

### Buttons

| Button | Does | Greyed out when |
|---|---|---|
| **START** | Arms MANUAL | ESTOP latched, or the car is in AUTO |
| **STOP** (or **Space**) | Stops and disarms | never |
| **ESTOP** (or **Esc**, works anywhere) | Stops and latches; only a car reset clears it | never |
| **Go AUTO** | SET_MODE AUTO, then ARM as soon as the car confirms AUTO | ESTOP, or AUTO already running |
| **Back to MANUAL** | SET_MODE MANUAL | ESTOP, or already MANUAL |
| **Laptop driving** | Tick it, then hold a pad button or the arrow / WASD keys. Release stops the car. Two keys = diagonal (↑+← = forward-left). Throttle slider 1–15 | Pad greyed while the car is DISARMED, in AUTO or ESTOP; the hint under the pad says why |
| **Show advanced** | Status, telemetry once / live, PING, SET_MODE AUTO only / ARM AUTO, copy build commands | — |

> **Laptop driving needs the remote switched off.** The car obeys
> whichever DRIVE arrived last, and the remote sends one several times a
> second, so it overrides the laptop. The hint under the pad warns you
> while the remote is still heard.

### When the car seems stuck

Look at the **state bar** first. It says what to press:

| State bar shows | Why | Do |
|---|---|---|
| `MANUAL` `DISARMED` | Just booted, STOP pressed, WiFi dropped, or an AUTO bypass didn't finish | Press **START** |
| `AUTO` `DISARMED` | AUTO selected but not armed | **Go AUTO** to run it, or **Back to MANUAL** |
| `AUTO` `ARMED` | AUTO is driving round an obstacle; the remote is paused (LED blue) | Wait, or **STOP** / **ESTOP** to abort |
| `ESTOP LATCHED` | ESTOP pressed | Press the car's reset button (or power-cycle it); it boots `MANUAL` `DISARMED` |
| `?` for more than ~5 s | No console lines from the car | Check the car card, hotspot and firewall |

**Single commands without the window** (same Windows terminal; the car
IP is on the car card or in its console):

```powershell
python tools/wifi_tool.py rest-cmd start --host <car-ip>
python tools/wifi_tool.py rest-cmd stop --host <car-ip>
python tools/wifi_tool.py rest-cmd estop --host <car-ip>
python tools/wifi_tool.py rest-cmd set_mode --to auto --host <car-ip>
python tools/wifi_tool.py rest-cmd drive --mode forward --throttle 5 --host <car-ip>
python tools/wifi_tool.py rest-telemetry --host <car-ip> --watch
```

A single `drive` only moves the car for about 0.7 s: the car stops when
no DRIVE arrives for 700 ms.

---

## 7. Hardware check (handoff step 7)

### Session order

1. Start the dashboard with `--log` (section 6).
2. Car on its normal firmware, **wheels off the ground**. Power it and
   wait until the state bar shows `MANUAL` `DISARMED`.
3. Run checks **1** and **11** (they need the remote off).
4. Power the remote. Run checks **2–8** and **10** with the wheels still
   off the ground.
5. Put the car on the floor with an obstacle ahead and run check **9**.
   Repeat it a few times and note how many bypasses complete.
6. After each check, read **Last reply** and the state bar. If something
   fails, tick **key events only**, then **Save...** the console (it
   saves every line, hidden ones too) and note the time.

### Checks

| # | Check | How | Expect | 18 Nov | 19–20 Nov |
|---|---|---|---|---|---|
| 1 | Boots disarmed | Remote off. Power the car. Send a DRIVE with the `rest-cmd drive` one-liner above | State bar `MANUAL` `DISARMED`; wheels don't move; the laptop pad is greyed with "press START" | not done | ✅ |
| 2 | START arms MANUAL | Power the remote (it sends START), or dashboard **START** | Last reply **OK**; state bar `MANUAL` `ARMED`; console `[CONTROL] MANUAL armed by START`; remote LED green | ✅ | ✅ |
| 3 | All 7 DRIVE modes | Tilt the remote: forward, forward-left, forward-right, spin left, spin right, reverse, level = STOP | Each motion matches the tilt | ✅ | ✅ |
| 4 | Throttle | Tilt a little, then more | Speed rises smoothly | not done | ✅ |
| 5 | STOP | **STOP** (or Space) | Last reply **OK**; `DISARMED`; tilting does nothing until START | ✅ | ✅ (also cancels AUTO) |
| 6 | ESTOP | **ESTOP** (or Esc) | Last reply **OK**; `ESTOP LATCHED`; START greyed; remote LED blinks red; only a car reset clears it | ✅ | ✅ (Esc too) |
| 7 | Remote off | Unplug the remote while driving | Car stops within ~0.7 s; the remote card goes grey | not done | ✅ 0.8 s |
| 8 | WiFi drop | Turn the hotspot off while driving | Car stops; remote LED blinks red. When WiFi is back the car is `DISARMED`: START needed | not done | ✅ |
| 9 | AUTO bypass | Drive forward toward an obstacle | State bar `AUTO` `ARMED` (remote LED blue), scan, bypass, then `MANUAL` `ARMED` and the remote drives again. An unfinished bypass ends `MANUAL` `DISARMED` with "AUTO couldn't finish" (by design: press START) | 1 of 5 completed | handover ✅; bypass 1 of 5 completed |
| 10 | SET_MODE | **Go AUTO**, then **Back to MANUAL**. Then advanced: **AUTO only**, then **ARM AUTO** | Each Last reply **OK**; state bar and remote LED follow; motors stop at each switch | AUTO / MANUAL ✅, ARM not tried | ✅ (ARM too) |
| 11 | Laptop driving | Remote **off**. **START**, tick **Laptop driving**, hold each pad button, then the arrow / WASD keys; move the throttle slider | Each direction matches; release stops within 0.7 s; with the car `DISARMED` the pad is greyed and nothing is sent | not done | ✅ after dashboard fixes |

Remote LED: **green** = car reports MANUAL, **blue** = AUTO,
**blinking red** = unknown / no link / ESTOP.

### Known issues (from the 18 and 19–20 Nov sessions)

Note these instead of re-reporting them:

- **Bypass ends "incomplete" after clearing the obstacle:** the final
  heading correction asked for a 0.1° turn, which the motor driver
  rejects (`compass correction command rejected: status=2`). Fixed
  20 Nov (PR #6): the smallest correction step is now 2.0°.
- **Compass limit was too strict:** a bypass is refused if the car comes
  back more than `ROBOT_HEADING_MAX_INITIAL_X10` off its starting
  heading (`Initial error exceeds safe correction envelope`). Normal runs
  on 24 Nov came back 33–36° off (≈15° real drift on the straight
  sections, the rest compass interference), so the limit and the
  correction budget were raised from 35° to 50° (24 Nov). The car still
  straightens to within 5° and stops if a turn does not reduce the error.
- **Straight sections drift:** the right wheel runs slow on short steps
  (e.g. 138/79 encoder counts on a 4 cm step) and the drift direction
  varies by run, so the car can finish pointing straight but off to one
  side of the original line. The compass only corrects the heading, not
  the sideways position. Subsystem 2.
- **Bypass side-step too small:** the car is often still blocked 2–6 cm
  ahead after moving sideways (`forward path blocked`).
- **Car hardware:** the right wheel barely turns in reverse at low
  throttle; the left encoder counts negative going forward.
- **`[IMU] Implausible acceleration; requesting STOP`** on the remote
  after fast hand movements. This is a safety stop; tilt more smoothly.
- **Bypass picks the smallest plan:** on 19 Nov it took a 5.7 cm side-step
  when a 25 cm plan was also valid, then was blocked 6 cm ahead.
- **Right-turn counterturn stalls:** a bypass reached the last step and
  aborted with `return counterturn aborted: encoder inactivity` (the
  weak right wheel again).
- **STOP during AUTO leaves the car `AUTO` `DISARMED`:** the remote's START
  is then refused; only the dashboard's **Back to MANUAL** recovers it.
- **An armed car stays armed when the remote disappears:** it stops (no
  DRIVE), but anything on the hotspot can drive it without START.
- **The car's console loses the packet holding a state change** (e.g.
  `MANUAL armed by START`) about once per change, and prints no status
  line during AUTO. The dashboard works around it (status line, scan
  lines and the remote's report all count).
- **Short DRIVE pauses** (`DRIVE paused: waiting for car MANUAL
  telemetry`) when the WiFi is lossy. Since 20 Nov the remote's request
  timeout is 1 s and its car-mode window 5 s, so a lost packet costs
  about 1 s instead of 3 s. On a slow hotspot (24 Nov) about half the
  requests still timed out; keep the hotspot close to both Picos.

---

## After the tests

1. Record the results in `testing/subsystem1/TEST_LOG.md`: each test run
   (car offline / connected, remote with and without IMU), the commit,
   the hardware check table above, and screenshots. Attach the saved
   console or `pico_live.log` for any failure.
2. Then the team items from the handoff: Andrew to confirm the car
   compass pins (GP16/GP17) and look at the known issues above, Buddy 3
   told barcode telemetry is gone, flag the `buddy2-distance-telemetry`
   conflict, and the PR into `prof-template`.
