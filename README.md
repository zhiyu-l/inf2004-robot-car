# micro T-Kernel 3.0 project for Raspberry Pi Pico W

A starting point for your project: micro T-Kernel 3.0 running on **both cores**
of the Pico W's RP2040, with a USB serial console and the WiFi driver built in.

You need a **Raspberry Pi Pico W**, a USB cable, and a computer running
macOS, Linux, or Windows with **WSL (Ubuntu)**. On Windows, run every
command below inside the WSL Ubuntu terminal.

---

## 1. Set up the Pico C SDK and the compiler

You need two separate things:

| What | Why | Where it comes from |
|---|---|---|
| **Pico C SDK** | USB and WiFi driver source code | `git clone` (step 1.2) |
| **Arm GNU Toolchain** (`arm-none-eabi-gcc`) | the compiler | a separate download (step 1.3) |

> ⚠️ **The SDK does NOT include the compiler.** You must install the compiler
> on its own and put its `bin` folder on your `PATH` (step 1.4).

**1.1 Install the basic tools: git, make and a host C++ compiler**

```sh
# macOS
xcode-select --install

# Linux / WSL (Ubuntu)
sudo apt update && sudo apt install -y git make g++
```

**1.2 Download the Pico C SDK** (any folder works; this guide uses `~/pico`)

```sh
mkdir -p ~/pico && cd ~/pico
git clone --branch 2.2.0 https://github.com/raspberrypi/pico-sdk.git
cd pico-sdk
git submodule update --init lib/tinyusb lib/cyw43-driver
```

The `submodule` line is required: it downloads the USB and WiFi drivers.
(SDK 2.3.0 has also been tested and works.)

**1.3 Install the Arm GNU Toolchain (the compiler)**

- **macOS / Windows (WSL) / Linux:** download from
  <https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads>.
  Pick the **AArch32 bare-metal target (arm-none-eabi)** package for your
  computer. For WSL, choose the **Linux x86_64** `.tar.xz`.
  Extract it, e.g. to `~/tools/arm-gnu-toolchain-<version>/`.
- **Linux / WSL shortcut:** `sudo apt install -y gcc-arm-none-eabi`
  installs it straight onto your PATH. If you use this, skip the PATH line in 1.4.

Find the folder that contains `arm-none-eabi-gcc`. It is the toolchain's
**`bin`** folder, e.g. `~/tools/arm-gnu-toolchain-15.3.rel1/bin`.

**1.4 Tell your shell where the compiler and SDK are**

Add these two lines to the end of `~/.zshrc` (macOS) or `~/.bashrc` (Linux/WSL),
**changing both paths to match your computer**:

```sh
export PATH="$HOME/tools/arm-gnu-toolchain-15.3.rel1/bin:$PATH"   # folder that contains arm-none-eabi-gcc
export PICO_SDK_PATH="$HOME/pico/pico-sdk"                         # the SDK from step 1.2
```

Open a **new** terminal, then check both:

```sh
arm-none-eabi-gcc --version     # must print a version, not "command not found"
ls $PICO_SDK_PATH               # must list the SDK files
```

If `arm-none-eabi-gcc` is "not found", your `PATH` does not point to the
toolchain's `bin` folder. Fix that before going further.

---

## 2. Clone this repo and build the `.uf2` file

**2.1 Clone your project**

```sh
cd ~/pico
git clone <URL-of-this-repo> my-project
cd my-project
```

**2.2 Build**

```sh
cd build_make
make -j8
```

A successful build ends with a line like
`tools/elf2uf2 mtk3pico_smp1_usb_cdc_wifi.elf mtk3pico_smp1_usb_cdc_wifi.uf2`.
Your firmware is **`build_make/mtk3pico_smp1_usb_cdc_wifi.uf2`**.

If `make` stops with an error, it tells you which one is wrong:
`arm-none-eabi-gcc not found` means fix `PATH`, and
`PICO_SDK_PATH is not set` means fix `PICO_SDK_PATH` (step 1.4).

To build a single-core, UART-only or test version, see section 3.

**2.3 Flash it onto the Pico W**

1. Hold the **BOOTSEL** button and plug the Pico W into USB, then release.
   A drive called **RPI-RP2** appears.
2. Copy the `.uf2` file onto that drive. On WSL, run `explorer.exe .` in
   `build_make` to open the folder in Windows. The Pico reboots by itself.

**2.4 See the output**

Open the Pico's USB serial port at 115200 baud:

```sh
screen /dev/tty.usbmodem* 115200      # macOS   (quit: Ctrl-A then K)
screen /dev/ttyACM0 115200            # Linux
```

On Windows, use PuTTY or the VS Code *Serial Monitor* on the new COM port.
You should see the task reports. With `WIFI=cyw43` the console also shows
subsystem 1's WiFi link state as it joins the network (section 4).

**2.5 Write your own code**

Your code lives in **`app_program/`**. Every `.c` file there, and in its
subfolders, is compiled automatically.

- **`app_main.c` → `usermain()` is where the program starts.** It first calls
  every subsystem's `subsystemN_init()` (create kernel objects), then every
  `subsystemN_start()` (start tasks). Read its comments first.
- **One folder per student:** `app_program/subsystem1/` … `subsystem5/`.
  Subsystems 1–4 hold working examples, while Subsystem 5 implements the
  ultrasonic obstacle detector and supervised bypass flow. Buddy 5 detects
  close and off-axis obstacles, performs a calibrated dense sweep, estimates
  sampled obstacle width and visible edges, selects a bounded positioning
  plan, verifies clearance with stopped scans, and returns to the path only
  after forward clearance is confirmed. Hardware-dependent behavior is
  documented in `testing/subsystem5/TEST_LOG.md`.
- `subsystemN.h` is that subsystem's public interface: the object IDs and
  data formats the other subsystems may use.
- `app.h` holds the definitions shared by the whole team.
- **Drivers go in your subsystem folder too**, as a `drv_<name>.c` /
  `drv_<name>.h` pair, e.g. `subsystem2/drv_ultrasonic.c`. They are compiled
  automatically. Do not add drivers under `device/`: that folder holds the
  kernel's own serial, I2C and ADC drivers, and adding to it means editing
  kernel and makefile files shared by the whole team.

**Working as a team:** record owners, pins, priorities and the interfaces
between subsystems in **`TEAM.md`**, and record every test in **`testing/`**
(see `testing/README.md`). `make TEST=1` builds a test image that runs all
the subsystem tests at power-up. Short videos of tests and demos are shared
as unlisted YouTube links, listed in **`videos/`**.

Pins: use **GP0–GP22 and GP26–GP28**. GP0/GP1 are free unless your team
builds with `CRASH_REPORT=1` (section 3), which needs them. Never use
GP23/GP24/GP25/GP29: they are wired to the Pico W radio. The Pico W's
on-board LED is also on the radio, so use an external LED instead.

After editing, run `make -j8` again in `build_make` and copy the new `.uf2`.

---

## 3. Build options: `SMP`, `CONSOLE`, `WIFI`, `TEST`, `CRASH_REPORT`, `REMOTE_DRIVE_TEST`

`make` on its own uses the defaults. To build differently, put options
after `make`. They can be combined in any order:

```sh
make -j8                          # defaults: SMP=1 CONSOLE=usb_cdc WIFI=cyw43 TEST=0 CRASH_REPORT=0
make SMP=0 -j8                    # single-core build
make CONSOLE=uart WIFI=none -j8   # no USB console, radio off (no Pico SDK needed)
make TEST=1 -j8                   # firmware with the subsystem self-tests
make CRASH_REPORT=1 -j8           # also see crash reports, on GP0/GP1 (uses those pins)
```

To set several options at once, list them all, separated by spaces. For
example, to track down a crash in the test build while running on one core only:

```sh
make SMP=0 TEST=1 CRASH_REPORT=1 -j8
#  -> build_make/mtk3pico_smp0_usb_cdc_wifi_crash_test.uf2
```

Any option you leave out keeps its default (here `CONSOLE=usb_cdc` and
`WIFI=cyw43`). Options are not remembered: give them on every `make`, as
the next plain `make` goes back to the defaults.

| Option | Values (**default**) | What it does | Image name | C macro your code can test |
|---|---|---|---|---|
| `SMP` | `0`, **`1`** | `1` runs the kernel on both RP2040 cores; `0` uses core 0 only | `smp1` / `smp0` | `TK_SUPPORT_SMP` (1 or 0) |
| `CONSOLE` | **`usb_cdc`**, `uart` | where `tm_printf` output goes. `usb_cdc` = USB cable; `uart` = UART0 only (GP0 TX / GP1 RX, needs a USB-serial adapter) | `_usb_cdc` / `_uart` | `TM_CONSOLE_USB_CDC` |
| `WIFI` | **`cyw43`**, `none` | `cyw43` powers up the Pico W radio and its driver task; `none` leaves the radio off | `_wifi` / *(nothing)* | `TM_WIFI_CYW43` |
| `TEST` | **`0`**, `1` | `1` compiles every `subsystemN_test.c` and runs the tests at power-up | `_test` / *(nothing)* | `APP_TEST` (1 or 0) |
| `REMOTE_DRIVE_TEST` | **`0`**, `1` | `1` builds the car's drive task (MANUAL/AUTO ownership, remote DRIVE commands, AUTO obstacle bypass). Needs `WIFI_ONLY=0` and `REST=server`; the build stops with an error otherwise | `_remote_drive` / *(nothing)* | `APP_REMOTE_DRIVE_TEST` (1 or 0) |
| `CRASH_REPORT` | **`0`**, `1` | `1` also copies the console to UART0 on **GP0 (TX) / GP1 (RX)**, 115200 baud, so you can see the last messages and the kernel's crash report (see below). **Uses GP0/GP1.** `CONSOLE=uart` always does this. | `_crash` / *(nothing)* | `TM_CONSOLE_UART` (1 or 0) |

**Why `CRASH_REPORT` exists.** USB output is not sent the moment you call
`tm_printf`: it waits in a buffer until the kernel's USB task sends it. If the
program crashes, no task runs again, so the last messages and the kernel's
crash report never reach your USB terminal. The terminal just goes quiet.
UART output *is* sent at once, even inside the crash handler. So when you
need to know why the Pico crashed or froze, build with `CRASH_REPORT=1`,
connect a USB-serial adapter (adapter RX → GP0, adapter GND → GND), and read
it at 115200 baud. Normal `tm_printf` output on USB works the same with
either setting. If a subsystem has claimed GP0/GP1 in `TEAM.md`, unplug that
hardware before using `CRASH_REPORT=1`.

The options are part of the image name, e.g.
`mtk3pico_smp1_usb_cdc_wifi_test.uf2`, so you can always tell which build
you are flashing. Switching options needs no `make clean`: the makefile
notices and recompiles everything.

Using an option in C code:

```c
#if TK_SUPPORT_SMP
    ctsk.tskatr |= TA_ASSPRC;   /* core affinity only exists on the dual-core build */
#endif

#if APP_TEST
    /* code that only exists in the test build */
#endif
```

### Where the options live in the makefile

All five are handled in **`build_make/pico_rp2040.mk`**. To find each piece, search the file for the
names in the left column (e.g. `grep -n "TEST" build_make/pico_rp2040.mk`).
Each option goes through the same steps:

| Step | What to look for | Example for `TEST` |
|---|---|---|
| 1. Default value | `NAME ?= value` near the top of the file | `TEST ?= 0` |
| 2. Allowed values | an `$(error Unknown ...)` check just below it | `$(error Unknown TEST '$(TEST)'; use 0 or 1)` |
| 3. Image-name suffix | `NAME_SUFFIX :=` and the `EXE_FILE :=` line | `TEST_SUFFIX := _test` |
| 4. C macro for the code | a `CFLAGS += -D...` line | `CFLAGS += -DAPP_TEST=$(TEST)` |
| 5. Rebuild on change | the `PROFILE_ID :=` line | `...-test$(TEST)` |
| 6. Extra source files (`CONSOLE`, `WIFI` only) | an `ifeq ($(CONSOLE),usb_cdc)` or `ifeq ($(WIFI),cyw43)` block that adds the USB/radio files and SDK include paths | — |

- **Changing a default:** edit the `?=` line from step 1, e.g.
  `CONSOLE ?= uart`. Every `make` without that option then uses the new value.
- **Adding your own option** (say `DEBUG=1` to turn on extra prints): copy
  how `TEST` is done. Add steps 1 to 5 next to the `TEST` lines, then
  use `#if APP_DEBUG` in your code. **Step 5 matters:** without it, switching
  the option can quietly link files that were compiled with the old setting.
- **Kernel settings** such as the maximum number of tasks, semaphores or
  mailboxes are not make options. They are in `config/config.h` (`CNF_MAX_...`).

The makefile also has `NET=lwip`, `REST` and `WIFI_ONLY` (TCP/IP and REST
over WiFi). They need the SDK's `lib/lwip` submodule and a
`config/wifi_secrets.h` (copy `config/wifi_secrets.example.h`). With
`NET=lwip`, `NETLOG` defaults to `1`. Section 4 gives the commands this
project uses.

---

## 4. Robot car: official builds and remote control

The project uses two Pico Ws that talk over REST (MQTT support was
removed on 20 Nov; `MQTT=1` now stops the build with an error): a
handheld **controller** (tilt remote) and the **car**. The car broadcasts a
UDP beacon, so the controller finds it without a fixed IP.

```sh
cd build_make

# Controller (handheld, REST client, WiFi + IMU only)
make -j8 WIFI=cyw43 NET=lwip REST=client WIFI_ONLY=1 REMOTE_DRIVE_TEST=0 TEST=0 SMP=0 PICO_SDK_PATH=...
#  -> mtk3pico_smp0_usb_cdc_wifi_lwip_rest_client_wifionly.uf2

# Car (REST server, all subsystems + drive task)
make -j8 WIFI=cyw43 NET=lwip REST=server WIFI_ONLY=0 REMOTE_DRIVE_TEST=1 TEST=0 SMP=0 PICO_SDK_PATH=...
#  -> mtk3pico_smp0_usb_cdc_wifi_lwip_rest_server_remote_drive.uf2
```

Add `TEST=1` to either command for the self-test image (`_test` suffix).

**Commands** (`POST /cmd`, format in `app_program/subsystem1/subsystem1.h`):

| Command | Effect on the car |
|---|---|
| `START` | Arms MANUAL (only while MANUAL owns the car, the link is up and there is no fault) |
| `STOP` | Stops the motors and disarms. Send `START` again to drive |
| `ESTOP` | Stops the motors and **latches**: no owner can drive until the car is reset |
| `DRIVE` | MANUAL movement: mode (STOP, FORWARD, SPIN_LEFT, FORWARD_LEFT, SPIN_RIGHT, FORWARD_RIGHT, REVERSE) + throttle 1–15 (STOP uses throttle 0). The car stops if no DRIVE arrives for 700 ms |
| `SET_MODE` | arg `0` = MANUAL, `1` = AUTO (disarmed), `2` = arm AUTO (only while AUTO owns the stopped car). Every switch stops the motors first |

**Boot and handover.** The car boots with MANUAL as owner but **disarmed**:
it ignores `DRIVE` until `START`. The telemetry `STATE` field reports the
owner (0 unknown, 1 MANUAL, 2 AUTO); the controller only sends `DRIVE`
while a telemetry reply less than 5 s old says MANUAL, and its WS2812 LED
on GP28 shows green (MANUAL), blue (AUTO) or blinking red (unknown/no link).
While driving forward in MANUAL, the ultrasonic sensor (subsystem 5) keeps
monitoring the path. On an obstacle, AUTO takes over, scans, bypasses it
using the compass, then hands the car back to MANUAL. On the car Pico,
subsystem 5 uses GP6 for the HC-SR04P trigger, GP7 for echo, and GP15 for
scan-servo PWM. It uses a strict stop threshold below 20 cm and a shared
30 cm profile-near threshold for flank and side classification.
**Car REST server** (port 8080). WiFi is subsystem 1 (Buddy 1); the
formats are in `app_program/subsystem1/subsystem1.h`.

| Request | Reply |
|---|---|
| `POST /cmd` | 1 byte (id bits 0-2, seq bits 3-7) + optional signed 16-bit arg, little-endian. `204` = queued for the drive task (not yet acted on), `200` + telemetry frame for `PING`, `400` for a bad id, length or argument |
| `GET /telemetry` | 19-byte binary frame: seq, link state, a "present" bit per field, then owner `STATE`, session / move / bypass distance (mm), obstacle range at detection and live (0.1 cm), obstacle width and edges, bypass phase, side, offset and result, compass heading error, and the 16-bit fault word |
| `GET /` | one-line text status |

The controller sends each command up to 3 times (1 s timeout each), then
drops it, and reports the car unreachable after 4 failed requests in a row.

**Laptop tools** (Python 3, standard library; laptop on the same hotspot):

```sh
python tools/pico_dashboard.py                                   # both Picos' consoles, car state, START/STOP/ESTOP/AUTO buttons, keyboard driving
python tools/wifi_tool.py rest-telemetry --host <car-ip> --watch # decode telemetry once a second
python tools/wifi_tool.py rest-cmd drive --mode forward --throttle 8 --host <car-ip>
python tools/wifi_tool.py selftest                               # check the decoder matches the frame layout
```

`tools/wifi_tool.py` decodes the frame with the same bit layout as
`subsystem1.h`: if you change a `WIFI_BITS_*` value, change `FRAME_FIELDS`
in the tool too and reflash **both** Picos (the controller checks the frame
length).

**IMU pins** (`app_program/subsystem4/robot_imu_pinmap.h`): controller accelerometer
on **GP4 (SDA) / GP5 (SCL), I2C0**; car compass on GP16 / GP17, I2C0.

---

*micro T-Kernel 3.0 © Ken Sakamura / TRON Forum, distributed under the
T-License 2.2. This dual-core RP2040 port is derived from the official
μT-Kernel 3.0 BSP (`tron-forum/mtk3_bsp`, branch `pico_rp2040`).*
