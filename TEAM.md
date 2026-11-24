# Team and subsystems

Fill this in at the start of the project and keep it up to date. It is the

single place that says ****who owns what****, so that five people can work in

one firmware image without clashing over pins, priorities, or kernel objects.

A ****subsystem**** is one student's part of the product, with its own folder.

It may contain several tasks and own several peripherals (see section 3).

Rule: ****only the owner edits a subsystem's folders.**** To change another

subsystem, ask its owner or open a pull request for them to review.

## 1. Members and subsystems

| # | Subsystem (what it does) | Student ID | GitHub username | Code | Tests |

|---|---|---|---|---|---|

| 1 | WiFi, REST commands and telemetry (Buddy 1) | 2501129 | zhiyu-l | `app_program/subsystem1/` | `testing/subsystem1/` |

| 2 | Motion control: motor PWM drive, wheel encoders, distance and turn execution (Buddy 2) | 2500648 | ra1dev | `app_program/subsystem2/` | `testing/subsystem2/` |

| 3 | | | | `app_program/subsystem3/` | `testing/subsystem3/` |

| 4 | IMU-based handheld tilt control and car lift/overturn detection (Buddy 4) | 2500372 | andrew086 | `app_program/subsystem4/` | `testing/subsystem4/` |

| 5 | Obstacle detection, width measurement, autonomous bypass, return-to-path and obstacle telemetry (Buddy 5) | 2500507 | aarrcane | `app_program/subsystem5/` | `testing/subsystem5/` |

Shared files (`app_program/app_main.c`, `app_program/app.h`, this file)

are changed only by agreement of the team. The exception is claiming an empty

row in this file (a pin, a peripheral, an interface ID), which anyone may do

(section 2).

## 2. Pins

One owner per pin. Claim a pin here ****before**** you wire or code it.

****Why:**** two subsystems using the same pin is one of the most common and

hardest-to-find mistakes in a team project. The code builds without any

error, but the hardware misbehaves. Each subsystem can pass its own tests

and then fail once they are combined, and two outputs driving the same pin

against each other can damage it. Writing the claim down first means a clash

is spotted when someone edits this table, not hours later on the bench.

****No instructor check needed.**** The team keeps this table itself. You do not

need the instructor, or the rest of the team, to check or approve a claim:

if the row is empty, fill it in and commit. If two people claim the same

pin, they agree between themselves who moves. Only the **reserved** rows are

fixed.

| Pin | Owner | Used for |

|---|---|---|

| GP23, GP24, GP25, GP29 | **reserved** | Pico W radio |

| GP0 | | (taken whenever the team builds with `CRASH_REPORT=1`) |

| GP1 | | (taken whenever the team builds with `CRASH_REPORT=1`) |

| GP2 | Buddy 2 | Left wheel encoder, channel A (rising-edge interrupt) |

| GP3 | Buddy 2 | Left wheel encoder, channel B (direction input only) |

| GP4 | Buddy 2 | Right wheel encoder, channel A (rising-edge interrupt) |

| GP5 | Buddy 2 | Right wheel encoder, channel B (direction input only) |

| GP6 | Buddy 5 | HC-SR04P trigger |

| GP7 | Buddy 5 | HC-SR04P echo |

| GP8 | Buddy 2 | Motor 1 driver input A (PWM) |

| GP9 | Buddy 2 | Motor 1 driver input B (PWM) |

| GP10 | Buddy 2 | Motor 2 driver input A (PWM) |

| GP11 | Buddy 2 | Motor 2 driver input B (PWM) |

| GP12 | | |

| GP13 | | |

| GP14 | | |

| GP15 | Buddy 5 | Servo scan head PWM |

| GP16 | Buddy 4 | Car IMU/compass I2C0 SDA |

| GP17 | Buddy 4 | Car IMU/compass I2C0 SCL |

| GP18 | | |

| GP19 | | |

| GP20 | | |

| GP21 | | |

| GP22 | | |

| GP26 | | (ADC0 capable) |

| GP27 | | (ADC1 capable) |

| GP28 | | (ADC2 capable) |

**Controller Pico #1 pin allocation (separate board):** Buddy 4 uses GP4 (I2C0 SDA) and GP5 (I2C0 SCL) for the handheld accelerometer, and GP28 for the status LED. These pins do not conflict with the car Pico’s GP4/GP5 encoder pins because they are on different boards.

## 3. Peripherals

****Subsystems, tasks and peripherals are three different things:****

| Term | What it is | Example |

|---|---|---|

| ****Subsystem**** | one student's part of the product, one folder | "environment sensing", "motor control", "user interface" |

| ****Task**** | one thread of execution. A subsystem may have ****as many tasks as it needs**** | a sampling task and a filtering task, both in "environment sensing" |

| ****Peripheral**** | one hardware block on the RP2040 | I2C0, UART1, the ADC |

A driver is ****not**** a subsystem. It is code **inside** the subsystem that

needs that hardware: the "environment sensing" subsystem contains the I2C

sensor code, and owns I2C0. Write it as `drv_\<name>.c` / `drv_\<name>.h` in

that subsystem's folder, never under `device/`, and call it only from the

peripheral's owning task. The kernel's own drivers in `device/` (serial,

I2C, ADC) may be used instead; switching one on in `config/config_device.h`

changes shared configuration, so record it in the table below first.

**The rule: each peripheral is driven by exactly one task, its *owning

task*.** That task can be in any subsystem, and one subsystem may own

several peripherals (one owning task each, or one task owning all of them).

Every other task, in the same subsystem or another one, asks the owning task

through a kernel object (section 5) and never touches that peripheral itself.

**Why:** this port runs tasks on both cores at the same time. If two tasks

drive the same I2C or UART block at once, their transfers get mixed up, and

the drivers have no locking to stop it.

| Peripheral | Owner subsystem | Owning task | Pins |

|---|---|---|---|

| UART1 | | | |

| I2C0 | Buddy 4 | Controller: `imu_task` (`REST=client`); car: lift/overturn IMU reads by integrated controller task | Controller GP4/GP5; car GP16/GP17 (separate boards) |

| I2C1 | | | |

| SPI0 | | | |

| SPI1 | | | |

| ADC | | | GP26–GP28 |

| PWM slice 7 | Buddy 5 | integrated controller task | GP15 |

| PWM slices 4 and 5 | Buddy 2 | car drive task `robot_cmd_test_task` (`REMOTE_DRIVE_TEST=1`); `usermain` in the isolated bench build | GP8–GP11 |

| GPIO interrupt, IO_IRQ_BANK0 (IRQ 13) | Buddy 2 | encoder interrupt handler; exclusive on its core; all documented builds use SMP=0, so same-core access holds | GP2, GP4 |

| WiFi radio, TCP/IP, REST | **kernel** | `cyw43_utk_task` (built in) | GP23–25, GP29 |

### WiFi and REST are special

The radio and the network stack belong to the kernel's built-in WiFi service

task, `cyw43_utk_task` (`lib/libwifi/sysdepend/pico_rp2040/`). **No student

task may call `cyw43_...`, lwIP or REST functions, not even from a

"WiFi subsystem".** The calls are not safe from any other task, on either core.

What students **can** do:

- ****Read the connection state**** from any task, which is always safe:

  ```c

  #include "cyw43_utk.h"

  T_CYW43_UTK_STATUS st;

  cyw43_utk_get_status(&st);   /* st.ready, st.link_status, st.ip_addr, ... */

  ```

- ****Send or receive data over the network**** by adding code that *runs

  inside the service task*. The REST server and client are in

  `lib/liblwip/sysdepend/pico_rp2040/rest_utk_server.c` and

  `rest_utk_client.c`; they call subsystem 1's `rest_utk_app_*` hooks,

  which never block (`TMO_POL`). (MQTT was removed on 20 Nov.)

  Because this changes shared library code, **agree it with the team and

  the instructor first**, and record it as an interface in section 5.

  It needs the `NET=lwip REST=server|client` build (README section 4).

## 4. Task priorities

1 is the highest. 1–4 are used by the kernel (USB console 3, WiFi 4). Each subsystem gets its own band by default;

change it only by team agreement. Write down every task you create.

| Subsystem | Priority band | Tasks (name – priority – core) |

|---|---|---|

| 1 | 22 | wifi_task – 22 – any (WiFi; deliberately below every other band so it never delays control; 12–13 unused) |

| 2 | 14–15 | No task of its own. Motion and motor calls run inside the car drive task `robot_cmd_test_task` (priority 20, `REMOTE_DRIVE_TEST=1`, SMP=0); the isolated bench build (default) runs them from `usermain`. Encoder counting runs in the GPIO interrupt handler. |

| 3 | 16–17 | |

| 4 | 18–19 | `imu_task` – priority 19 – controller Pico only (`REST=client`); not created on car Pico |

| 5 | 20–21 | integrated S5 scan/monitor APIs; AUTO navigation runs in the shared controller task |

Core: `TP_PRC1` = core 0, `TP_PRC2` = core 1, or "any".

## 5. Interfaces between subsystems

Every arrow between two subsystems is listed here. The ****provider**** creates

the kernel object and publishes its ID in its own `subsystemN.h`; the ****user**** only

sends to it or waits on it. Agree on the data format before coding.

| ID | From → To | Mechanism | Object ID name | Data / meaning | Agreed by |

|---|---|---|---|---|---|

| IF-01 | any → S1 | function + mutex (owned by S1) | `wifi_telemetry_publish()` → packed `latest` → 19-byte frame from `GET /telemetry` (REST) | `WIFI_TOPIC` + value within its bit range (`WIFI_MAX_*` in `subsystem1.h`, else `E_PAR`); latest value wins; not from ISRs | zhiyu-l |

| IF-02 | S1 → drive task | message buffer (owned by S1) | `mbf_wifi_rx` via `wifi_command_poll()`, polled by `robot_cmd_test_task` | `WIFI_COMMAND`, 4 bytes (id:3, seq:5, arg:16), from binary REST `POST /cmd`; ids STOP, START, PING (answered by S1 itself, never queued), ESTOP, DRIVE, SET_MODE. DRIVE arg = mode bits 0-2 (`WIFI_DRIVE_MODE_*`: STOP, FORWARD, SPIN_LEFT, FORWARD_LEFT, SPIN_RIGHT, FORWARD_RIGHT, REVERSE) + throttle bits 3-6 (0-15), bit 7 = 0, packed with `WIFI_DRIVE_ARG()`; rejected (HTTP 400) for mode 7, bit 7 set, STOP with a throttle, or a moving mode with throttle 0. SET_MODE arg 0 = MANUAL, 1 = AUTO (disarmed), 2 = arm AUTO; anything else rejected. `E_TMOUT` = none | zhiyu-l |

| IF-03 | S1 → drive task | event flag `robot_wifi_fault_flag` (created in `app_main.c`, `REMOTE_DRIVE_TEST=1` car build) | `wifi_attach_fault_flag(flgid)` | S1 sets/clears `WIFI_FAULT_WIFI_LOSS` (bit 15) with link; sets `WIFI_EVT_ESTOP_REQ` (bit 16) on ESTOP before queueing the command, even if the queue is full; `robot_cmd_test_task` waits on bit 16 and clears it (`TWF_BITCLR`) and latches ESTOP; bits 0-15 = system fault word in telemetry. Bit numbers PROVISIONAL | zhiyu-l |

| IF-04 | S5 → shared controller | event flags + S5 public APIs | `s5_stop_events`, `s5_auto_start()`, `s5_auto_cancel()` | obstacle/sensor-fault stop requests, direction/plan result, scanner lifecycle and cancellation; controller stops motors before AUTO handover and closes the scanner before MANUAL handoff | team |

| IF-05 | drive task → S2 | function calls from `robot_cmd_test_task` (the motion-owning task) | `motion_init()`, `motion_execute()`, `motion_update()`, `motion_stop()`, `motion_set_base_speed()`, `motion_reset_encoders()`, `motion_odometer_reset()`, `motion_odometer_update()` | Forward/back 0.1–1000.0 cm, turns 0.1–360.0°; out-of-range or non-finite input returns `MOTION_INVALID_PARAM`; `MOTION_FAULTED` while a fault is latched, `MOTION_BUSY` during a move; `MOTION_OK` means accepted, not completed, so the caller polls `motion_update()` | ra1dev, andrew086 |

| IF-06 | S2 → drive task | function call (value copy), owning task only | `motion_get_feedback()` | Left/right ticks, distance (mm), state, busy, 3-bit fault mask (left encoder, right encoder, motor I/O). Speed fields are always 0 and `speed_valid` is 0 (not implemented). Getters can latch faults and stop motors, so no other task may call them | ra1dev, andrew086 |

| IF-07 | handheld IMU task (S4) ↔ S1, controller Pico only (`REST=client`) | message buffer `mbf_cmd_out` (owned by S1) + function calls | `wifi_command_send()`, `wifi_car_manual_selected()`, `wifi_car_reported_mode()`, `wifi_get_state()` | `imu_task` queues DRIVE / STOP with `wifi_command_send(id, arg)` (same id and arg rules as IF-02; `E_PAR` for a bad arg, `E_TMOUT` when 8 are already waiting; never waits on the network). S1 POSTs them to the car's `/cmd`, 3 tries then dropped. `wifi_car_manual_selected()` is TRUE only while a car telemetry reply less than 5 s old reports MANUAL; the remote sends DRIVE only then. `wifi_car_reported_mode()` feeds the GP28 status LED | zhiyu-l, andrew086 |

Each interface is tested by at least one integration test

(`testing/integration/TEST_LOG.md`).

## 6. Kernel object budget

Limits are set in `config/config.h`. If the team needs more, raise the

limit there. Each owner fills in their own column.

| Object | Limit | S1 | S2 | S3 | S4 | S5 |

|---|---|---|---|---|---|---|

| Task | 32 | 1 | | | 1 | |

| Semaphore | 16 | | | | 0 | |

| Event flag | 16 | | | | 0 | 1 |

| Mailbox | 12 | | | | 0 | |

| Mutex | 12 | 1 | | | 0 | |

| Message buffer | 12 | 2 | | | 0 | |

| Fixed memory pool | 12 | | | | 0 | |

| Variable memory pool | 12 | | | | 0 | |

| Cyclic handler | 12 | | | | 0 | |

| Alarm handler | 12 | | | | 0 | |

(The kernel's USB and WiFi service tasks also use a few of these.)
