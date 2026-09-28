# INF2004 Autonomous Robotic Car Challenge

Embedded systems team project: five subsystems, one integrated robot.

## Project Overview

This project involves the design, development, integration, and testing of an autonomous robotic car capable of navigating a predefined course. The robotic car must operate independently using onboard sensors and embedded software, without remote control.

The course consists of:

- A line-following track
- Directional barcodes placed at selected locations
- Speed humps of varying heights
- Static obstacles placed along the track

The robotic car must navigate the course while collecting environmental information and making autonomous decisions based on sensor inputs.

The project emphasises:

- Embedded systems design
- Sensor integration
- Resource-efficient programming
- Real-time decision making
- Autonomous navigation
- Hardware-software co-design

As embedded systems are inherently resource-constrained, teams are expected to design efficient software and make prudent use of processing, memory, communication, and power resources.

Performance assessment considers:

- Navigation accuracy
- Completion time
- Reliability
- Code quality
- Resource efficiency
- System robustness

## Mission Requirements

The robotic car shall:

1. Follow a line track autonomously.
2. Detect and decode barcodes positioned along the track.
3. Execute navigation commands encoded by barcodes: Turn Left, Turn Right, Go Straight, U-Turn.
4. Detect humps encountered along the route.
5. Measure and report the highest hump peak experienced during the run.
6. Detect obstacles located on or near the line.
7. Profile obstacle shape and position using ultrasonic sensing.
8. Navigate around obstacles while avoiding collisions.
9. Reacquire the original line after bypassing an obstacle.
10. Report telemetry data through WiFi communication.

### Expected System Behaviour

**Line Following**
The robot continuously tracks the black line using IR sensors. The algorithm must stay robust against minor lighting changes, slight track imperfections, and speed variations.

**Barcode Navigation**
Barcodes are placed at selected locations along the route. On detecting a barcode, the robot decodes the command and performs the corresponding action (for example, A = Turn Left, B = Turn Right, C = Go Straight, D = U-Turn). Navigation decisions are executed using encoder-based motion control.

**Hump Detection**
The course may contain one or more humps. The robot detects each hump and estimates its height using IMU data.

**Obstacle Detection and Avoidance**
When an obstacle is detected, the robot stops or slows down, profiles the obstacle with the ultrasonic scanning system, determines a safe bypass route, leaves the line temporarily, navigates around the obstacle, reacquires the original line, and resumes normal operation. Deviation from the original route should be minimised.

## Team Structure

Each buddy owns one subsystem, but the final robot is graded as an integrated system. All buddies participate in integration, system testing, debugging, and the final demonstration, and are expected to understand each other's subsystem interfaces.

| Buddy | Name | Subsystem | Primary Hardware |
|---|---|---|---|
| 1 | Zhi Yu | WiFi Communication, Command and Telemetry | WiFi |
| 2 | Jia Ler | Motion Control System | Motors + wheel encoders |
| 3 | Yong Han | Barcode Decoding and IR Line Following | 3x IR sensors |
| 4 | Andrew | IMU-Based Motion and Terrain Monitoring | IMU |
| 5 | Ronald | Adaptive Ultrasonic Scanning and Obstacle Profiling | Ultrasonic sensor + servo |

## Repository Structure

```
inf2004-robot-car/
├── vehicle_controller/
├── wifi_comms/
├── motion_control/
├── line_barcode/
├── imu_terrain/
├── obstacle_scan/
├── common/
├── tests/
├── docs/
└── Makefile
```

### `vehicle_controller/`
Owns mission state and coordination across all subsystems. Pulls in navigation commands, telemetry, and sensor events from each buddy's module and decides overall robot behaviour (following the line, executing a barcode command, handling an obstacle, reporting status). This is the integration point, so changes here should be reviewed by the whole team.

### `wifi_comms/`
WiFi bring-up, MQTT (or the agreed alternative over raw TCP), topic design, telemetry publishing, command subscription, connection recovery, and heartbeat reporting. Includes the communication API that the Vehicle Controller calls to send telemetry and receive commands.

### `motion_control/`
Motor driver and encoder integration, speed and distance estimation, PID speed control, straight-line correction, and encoder-based turning. Exposes the motion-control library other subsystems and the Vehicle Controller call (`moveForward`, `moveBackward`, `turnLeft`, `turnRight`, `stop`).

### `line_barcode/`
IR sensor integration and calibration, line position estimation, the line-following algorithm, junction detection, barcode detection and decoding, and generation of navigation commands from decoded barcodes.

### `imu_terrain/`
IMU integration and calibration, tilt and hump detection, peak hump height measurement, motion classification (stationary, accelerating, turning, climbing/descending a hump, sudden impact), and motion event reporting.

### `obstacle_scan/`
Coarse and fine ultrasonic scanning, obstacle profiling (location, width, clearance), avoidance planning (stop, turn, reverse), and line search and reacquisition after bypassing an obstacle.

### `common/`
Shared code that more than one subsystem depends on: message and struct definitions for inter-task communication, pin and hardware config, shared constants, and the telemetry message schema. Changes here affect everyone, so treat this folder as the team's interface contract and route changes through review rather than editing directly.

### `tests/`
Per-subsystem test harnesses and any integration test scripts. Mirrors the subsystem folders (for example `tests/wifi_comms/`) so each buddy's repeatable tests live next to what they're testing.

### `docs/`
Interface specifications, the telemetry schema, PID tuning notes, terrain analysis notes, and any other write-ups called for in the deliverables (MQTT documentation, motion accuracy evaluation, hump-detection report, and so on).

### `Makefile`
Top-level build entry point using `make` + `arm-none-eabi-gcc`, targeting the `mtk3smp-rp2040` RTOS environment.

## Assessment Considerations

Teams are assessed on: successful completion of mission objectives, navigation accuracy, obstacle avoidance effectiveness, barcode recognition reliability, hump measurement capability, system robustness, software design quality, resource efficiency, team integration quality, and demonstration performance.

Clean subsystem interfaces (see `common/`) let each buddy develop, test, and integrate their component efficiently, so keep interface changes deliberate and reviewed.
