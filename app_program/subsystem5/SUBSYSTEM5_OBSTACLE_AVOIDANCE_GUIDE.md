# Subsystem 5: Obstacle Avoidance Guide

This guide describes the current Subsystem 5 firmware flow for the live demo: sensing an obstacle, measuring its profile, selecting and executing a safe bypass, returning to the original path, and handing control back to MANUAL.

## 1. Hardware and measurement

- HC-SR04P trigger: GP6
- HC-SR04P echo: GP7
- Sensor power: 3V3 and GND
- Scan servo PWM: GP15
- Trigger pulse: 10 us
- Distance conversion: `distance_cm = echo_time_us / 58`
- Valid sensor range: 2.0 to 400.0 cm
- Timeout or invalid echo: invalid reading
- Over-range reading: clamped to 400.0 cm and treated as a valid clear reading

**Implemented in:** [`drv_ultrasonic.c`](./drv_ultrasonic.c), [`drv_ultrasonic_pio.c`](./drv_ultrasonic_pio.c), and [`drv_servo.c`](./drv_servo.c).

    distance_cm_x10 = (uint16_t)((elapsed_us * 10U) / 58U);
    if (elapsed_us >= S5_TIMEOUT_US)
        return S5_ULTRASONIC_TIMEOUT;

The PIO driver handles the GP6 trigger and GP7 echo timing. The servo driver owns the GP15 PWM output.

At each servo position, invalid readings are discarded. The remaining readings are sorted and the representative value uses index `(valid_count - 1) / 2`. Three valid readings therefore use the normal median. Two valid readings deliberately use the nearer value. A position is invalid if it does not meet its minimum valid-reading count.

For side and coarse scans, the controller can finish after two valid readings when they agree within 2 cm and have the same classifications for both thresholds. Otherwise it takes the full configured sample count.

**Implemented in:** [`subsystem5.c`](./subsystem5.c).

    if (sample_count < min_valid_samples)
        return S5_ULTRASONIC_INVALID;

    /* samples are sorted from nearest to farthest first */
    reading->distance_cm_x10 =
        samples[(sample_count - 1U) / 2U].distance_cm_x10;
    reading->valid = 1U;

The early-completion check compares both classifications before accepting two readings:

    same_stop_class = (first < S5_DETECT_DISTANCE_X10) ==
                      (second < S5_DETECT_DISTANCE_X10);
    same_profile_class = (first < S5_RANGE_CLASS_CUTOFF_CM_X10) ==
                         (second < S5_RANGE_CLASS_CUTOFF_CM_X10);

The thresholds have different purposes:

- **20 cm:** strict immediate obstacle-stop threshold; a value below 20 cm is detected. Exactly 20.0 cm is not detected by this strict comparison.
- **30 cm:** profile-near threshold for flank detection and obstacle profiling. Coarse side preference also uses a 30 cm minimum; the strict forward stop threshold remains 20 cm.

## 2. Overall flow

1. MANUAL forward driving starts the Subsystem 5 forward monitor.
2. The monitor detects and confirms an obstacle.
3. The controller stops the motors and acknowledges the stop.
4. Ownership changes from MANUAL to AUTO only after the motors are stopped.
5. Subsystem 5 scans the obstacle and measures its near run and width.
6. The planner chooses a bypass side, turn angle, lateral offset, and advance distance.
7. AUTO executes the initial turn, offset advance, and counter-turn.
8. The robot moves beside the obstacle in bounded steps while rescanning.
9. The robot verifies that its vehicle length has passed and that the path is clear.
10. AUTO returns to the original path and restores heading.
11. The scanner closes, motors stop, and ownership returns to MANUAL after a clean run.

## 3. Forward detection and stopping

Normal forward monitoring uses three pings, requires at least two valid readings, and spaces pings by 60 ms. The approach speed is 3 cm/s. At a forward distance of 45 cm or less, the controller uses a 2 cm/s crawl speed to reduce stopping latency before the 20 cm threshold.

When the centre reading is at least 20 cm, six off-axis flank probes are also used. A flank probe requests a stop when at least two samples are below 30 cm. This catches an obstacle that is not centred even if the centre probe is clear.

After a stop request, a fresh stopped scan is required before route planning. This prevents stale forward data from being used.

**Implemented in:** [`subsystem5.c`](./subsystem5.c).

    #define S5_FORWARD_SAMPLE_COUNT        (3U)
    #define S5_FORWARD_MIN_VALID_SAMPLES   (2U)
    #define S5_APPROACH_SIDE_PROBE_COUNT  (6U)
    #define S5_APPROACH_SIDE_TRIGGER_DISTANCE_CM_X10 \
        (S5_PROFILE_NEAR_DISTANCE_X10)

The strict 20 cm value is `S5_DETECT_DISTANCE_X10` in [`obstacle_scan.h`](./obstacle_scan.h).
The shared 30 cm value is `S5_PROFILE_NEAR_DISTANCE_X10` in the same header;
the forward flank probe and coarse side classifier use local names that point
to this common constant.

## 4. Obstacle scan and width measurement

The dense stopped sweep uses 53 servo positions from 900 us to 2200 us in 25 us steps. The approximate calibration is:

- 900 us = -60 degrees
- 1600 us = 0 degrees
- 2200 us = +50 degrees

Coarse positions 1400, 1600, and 1800 us use three pings, at least two valid readings, 60 ms ping gaps, and 105 ms servo settling. Edge refinement uses five pings, at least three valid readings, 70 ms gaps, and 225 ms settling. Normal stopped planning positions use five pings, at least three valid readings, 70 ms gaps, and 300 ms settling.

A dense position is profile-near when at least 80% of its valid pings are below 30 cm. The obstacle is the contiguous near run around the nearest near sample. Planning requires at least three consecutive calibrated near positions. An edge is positively confirmed only when the adjacent position is positively far.

For each measured point:

`lateral_cm = distance_cm * sin(angle)`

The measured obstacle width is:

`width_cm = abs(right_edge_lateral - left_edge_lateral)`

This is a scan-derived width estimate. It is not a fixed obstacle-width assumption and does not describe hidden depth behind the measured surface.

**Implemented in:** [`obstacle_scan.c`](./obstacle_scan.c).

    lateral = ((int32_t)sample->distance_cm_x10 * sin_q1000) / 1000;
    if (sample->angle_deg_x10 < 0) lateral = -lateral;

The same file expands the contiguous near run around the nearest near sample and uses the calibrated edge positions to produce the width.

## 5. Bypass-side selection

A coarse side preference is produced when the better side is at least 30 cm and at least 20 cm farther than the alternative. For the dense sweep, a far run requires at least three positions and must exceed the competing run by at least three positions. If neither side has a safe plan, the result is `SAFE_STOP`.

The planner also records edge confidence. Low confidence or a side near run of one position or fewer causes smaller clearance steps later.

**Implemented in:** [`obstacle_scan.c`](./obstacle_scan.c).

    #define S5_COARSE_DIRECTION_MIN_FAR_RANGE_CM_X10 \
        (S5_PROFILE_NEAR_DISTANCE_X10)
    #define S5_COARSE_DIRECTION_MIN_ADVANTAGE_CM_X10 (200U)
    #define S5_SCAN_DIRECTION_MIN_FAR_RUN            (3U)
    #define S5_SCAN_DIRECTION_MIN_ADVANTAGE          (3U)

## 6. Dynamic initial turn calculation

The initial turn is calculated from the measured obstacle geometry; it is not a fixed 45-degree command.

The planner tests candidate angles from 1 to 65 degrees in 1-degree increments. For each candidate:

1. Calculate the robot footprint corner radius:

   `corner_radius = ceil(sqrt(robot_width^2 + robot_length^2) / 2)`

2. Add the side margin to obtain the sweep radius.
3. Convert every measured near point to forward and lateral coordinates and include the 10 cm sensor-forward offset.
4. Calculate the cross-track distance at candidate angle `A`:

   `cross_track = forward*sin(A) + side_sign*lateral*cos(A)`

5. Find the smallest cross-track value over all near points.
6. Accept the first angle whose minimum cross-track is at least the required clearance.

Current geometry values are robot width 12.5 cm, robot length 17.5 cm, and side margin 7 cm. The required clearance is:

`required_clearance = (12.5 / 2) + 7 = 13.3 cm`

The integrated motion executor rejects a turn command above 36 degrees, so a geometry plan requiring a larger executed turn is rejected as unsafe.

**Implemented in:** [`obstacle_scan.c`](./obstacle_scan.c).

    for (angle_deg_x10 = 10U;
         angle_deg_x10 <= max_turn_angle_deg_x10;
         angle_deg_x10 = (uint16_t)(angle_deg_x10 + 10U)) {
        /* minimum_cross_track_cm_x10 is calculated over all near samples */
        if (minimum_cross_track_cm_x10 >= required_clearance_cm_x10) {
            *turn_angle_deg_x10 = angle_deg_x10;
            return S5_PROFILE_OK;
        }
    }

## 7. Dynamic offset distance

The target lateral position is based on the measured near edge:

- Left bypass: `target_lateral = rightmost_near_lateral + 13.3 cm`
- Right bypass: `target_lateral = leftmost_near_lateral - 13.3 cm`

The planner also keeps a longitudinal gap. Desired front gap is 30 cm and the staging gap is 45 cm:

`longitudinal_gap = 45 - 30 = 15 cm`

For turn angle `A`:

`lateral_distance = target_lateral / sin(A)`

`advance_distance = max(lateral_distance, longitudinal_gap / cos(A))`

The lookup-table trigonometry rounds the angle upward to the next 5-degree entry. The planned advance is capped at 45 cm. After the actual encoder turn, the distance is recalculated; an adjusted distance above 50 cm is rejected.

**Implemented in:** [`obstacle_scan.c`](./obstacle_scan.c).

    target_lateral = direction == S5_DIRECTION_LEFT
        ? max_near_lateral + required_lateral_cm_x10
        : min_near_lateral - required_lateral_cm_x10;
    longitudinal_cm_x10 = staging_front_gap_cm_x10 - desired_front_gap_cm_x10;
    i = (uint8_t)((turn_angle_deg_x10 + 49U) / 50U);
    cos_q1000 = s5_cos_deg_q1000[i].q1000;
    sin_q1000 = s5_sin_deg_q1000[i].q1000;
    advance_cm_x10 = ((uint32_t)target_lateral * 1000U + sin_q1000 - 1U) /
                     sin_q1000;

## 8. Offset manoeuvre

1. Turn by the planned angle using encoder-controlled wheel motion.
2. Measure the actual angle from encoder movement.
3. Recalculate the advance distance using the actual angle.
4. Drive the adjusted distance.
5. Counter-turn by the planned angle so the robot becomes parallel to the original path.
6. If the left/right turn estimates differ by at least 0.5 degrees, apply a balance correction capped at 15 degrees.

The wheel model uses an 11 cm half-track, 7.4 cm wheel diameter, and 630 encoder counts per revolution. These values convert requested turns and distances into encoder targets.

**Implemented in:** [`app_main.c`](../app_main.c), in `bench_execute_offset_stage()`.

    status = bench_execute_bounded_command(initial_turn,
                                           turn_angle_deg_x10,
                                           "offset turn", true);
    measured_initial_turn_deg_x10 =
        bench_measured_turn_angle_deg_x10(&initial_turn_feedback, direction);
    bench_adjust_forward_for_measured_turn(plan,
                                           measured_initial_turn_deg_x10,
                                           &adjusted_plan, "offset");
    status = bench_execute_bounded_command(CMD_FORWARD,
                                           adjusted_plan.advance_distance_cm_x10,
                                           "offset forward", true);
    status = bench_execute_bounded_command(return_turn,
                                           plan->straighten_angle_deg_x10,
                                           "offset counterturn", true);

The return stage uses the same bounded-motion pattern with the opposite turn direction.

## 9. Clearance beside the obstacle

The robot advances and rescans while the obstacle side is present. The normal clearance step is 4 cm. It becomes a 2 cm half-step when edge confidence is low or the side near run is one position or fewer.

Clearance side scans use three pings, require at least two valid readings, settle for 150 ms, and allow up to two retries. Forward clearance scans use three pings, require at least two valid readings, and settle for 200 ms. Edge confirmation uses five pings, at least three valid readings, and 200 ms settling.

The physical side checked depends on the bypass direction:

- Left bypass checks the physical right side first.
- Right bypass checks the physical left side first.

A side that was present must be absent in two consecutive stopped clear scans before it is declared gone.

**Implemented in:** [`app_main.c`](../app_main.c) and [`subsystem5.c`](./subsystem5.c).

    #define BENCH_CLEARANCE_STEP_CM_X10           (40U)
    #define BENCH_CLEARANCE_INITIAL_VERIFY_CM_X10 (240U)
    #define BENCH_CLEARANCE_MAX_CM_X10            (1000U)
    #define BENCH_CLEARANCE_REQUIRED_CLEAR_SCANS  (2U)

## 10. Vehicle-length and safety verification

Before the vehicle length has been verified, the controller uses endpoint-first side scans. If the side is unobserved, it requires two initial confirmations. It may then take at most two safety steps, each 4 cm, with one confirmation after each step. The initial vehicle-length verification advance is limited to 24 cm.

After vehicle length is verified, the controller uses forward-only clearance scans. Two consecutive clear forward scans are required before starting the return manoeuvre. Total clearance travel is limited to 100 cm. If the required clear evidence is not obtained within that limit, the robot remains stopped.

## 11. Return to the original path

The return mirrors the offset:

1. Turn in the opposite direction by the stored plan angle.
2. Measure the actual return angle using encoders.
3. Recalculate the distance from the stored lateral offset and measured angle.
4. Reject an adjusted distance above 50 cm.
5. Drive the calculated distance.
6. Apply the final counter-turn to become parallel to the original heading.
7. Apply encoder balance correction when the turn mismatch is at least 0.5 degrees.

Heading restoration uses fresh compass samples after encoder-controlled turns. The heading tolerance is 5 degrees. The first correction probe is 3 degrees, normal corrections are 5 degrees, corrections below 2 degrees are not executed, at most 10 corrections are allowed, and the total correction budget is 35 degrees. Invalid compass data cancels the bypass and leaves the robot stopped.

**Implemented in:** [`app_main.c`](../app_main.c).

    #define ROBOT_HEADING_TOLERANCE_X10      (50)  /* 5 degrees */
    #define ROBOT_HEADING_STEP_X10           (50)  /* 5 degrees */
    #define ROBOT_HEADING_MIN_STEP_X10       (20)  /* 2 degrees */
    #define ROBOT_HEADING_MAX_TOTAL_TURN_X10 (350) /* 35 degrees */

## 12. AUTO/MANUAL ownership and faults

Only one controller owner may command the motors at a time. During a handover, the current owner is disarmed and motor commands are denied until the motors have stopped and the state-machine transition completes.

During MANUAL forward driving, Subsystem 5 monitors for an obstacle. A confirmed obstacle stops MANUAL and transfers ownership to AUTO. AUTO performs one bounded bypass run, including scan, clearance, return, heading restoration, and scanner shutdown.

AUTO is cancelled by STOP, ESTOP, a pending control command, Wi-Fi loss, a sensor fault, an encoder stall, a motor-stop failure, or the 240-second AUTO run limit. A wheel encoder with no progress for 750 ms causes both motors to stop and the controller to disarm.

**Implemented in:** [`app_main.c`](../app_main.c).

    #define BENCH_ENCODER_TIMEOUT_MS (750U)

The motion command reports a fault when encoder progress is not observed within this limit, and the controller then stops both motors.

After a clean return, the scanner is closed, the motors are stopped, and ownership is handed back to MANUAL only when there is no fault or pending safety command. If the bypass or handover is incomplete, the robot remains stopped and disarmed. The same obstacle is not automatically started again as a second AUTO approach.

**Implemented in:** [`robot_mode_sm.h`](../control/robot_mode_sm.h) and [`app_main.c`](../app_main.c).

    er = motor_stop_all();
    if (er != E_OK || !robot_mode_request(&control, ROBOT_OWNER_AUTO) ||
        !robot_mode_switch_completed(&control) ||
        !robot_mode_arm_auto(&control)) {
        motor_fault = 1U;
        robot_mode_disarm(&control);
    }

The successful return path uses `robot_mode_request(...ROBOT_OWNER_MANUAL)`, `robot_mode_switch_completed()`, and `robot_mode_arm_manual()` after the AUTO run has stopped.

## 13. Telemetry

When the REST telemetry build is enabled, the system reports obstacle distance, bypass side, measured width, turn/offset information, clearance progress, edge confidence, state, and final bypass result. The integrated controller updates obstacle/bypass telemetry at 250 ms intervals and publishes the final result and distance when the run ends.

Telemetry states include `IDLE`, `STOPPED`, `OFFSET`, `SIDE_PRESENT`, `SIDE_UNOBSERVED`, `VERIFYING`, `RETURNING`, and `CLEARANCE_CLEAR`. Telemetry loss does not disable local safety handling.

**Implemented in:** [`app_main.c`](../app_main.c), with Subsystem 5 state and event definitions in [`subsystem5.h`](./subsystem5.h).

    #define ROBOT_TELEMETRY_PERIOD_MS (250U)
    (void)wifi_telemetry_publish(WIFI_TOPIC_BYPASS_RESULT, (INT)result);

## 14. Demo explanations

- **How is distance measured?** Echo time is divided by 58 to obtain centimetres. Repeated valid readings are filtered before decisions.
- **How is width measured?** The sweep finds the contiguous profile-near run. Its calibrated edge positions are converted with `distance * sin(angle)` and the lateral separation is reported as width.
- **Is the initial turn fixed?** No. Candidate angles from 1 to 65 degrees are tested against every measured near point and the 13.3 cm clearance requirement.
- **Why are 20 cm and 30 cm different?** Below 20 cm is the strict immediate stop decision. Below 30 cm is used for flank/profile classification; coarse side preference also requires a 30 cm far reading.
- **How is offset distance calculated?** The measured edge is moved outside by 13.3 cm, then the required travel is derived from the lateral and 15 cm longitudinal components.
- **Why is there a counter-turn?** The first turn moves around the obstacle. The counter-turn makes the robot parallel to the original path before it travels alongside the obstacle.
- **How does it know it is clear?** It uses repeated side and forward scans, two clear confirmations, and extra safety steps before vehicle length is verified.
- **How does AUTO/MANUAL change?** MANUAL forward driving starts monitoring. A confirmed obstacle stops the motors before AUTO takes ownership. After a clean bypass and return, ownership goes back to MANUAL; a fault leaves the robot stopped and disarmed.

## 15. Important distinction

The live firmware planner dynamically calculates turn angle, lateral offset, advance distance, obstacle width, and return distance from measured geometry. Historical host simulations displayed fixed example values such as 45 degrees or 35 cm; those examples are not the current route-planning algorithm. The current profile cutoff is 30 cm.
