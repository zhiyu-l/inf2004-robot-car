/*
 * Buddy 2 motion bench with Buddy 1 telemetry and Buddy 5 stop requests.
 * Build the car with SMP=0, WIFI_ONLY=0, NET=lwip and REST=server.
 * WIFI_ONLY=1 retains Buddy 1's standalone communication image.
 * The bench performs its configured forward approach, then may run one
 * scan-derived offset stage followed by bounded scan-and-advance clearance.
 *
 * Run only in a clear, supervised test area with an easy way to cut power.
 *
 * Console output follows the selected build profile:
 * CONSOLE=uart uses UART0, not USB CDC.
 */
#include "app.h"
#include "subsystem2/motor.h"
#include "subsystem2/encoder.h"
#include "subsystem2/motion_control.h"
#include "subsystem1/subsystem1.h"
#include "subsystem5/subsystem5.h"
#include "subsystem5/obstacle_scan.h"
#include "bench_config.h"
#include "control/robot_mode_sm.h"
#include "manual/robot_manual_steer_ramp.h"
#include <sys/machine.h>
#include <bsp/libbsp.h> 
#include "subsystem4/imu.h"
#include "subsystem4/drv_imu.h"
#include "overturn/robot_lift_overturn.h"

#define BENCH_COMMAND             (CMD_FORWARD)
#define BENCH_COMMAND_VALUE       (60.0f)
#define BENCH_APPROACH_SPEED_CMS  (3.0f)
#define BENCH_APPROACH_CRAWL_SPEED_CMS (2.0f)
#define BENCH_BYPASS_SPEED_CMS    (3.0f)
/* Slow before the 20 cm detection threshold so stop latency cannot carry
 * the car deeply into the obstacle's clearance footprint. */
#define BENCH_APPROACH_BRAKE_DISTANCE_CM_X10 (450U)
#define BENCH_START_DELAY_MS      (3000U)
#define BENCH_TIMEOUT_MS          (30000U)
#define BENCH_ENCODER_TIMEOUT_MS  (750U)
#define BENCH_UPDATE_DELAY_MS     (10U)
#define BENCH_TELEMETRY_PERIOD_MS (100U)
#define BENCH_WIFI_START_GATE_ENABLE (0U)
#define BENCH_OBSTACLE_SEGMENT_TIMEOUT_MS (20000U)
#define BENCH_OBSTACLE_TURN_MAX_DEG_X10 (3600U)
/* Allows bounded encoder-based diagonal correction beyond the 45 cm plan. */
#define BENCH_OBSTACLE_OFFSET_MAX_CM_X10 (500U)
#define BENCH_TURN_TRACK_LEFT_MM (110U)
#define BENCH_TURN_TRACK_RIGHT_MM (110U)
#define BENCH_TURN_PI_SCALED (314159U)
#define BENCH_TURN_PI_SCALE (100000U)
#define BENCH_TURN_CORRECTION_MIN_DEG_X10 (5U)
#define BENCH_TURN_CORRECTION_MAX_DEG_X10 (150U)
#define BENCH_TRIG_Q1000_AT_5DEG_COUNT (19U)
#define BENCH_CLEARANCE_STEP_CM_X10 (40U)
/* About one vehicle length plus margin, aligned to the 4 cm step size. */
#define BENCH_CLEARANCE_INITIAL_VERIFY_CM_X10 (240U)
#define BENCH_CLEARANCE_UNOBSERVED_CONFIRM_SCANS (2U)
#define BENCH_CLEARANCE_UNOBSERVED_POST_STEP_CONFIRM_SCANS (1U)
#define BENCH_CLEARANCE_UNOBSERVED_SAFETY_STEPS (2U)
#ifndef BENCH_CLEARANCE_MAX_CM_X10
/* Bounded cumulative travel after the lateral offset, not an object length. */
#define BENCH_CLEARANCE_MAX_CM_X10 (1000U)
#endif
#define BENCH_CLEARANCE_REQUIRED_CLEAR_SCANS (2U)


/* 0 = normal Pico #1 REST client; 1 = isolated handheld IMU diagnostic. */
#define IMU_DIAGNOSTIC_ONLY 0

#if TK_SUPPORT_SMP && !APP_WIFI_ONLY
#error "Buddy 2 bench test requires SMP=0"
#endif

static ID app_start_task_with_stack(FP entry, PRI pri, UW prc,
                                    const char *name, INT stack_size)
{
    T_CTSK ctsk = {0};
    ID tid;
    ER er;
    ctsk.task = entry;
    ctsk.itskpri = pri;
    ctsk.stksz = stack_size;
    ctsk.tskatr = TA_HLNG | TA_RNG3;
#if TK_SUPPORT_SMP
    if (prc != 0) {
        ctsk.tskatr |= TA_ASSPRC;
        ctsk.assprc = prc;
    }
#else
    (void)prc;
#endif
    tid = tk_cre_tsk(&ctsk);
    if (tid < E_OK) {
        CHECK(tid, name);
        return tid;
    }
    er = tk_sta_tsk(tid, 0);
    CHECK(er, name);
    if (er != E_OK) {
        (void)tk_del_tsk(tid);
        return er;
    }
    return tid;
}


EXPORT ID app_start_task(FP entry, PRI pri, UW prc, const char *name)
{
    return app_start_task_with_stack(entry, pri, prc, name, TASK_STACK_SIZE);
}

#if TM_REST_SERVER && APP_REMOTE_DRIVE_TEST

#include "auto/robot_auto_heading.h"

static bool robot_auto_run(const ROBOT_MODE_SM *control, bool scanner_inherited);
static bool robot_auto_poll(void);
static bool robot_auto_reap_scanner(void)
{
    /* s5_auto_cancel() first requests cancellation, then returns E_BUSY
     * until Buddy 5's task has actually exited.  Do not transfer motor
     * ownership to MANUAL while that task can still touch scanner state. */
    SYSTIM started, now;
    if (tk_get_otm(&started) != E_OK) return false;
    for (;;) {
        ER result = s5_auto_cancel();
        if (result == E_OK) return true;
        if (result != E_BUSY || tk_get_otm(&now) != E_OK ||
            (UW)(now.lo - started.lo) >= 3000U ||
            tk_dly_tsk(10) != E_OK) {
            tm_printf((UB*)"[AUTO] Scanner cancellation did not finish; keeping motors disabled\n");
            return false;
        }
    }
}
static bool robot_auto_running;
static UW robot_auto_started_ms;
#define ROBOT_AUTO_RUN_LIMIT_MS 240000U
static bool robot_auto_approaching;
static bool robot_auto_returned;
static bool robot_auto_control_fault;
static ID robot_wifi_fault_flag;
static bool robot_auto_pending;
static WIFI_COMMAND robot_auto_pending_cmd;

/* Set to 1 only for supervised IMU logging; 0 enables inversion end-of-run stop. */
#define ROBOT_LIFT_DIAGNOSTIC_ONLY 0
/* Independent serial logging; does NOT disable motor shutdown. */
#define ROBOT_LIFT_ORIENTATION_DEBUG 0

/* Car-side LSM303DLHC sampled by the motor-owning task. */
static ROBOT_LIFT_STATE lift_state;
static uint32_t lift_sample_at_ms;
static bool lift_sensor_ok;
#if ROBOT_LIFT_ORIENTATION_DEBUG
static uint32_t lift_orient_log_at_ms;
static bool lift_last_pending;
#endif
#if ROBOT_LIFT_DIAGNOSTIC_ONLY
static uint32_t lift_diag_log_at_ms;
static uint32_t lift_diag_error_at_ms;
#endif

static bool robot_lift_check(void)
{
    SYSTIM now;
    float ax, ay, az;
#if !ROBOT_LIFT_DIAGNOSTIC_ONLY
    if (lift_state.latched) return true;
#endif
    if (!lift_sensor_ok || tk_get_otm(&now) != E_OK) {
#if ROBOT_LIFT_DIAGNOSTIC_ONLY
        /* Sensor faults are logged, never used to disarm in diagnostic mode. */
        if (tk_get_otm(&now) == E_OK &&
            (uint32_t)(now.lo - lift_diag_error_at_ms) >= 2000u) {
            lift_diag_error_at_ms = (uint32_t)now.lo;
            tm_printf((UB*)"[LIFT DIAG] sensor/time unavailable; safety inactive\n");
        }
        return false;
#else
        lift_state.latched = true;
        tm_printf((UB*)"[LIFT] sensor/time unavailable; end-of-run stop\n");
        return true;
#endif
    }
    if ((uint32_t)(now.lo - lift_sample_at_ms) < 50u) return false;
    lift_sample_at_ms = (uint32_t)now.lo;
    if (!imu_accl_read(&ax, &ay, &az)) {
#if ROBOT_LIFT_DIAGNOSTIC_ONLY
        if ((uint32_t)(now.lo - lift_diag_error_at_ms) >= 2000u) {
            lift_diag_error_at_ms = (uint32_t)now.lo;
            tm_printf((UB*)"[LIFT DIAG] accelerometer read failed; safety inactive\n");
        }
        return false;
#else
        lift_state.latched = true;
        tm_printf((UB*)"[LIFT] accelerometer read failure; end-of-run stop\n");
        return true;
#endif
    }
    ROBOT_LIFT_EVENT event = robot_lift_update(&lift_state, ax, ay, az,
                                                (uint32_t)now.lo);
#if ROBOT_LIFT_ORIENTATION_DEBUG
    /* Observe calibration, sensor magnitude, angle, and pending hold time.
     * Scaled integers avoid unsupported float formatting in tm_printf.
     * CRITICAL: logging never overrides the latched end-of-run stop. */
    const float m2_dbg = ax*ax + ay*ay + az*az;
    const float dot_dbg = ax*lift_state.gx + ay*lift_state.gy + az*lift_state.gz;
    const bool ready_dbg = lift_state.upright_count >= ROBOT_UPRIGHT_SAMPLES;
    const bool magnitude_dbg = ready_dbg &&
        (m2_dbg > 0.50f*lift_state.baseline_m2) &&
        (m2_dbg < 1.75f*lift_state.baseline_m2);
    const bool inverted_dbg = magnitude_dbg && (dot_dbg < 0.0f) &&
        (dot_dbg*dot_dbg > 0.25f*m2_dbg*lift_state.baseline_m2);
    const uint32_t pending_ms_dbg = lift_state.overturn_pending ?
        (uint32_t)((uint32_t)now.lo - lift_state.overturned_at) : 0u;
    if ((uint32_t)((uint32_t)now.lo - lift_orient_log_at_ms) >= 500u ||
        lift_state.overturn_pending != lift_last_pending ||
        event != ROBOT_LIFT_NONE) {
        lift_orient_log_at_ms = (uint32_t)now.lo;
        tm_printf((UB*)"[LIFT DEBUG] t=%lu ax=%ld ay=%ld az=%ld "
                       "ref=%u/12 base2=%ld m2=%ld dot=%ld "
                       "mag_ok=%u inverted=%u pending=%u hold_ms=%lu event=%u\n",
                  (unsigned long)now.lo,
                  (long)(ax*1000.0f), (long)(ay*1000.0f),
                  (long)(az*1000.0f),
                  (unsigned int)lift_state.upright_count,
                  (long)(lift_state.baseline_m2*1000.0f),
                  (long)(m2_dbg*1000.0f), (long)(dot_dbg*1000.0f),
                  (unsigned int)magnitude_dbg,
                  (unsigned int)inverted_dbg,
                  (unsigned int)lift_state.overturn_pending,
                  (unsigned long)pending_ms_dbg, (unsigned int)event);
    }
    lift_last_pending = lift_state.overturn_pending;
#endif
#if ROBOT_LIFT_DIAGNOSTIC_ONLY
    /* tm_printf may not support floating-point formats: log milli-g values. */
    if ((uint32_t)(now.lo - lift_diag_log_at_ms) >= 500u || event != ROBOT_LIFT_NONE) {
        float mag2 = ax*ax + ay*ay + az*az;
        float dot = ax*lift_state.gx + ay*lift_state.gy + az*lift_state.gz;
        lift_diag_log_at_ms = (uint32_t)now.lo;
        tm_printf((UB*)"[LIFT DIAG] t=%lu ax=%ld ay=%ld az=%ld m2x1000=%ld dotx1000=%ld ref=%u event=%u\n",
                  (unsigned long)now.lo, (long)(ax*1000.0f),
                  (long)(ay*1000.0f), (long)(az*1000.0f),
                  (long)(mag2*1000.0f), (long)(dot*1000.0f),
                  (unsigned int)lift_state.upright_count, (unsigned int)event);
    }
    if (event != ROBOT_LIFT_NONE) {
        tm_printf((UB*)"[LIFT DIAG] WOULD_STOP reason=%s (motors NOT disarmed)\n",
                  event == ROBOT_LIFT_MOTION ? "MOTION" : "OVERTURN");
        /* Keep gravity reference, permit another candidate to be observed. */
        lift_state.latched = false;
        lift_state.overturn_pending = false;
    }
    return false; /* CRITICAL: diagnostic observations never trigger motor stop */
#else
    if (event == ROBOT_LIFT_MOTION) {
        tm_printf((UB*)"[LIFT] lift-like acceleration; end-of-run stop\n");
    } else if (event == ROBOT_LIFT_OVERTURN) {
        tm_printf((UB*)"[LIFT] overturned; end-of-run stop\n");
    }
    return lift_state.latched;
#endif
}

/* Live telemetry for the dashboard. Called from the main control loop and
 * from robot_auto_poll(), so it keeps updating while AUTO blocks the main
 * loop. Both run in the motion-owning task (encoder access rule).
 *
 * One monotonic odometer (car-centre mm since boot) feeds three distances:
 *   session: START -> STOP/ESTOP, then held until the next START
 *   move   : from when the wheels start turning after >= 500 ms still, or
 *            from the start of each AUTO segment; held when they stop
 *   bypass : from AUTO's bypass start to its end, then held
 * Obstacle "live" range = latest fresh forward ultrasonic reading. */
#define ROBOT_TELEMETRY_PERIOD_MS 250U
#define ROBOT_MOVE_STILL_MS       500U
static bool robot_odometer_ready;
static UW robot_telemetry_last_ms;
static uint32_t robot_odo_mm;
static uint32_t robot_session_base_mm;
static uint32_t robot_session_held_mm;
static bool robot_session_active;
static uint32_t robot_move_base_mm;
static uint32_t robot_move_last_mm;
static UW robot_move_last_change_ms;
static uint32_t robot_bypass_base_mm;
static uint32_t robot_bypass_held_mm;
static bool robot_bypass_active;
static bool robot_bypass_seen;
static UINT robot_bypass_fail_reason;

static INT robot_mm_field(uint32_t mm)
{
    return (INT)(mm > WIFI_MAX_DISTANCE_MM ? WIFI_MAX_DISTANCE_MM : mm);
}

/* Sample every call so reverse/forward within one period cannot cancel. */
static void robot_odometer_sample(void)
{
    SYSTIM now;

    if (!robot_odometer_ready) return;
    robot_odo_mm = motion_odometer_update();
    if (tk_get_otm(&now) != E_OK) return;
    if (robot_odo_mm != robot_move_last_mm) {
        /* Wheels moved after a still period: a new move starts from the
         * odometer value at which the car stopped. */
        if ((UW)(now.lo - robot_move_last_change_ms) >= ROBOT_MOVE_STILL_MS)
            robot_move_base_mm = robot_move_last_mm;
        robot_move_last_mm = robot_odo_mm;
        robot_move_last_change_ms = now.lo;
    }
}

static void robot_telemetry_update(bool force)
{
    SYSTIM now;
    uint16_t front_cm_x10;

    if (!robot_odometer_ready) return;
    robot_odometer_sample();
    if (tk_get_otm(&now) != E_OK) return;
    if (!force && (UW)(now.lo - robot_telemetry_last_ms) < ROBOT_TELEMETRY_PERIOD_MS)
        return;
    robot_telemetry_last_ms = now.lo;

    (void)wifi_telemetry_publish(WIFI_TOPIC_DISTANCE_MM, robot_mm_field(
        robot_session_active ? robot_odo_mm - robot_session_base_mm
                             : robot_session_held_mm));
    (void)wifi_telemetry_publish(WIFI_TOPIC_MOVE_MM,
        robot_mm_field(robot_odo_mm - robot_move_base_mm));
    if (robot_bypass_seen) {
        (void)wifi_telemetry_publish(WIFI_TOPIC_BYPASS_MM, robot_mm_field(
            robot_bypass_active ? robot_odo_mm - robot_bypass_base_mm
                                : robot_bypass_held_mm));
    }

    /* Only while Buddy 5 is scanning; stale readings return an error. */
    if (s5_get_latest_forward_distance(&front_cm_x10) == E_OK) {
        if (front_cm_x10 > WIFI_MAX_OBSTACLE_LIVE_CM_X10)
            front_cm_x10 = WIFI_MAX_OBSTACLE_LIVE_CM_X10;
        (void)wifi_telemetry_publish(WIFI_TOPIC_OBSTACLE_LIVE_CM_X10,
                                     (INT)front_cm_x10);
    }
}

static void robot_session_begin(void)
{
    if (!robot_odometer_ready) return;
    robot_odometer_sample();
    robot_session_base_mm = robot_odo_mm;
    robot_session_active = true;
    robot_telemetry_update(true);
}

static void robot_session_end(void)
{
    if (!robot_odometer_ready || !robot_session_active) return;
    robot_odometer_sample();
    robot_session_held_mm = robot_odo_mm - robot_session_base_mm;
    robot_session_active = false;
    robot_telemetry_update(true);
}

/* Each AUTO motion segment (turn, forward step) is its own move. */
static void robot_move_begin(void)
{
    SYSTIM now;

    if (!robot_odometer_ready) return;
    robot_odometer_sample();
    robot_move_base_mm = robot_odo_mm;
    robot_move_last_mm = robot_odo_mm;
    if (tk_get_otm(&now) == E_OK) robot_move_last_change_ms = now.lo;
}

static void robot_bypass_begin(void)
{
    robot_odometer_sample();
    robot_bypass_base_mm = robot_odo_mm;
    robot_bypass_active = true;
    robot_bypass_seen = true;
    robot_bypass_fail_reason = WIFI_BYPASS_NONE;
    (void)wifi_telemetry_publish(WIFI_TOPIC_BYPASS_RESULT, WIFI_BYPASS_RUNNING);
    (void)wifi_telemetry_publish(WIFI_TOPIC_BYPASS_SIDE, WIFI_SIDE_NONE);
    (void)wifi_telemetry_publish(WIFI_TOPIC_BYPASS_OFFSET_CM_X10, 0);
    robot_telemetry_update(true);
}

/* Record why a bypass failed; the first reason wins. */
static void robot_bypass_fail(UINT reason)
{
    if (robot_bypass_active && robot_bypass_fail_reason == WIFI_BYPASS_NONE)
        robot_bypass_fail_reason = reason;
}

static void robot_bypass_end(bool completed)
{
    UINT result;

    if (!robot_bypass_active) return;
    robot_odometer_sample();
    robot_bypass_held_mm = robot_odo_mm - robot_bypass_base_mm;
    robot_bypass_active = false;
    if (completed)
        result = WIFI_BYPASS_COMPLETE;
    else if (robot_auto_pending || wifi_get_state() != WIFI_LINK_CONNECTED)
        result = WIFI_BYPASS_CANCELLED;   /* STOP/ESTOP/MANUAL or link loss */
    else if (robot_bypass_fail_reason != WIFI_BYPASS_NONE)
        result = robot_bypass_fail_reason;
    else
        result = WIFI_BYPASS_OTHER;
    (void)wifi_telemetry_publish(WIFI_TOPIC_BYPASS_RESULT, (INT)result);
    tm_printf((UB*)"[AUTO TEL] bypass result=%u distance=%u mm\n",
              (unsigned)result, (unsigned)robot_bypass_held_mm);
    robot_telemetry_update(true);
}

/* Compass error, tenths of a degree, sent with WIFI_HEADING_BIAS. */
static void robot_publish_heading_error(int32_t error_x10)
{
    if (error_x10 > WIFI_HEADING_BIAS - 1) error_x10 = WIFI_HEADING_BIAS - 1;
    if (error_x10 < -(int32_t)WIFI_HEADING_BIAS) error_x10 = -(int32_t)WIFI_HEADING_BIAS;
    (void)wifi_telemetry_publish(WIFI_TOPIC_HEADING_ERR_X10,
                                 (INT)(error_x10 + WIFI_HEADING_BIAS));
}

#define ROBOT_DRIVE_DUTY       30
/* Handheld straight-forward right-wheel calibration; start with 2 duty points. */
#define ROBOT_MANUAL_FORWARD_RIGHT_TRIM_DUTY 4
#define ROBOT_TURN_DUTY        18
#define ROBOT_SPIN_DUTY        30
#define ROBOT_CMD_TIMEOUT_MS   700U
#define ROBOT_MOTOR_OUTPUT_ENABLED 1
#define ROBOT_RAMP_STEP        2

static INT robot_ramp_duty(INT current, INT target)
{
    // If the direction changes, return to zero first.
    if ((current > 0 && target < 0) ||
        (current < 0 && target > 0))
    {
        target = 0;
    }

    if (current < target)
    {
        current += ROBOT_RAMP_STEP;

        if (current > target)
            current = target;
    }
    else if (current > target)
    {
        current -= ROBOT_RAMP_STEP;

        if (current < target)
            current = target;
    }

    return current;
}

static void robot_cmd_test_task(INT stacd, void *exinf)
{
    (void)stacd;
    (void)exinf;

    WIFI_COMMAND cmd;
    SYSTIM now;
    ER er;

    UW last_cmd_ms = 0U;

    UINT have_command = 0U;
    UINT motor_fault = 0U;
    ROBOT_MODE_SM control;
    UINT debug_cycles = 0U;
    UINT reported_car_mode = WIFI_CAR_MODE_UNKNOWN;
    /* Buddy 5 runs a forward monitor only while MANUAL is driving ahead.
     * The scanner stays alive across the obstacle-triggered AUTO takeover. */
    bool manual_monitor_active = false;

    // Packed movement modes: 0 through 5.
    INT desired_mode = WIFI_DRIVE_MODE_STOP;
    UINT desired_throttle = 0U;

    // Simulated motor outputs, updated gradually.
    INT applied_left_duty = 0;
    INT applied_right_duty = 0;

    // Remember what was last printed.
    INT logged_mode = -1;
    UINT logged_throttle = 16U;

    robot_mode_init(&control);
    tm_printf(
        (UB*)"[CONTROL] Initial owner=MANUAL; DISARMED; MOTOR_OUTPUT=%d\n",
        ROBOT_MOTOR_OUTPUT_ENABLED
    );    
    er = motor_init();

    if (er != E_OK)
    {
        tm_printf((UB*)"[ROBOT] Motor init failed=%d\n", (int)er);
        for (;;) tk_dly_tsk(1000);
    }

    er = motor_stop_all();

    if (er != E_OK)
    {
        tm_printf((UB*)"[ROBOT] Initial motor stop failed\n");
        for (;;) tk_dly_tsk(1000);
    }

    robot_lift_init(&lift_state);
    lift_sample_at_ms = 0u;
    /* Boot upright and still; this is the robot's reference orientation.
     * drv_imu_init also configures the shared compass used by AUTO. */
    drv_imu_init();
    lift_sensor_ok = imu_accl_config_ok();
    if (!lift_sensor_ok) {
        lift_state.latched = true;
#if ROBOT_LIFT_DIAGNOSTIC_ONLY
        lift_state.latched = false;
        tm_printf((UB*)"[LIFT DIAG] sensor initialization failed; safety inactive\n");
#else
        tm_printf((UB*)"[LIFT] sensor initialization failed; end-of-run stop\n");
#endif
    } else {
#if ROBOT_LIFT_DIAGNOSTIC_ONLY
        tm_printf((UB*)"[LIFT DIAG] observing only; lift/overturn will NOT stop motors\n");
#else
        tm_printf((UB*)"[LIFT] inversion end-of-run monitoring enabled\n");
#endif
    }

    const bool auto_ready = encoder_init() == E_OK;
    if (auto_ready) {
        motion_init();
        motion_odometer_reset();
        robot_odometer_ready = true;
        robot_telemetry_update(true);   /* dashboard shows 0 mm, not "-" */
        (void)wifi_telemetry_publish(WIFI_TOPIC_BYPASS_RESULT, WIFI_BYPASS_NONE);
    }
    tm_printf((UB*)"[ROBOT] MANUAL ready; AUTO encoder ready=%u\n",
              (unsigned)auto_ready);

    /* MANUAL is the initial owner. Pico #1 START arms manual driving;
     * the obstacle monitor is created only when a fresh forward DRIVE arrives. */
    tm_printf((UB*)"[CONTROL] Boot in MANUAL; waiting for Pico #1 START/DRIVE\n");

    for (;;)
    {
        UINT stop_requested = 0U;
        /* Preserve the scanner during MANUAL forward monitoring. Normally
         * s5_auto_cancel() must not run here: it would destroy the monitor
         * on every 20 ms motor-control iteration. */
        ER scanner_state = E_OK;
        if (!manual_monitor_active && !robot_auto_reap_scanner()) {
            scanner_state = E_BUSY;
            motor_fault = 1U;
            robot_mode_disarm(&control);
            (void)motor_stop_all();
        }

        robot_telemetry_update(false);
        /* Do NOT skip the REST command consumer on a safety stop: it must
         * continue draining requests to prevent HTTP 503 queue overflow. */
        if (robot_lift_check()) {
            (void)motor_stop_all();
            robot_mode_disarm(&control);
            desired_mode = WIFI_DRIVE_MODE_STOP;
            desired_throttle = 0u;
            have_command = 0u;
            applied_left_duty = 0;
            applied_right_duty = 0;
            stop_requested = 1u;
        }

        if (++debug_cycles >= 100U)
        {
            debug_cycles = 0U;

            tm_printf(
                (UB*)"[ROBOT DEBUG] Owner=%u Armed=%u Mode=%d Throttle=%u\n",
                (unsigned)control.active,
                (unsigned)control.armed,
                desired_mode,
                (unsigned)desired_throttle
            );
        }

        if (wifi_get_state() != WIFI_LINK_CONNECTED)
        {
            robot_mode_disarm(&control);
            desired_mode = WIFI_DRIVE_MODE_STOP;
            have_command = 0U;
        }

        /* The ingress path sets ESTOP before queueing, even on overflow. */
        if (robot_wifi_fault_flag > 0) {
            UINT events = 0U;
            er = tk_wai_flg(robot_wifi_fault_flag, WIFI_EVT_ESTOP_REQ,
                            TWF_ORW | TWF_BITCLR, &events, TMO_POL);
            if (er == E_OK) {
                robot_auto_pending_cmd.id = WIFI_CMD_ESTOP;
                robot_auto_pending = true;
            } else if (er != E_TMOUT) {
                motor_fault = 1U;
            }
        }

        // Drain queued commands, keeping the latest valid DRIVE.
        for (INT i = 0; i < 8; i++)
        {
            if (robot_auto_pending) {
                cmd = robot_auto_pending_cmd;
                robot_auto_pending = false;
                er = E_OK;
            } else {
                er = wifi_command_poll(&cmd);
            }

            if (er == E_TMOUT)
                break;

            if (er != E_OK)
            {
                tm_printf((UB*)"[ROBOT] Queue error=%d\n", (int)er);
                motor_fault = 1U;
                break;
            }

            /* End-of-run safety takes precedence over START, DRIVE, AUTO
             * arming and mode switches. Consume rather than queue requests. */
            if (lift_state.latched) {
                if (cmd.id == WIFI_CMD_START)
                    tm_printf((UB*)"[LIFT] START ignored; reboot to begin a new run\n");
                continue;
            }

            if (cmd.id == WIFI_CMD_START)
            {
                if (wifi_get_state() == WIFI_LINK_CONNECTED &&
                    !motor_fault && robot_mode_arm_manual(&control))
                {
                    desired_mode = WIFI_DRIVE_MODE_STOP;
                    have_command = 0U;
                    robot_session_begin();   /* session distance from START */
                    tm_printf((UB*)"[CONTROL] MANUAL armed by START\n");
                }
                else
                {
                    tm_printf((UB*)"[CONTROL] START ignored (not MANUAL or fault)\n");
                }

                // Do not execute any queued DRIVE in this iteration.
                break;
            }
            else if (cmd.id == WIFI_CMD_ESTOP)
            {
                robot_mode_estop(&control);
                stop_requested = 1U;
                desired_mode = WIFI_DRIVE_MODE_STOP;
                desired_throttle = 0U;
                have_command = 0U;
                robot_session_end();
                tm_printf((UB*)"[CONTROL] ESTOP latched; no motor owner\n");
                break; /* Never execute later DRIVE commands in this pass. */
            }
            else if (cmd.id == WIFI_CMD_STOP)
            {
                robot_mode_disarm(&control);
                stop_requested = 1U;
                desired_mode = WIFI_DRIVE_MODE_STOP;
                desired_throttle = 0U;
                have_command = 0U;
                robot_session_end();
                tm_printf((UB*)"[CONTROL] STOP: disarmed\n");
                break;
            }
            else if (cmd.id == WIFI_CMD_SET_MODE)
            {
                /* Phase 8C: distinct AUTO arming gesture. MANUAL START is
                 * deliberately rejected while AUTO is selected. The existing
                 * 3-bit command ID and 7-bit DRIVE packing are untouched. */
                if (cmd.arg == WIFI_CONTROL_AUTO_ARM)
                {
                    if (!auto_ready || scanner_state != E_OK ||
                        wifi_get_state() != WIFI_LINK_CONNECTED || motor_fault ||
                        control.active != ROBOT_OWNER_AUTO ||
                        control.switching || control.estop_latched || control.armed)
                    {
                        tm_printf((UB*)"[AUTO] ARM ignored (owner/link/fault/already armed)\n");
                    }
                    else
                    {
                        /* Require zero output before handing control to AUTO. */
                        stop_requested = 1U;
                        desired_mode = WIFI_DRIVE_MODE_STOP;
                        desired_throttle = 0U;
                        applied_left_duty = 0;
                        applied_right_duty = 0;
                        have_command = 0U;
                        er = motor_stop_all();
                        if (er != E_OK)
                        {
                            motor_fault = 1U;
                            robot_mode_estop(&control);
                            tm_printf((UB*)"[AUTO] ARM failed: motor stop error=%d\n", (int)er);
                        }
                        else if (robot_mode_arm_auto(&control))
                        {
                            tm_printf((UB*)"[AUTO] ARMED; starting integrated navigation\n");
                        }
                    }
                    break; /* Never consume queued DRIVE after AUTO ARM. */
                }
                ROBOT_OWNER next = ROBOT_OWNER_NONE;
                if (cmd.arg == WIFI_CONTROL_MODE_MANUAL)
                    next = ROBOT_OWNER_MANUAL;
                else if (cmd.arg == WIFI_CONTROL_MODE_AUTO)
                    next = ROBOT_OWNER_AUTO;

                if (next == ROBOT_OWNER_NONE)
                {
                    tm_printf((UB*)"[CONTROL] Invalid SET_MODE=%d\n", (int)cmd.arg);
                    break;
                }
                if (robot_mode_request(&control, next))
                {
                    /* Deny both owners before stopping hardware. */
                    stop_requested = 1U;
                    desired_mode = WIFI_DRIVE_MODE_STOP;
                    desired_throttle = 0U;
                    applied_left_duty = 0;
                    applied_right_duty = 0;
                    have_command = 0U;
                    er = motor_stop_all();
                    if (er != E_OK)
                    {
                        motor_fault = 1U;
                        robot_mode_estop(&control);
                        tm_printf((UB*)"[CONTROL] Switch failed: motor stop error=%d\n", (int)er);
                    }
                    else if (robot_mode_switch_completed(&control))
                    {
                        if (control.active == ROBOT_OWNER_MANUAL)
                        {
                            /* A successful AUTO -> MANUAL switch already
                             * stopped the motors. Restore IMU ownership now;
                             * a fresh DRIVE is still needed for movement. */
                            if (!motor_fault &&
                                wifi_get_state() == WIFI_LINK_CONNECTED &&
                                robot_mode_arm_manual(&control))
                                tm_printf((UB*)"[CONTROL] Motors stopped; owner=MANUAL; ARMED\n");
                            else
                                tm_printf((UB*)"[CONTROL] MANUAL selected but DISARMED (link/fault)\n");
                        }
                        else
                        {
                            tm_printf((UB*)"[CONTROL] Motors stopped; owner=AUTO; DISARMED\n");
                            tm_printf((UB*)"[AUTO] Selected but DISARMED; send SET_MODE arg=2 to arm\n");
                        }
                    }
                }
                break; /* Do not consume more queued commands this pass. */
            }
            else if (cmd.id == WIFI_CMD_DRIVE)
            {
                if (!robot_mode_manual_allowed(&control) ||
                    wifi_get_state() != WIFI_LINK_CONNECTED)
                {
                    desired_mode = WIFI_DRIVE_MODE_STOP;
                    continue;
                }
                UINT mode = WIFI_DRIVE_MODE(cmd.arg);
                UINT throttle = WIFI_DRIVE_THROTTLE(cmd.arg);

                if (mode <= WIFI_DRIVE_MODE_REVERSE &&
                    ((mode == WIFI_DRIVE_MODE_STOP && throttle == 0U) ||
                    (mode != WIFI_DRIVE_MODE_STOP && throttle > 0U)))
                {
                    desired_mode = (INT)mode;
                    desired_throttle = throttle;
                }
                else
                {
                    // Invalid command: request STOP.
                    stop_requested = 1U;
                    desired_mode = 0;
                    desired_throttle = 0U;
                }
            }
            else
            {
                continue;
            }

            if (tk_get_tim(&now) != E_OK)
            {
                motor_fault = 1U;
                break;
            }

            last_cmd_ms = now.lo;
            have_command = 1U;
        }

        /* Disarm/cancel the MANUAL monitor when driving ahead is no longer
         * authorized. Do this before accepting any subsequent motor output. */
        if (manual_monitor_active &&
            (!robot_mode_manual_allowed(&control) || motor_fault ||
             wifi_get_state() != WIFI_LINK_CONNECTED || stop_requested)) {
            if (motor_stop_all() != E_OK) motor_fault = 1U;
            applied_left_duty = 0;
            applied_right_duty = 0;
            if (!robot_auto_reap_scanner()) {
                motor_fault = 1U;
                robot_mode_disarm(&control);
                (void)motor_stop_all();
            }
            manual_monitor_active = false;
        }

        /* Start/keep monitoring while a fresh forward or forward-steering
         * IMU packet is actively driving MANUAL. Never auto-takeover while
         * stopped, spinning, or reversing. */
        bool manual_forward = robot_mode_manual_allowed(&control) &&
            !motor_fault && !stop_requested && have_command &&
            wifi_get_state() == WIFI_LINK_CONNECTED &&
            (desired_mode == WIFI_DRIVE_MODE_FORWARD ||
             desired_mode == WIFI_DRIVE_MODE_FORWARD_LEFT ||
             desired_mode == WIFI_DRIVE_MODE_FORWARD_RIGHT) &&
            desired_throttle > 0U;
        if (manual_forward && tk_get_tim(&now) == E_OK &&
            (UW)(now.lo - last_cmd_ms) >= ROBOT_CMD_TIMEOUT_MS)
            manual_forward = false;

        if (!manual_monitor_active && manual_forward && auto_ready &&
            scanner_state == E_OK) {
            er = s5_auto_start(robot_auto_poll);
            if (er == E_OK) {
                manual_monitor_active = true;
                tm_printf((UB*)"[S5 MANUAL] Monitoring forward movement for obstacle takeover\n");
            } else {
                /* No unmonitored autonomous-assist movement. */
                motor_fault = 1U;
                robot_mode_disarm(&control);
                (void)motor_stop_all();
                tm_printf((UB*)"[S5 MANUAL] Monitor start failed=%d; stopped\n", (int)er);
            }
        }
        if (manual_monitor_active && !manual_forward) {
            /* Stop BEFORE waiting for scanner exit; an IMU turn/reverse or
             * stale DRIVE must not move the car during servo cleanup. */
            if (motor_stop_all() != E_OK) motor_fault = 1U;
            applied_left_duty = 0;
            applied_right_duty = 0;
            /* Do not scan beside the car during reverse/turns; cancel any
             * pending scan safely before manual movement can continue. */
            if (!robot_auto_reap_scanner()) {
                motor_fault = 1U;
                robot_mode_disarm(&control);
                (void)motor_stop_all();
            }
            manual_monitor_active = false;
        }
        if (manual_monitor_active) {
            T_RFLG scan_flags;
            if (tk_ref_flg(s5_stop_events, &scan_flags) != E_OK) {
                motor_fault = 1U;
                robot_mode_disarm(&control);
                (void)motor_stop_all();
            } else if (scan_flags.flgptn & S5_STOP_REQUEST_SENSOR_FAULT) {
                /* A failed ultrasonic sensor must not allow a blind approach. */
                (void)motor_stop_all();
                robot_mode_disarm(&control);
                desired_mode = WIFI_DRIVE_MODE_STOP;
                have_command = 0U;
                tm_printf((UB*)"[S5 MANUAL] Sensor fault; MANUAL disarmed and stopped\n");
            } else if (scan_flags.flgptn & S5_STOP_REQUEST_OBSTACLE) {
                /* The S5 task is now waiting for STOP_ACKNOWLEDGED. Keep it
                 * alive so AUTO can use its already-confirmed obstacle and
                 * perform the full scan, without losing the stop event. */
                stop_requested = 1U;
                desired_mode = WIFI_DRIVE_MODE_STOP;
                desired_throttle = 0U;
                have_command = 0U;
                applied_left_duty = 0;
                applied_right_duty = 0;
                er = motor_stop_all();
                if (er != E_OK || !robot_mode_request(&control, ROBOT_OWNER_AUTO) ||
                    !robot_mode_switch_completed(&control) ||
                    !robot_mode_arm_auto(&control)) {
                    motor_fault = 1U;
                    robot_mode_disarm(&control);
                    (void)motor_stop_all();
                    tm_printf((UB*)"[S5 MANUAL] AUTO takeover failed; motors stopped\n");
                } else {
                    tm_printf((UB*)"[S5 MANUAL] Obstacle confirmed; MANUAL -> AUTO takeover\n");
                    /* Publish AUTO before the blocking navigation routine.
                     * The regular publisher below cannot run until it finishes. */
                    if (wifi_telemetry_publish(WIFI_TOPIC_STATE,
                                               (INT)WIFI_CAR_MODE_AUTO) == E_OK) {
                        reported_car_mode = WIFI_CAR_MODE_AUTO;
                        tm_printf((UB*)"[CONTROL TEL] AUTO ownership published before bypass\n");
                    } else {
                        tm_printf((UB*)"[CONTROL TEL] WARNING: AUTO ownership publish failed\n");
                    }
                    /* The inherited scanner must not be reaped here. */
                    manual_monitor_active = false;
                    bool completed = robot_auto_run(&control, true);
                    robot_mode_disarm(&control);
                    if (robot_auto_control_fault || motor_stop_all() != E_OK)
                        motor_fault = 1U;
                    applied_left_duty = 0;
                    applied_right_duty = 0;
                    desired_mode = WIFI_DRIVE_MODE_STOP;
                    desired_throttle = 0U;
                    have_command = 0U;
                    if (completed && !lift_state.latched && !motor_fault && !robot_auto_pending &&
                        wifi_get_state() == WIFI_LINK_CONNECTED &&
                        robot_mode_request(&control, ROBOT_OWNER_MANUAL) &&
                        robot_mode_switch_completed(&control) &&
                        robot_mode_arm_manual(&control)) {
                        tm_printf((UB*)"[AUTO] Bypass complete; returned to MANUAL; fresh IMU DRIVE required\n");
                    } else {
                        /* Navigation failed or was cancelled. Never re-arm
                         * motors automatically beside an obstacle. If the
                         * scanner and motor driver shut down cleanly, release
                         * AUTO ownership but leave MANUAL disarmed. Explicit
                         * START plus a fresh DRIVE is required to move. */
                        if (!motor_fault && !robot_auto_pending &&
                            wifi_get_state() == WIFI_LINK_CONNECTED &&
                            robot_mode_request(&control, ROBOT_OWNER_MANUAL) &&
                            robot_mode_switch_completed(&control)) {
                            tm_printf((UB*)"[AUTO] Incomplete; motors stopped; owner=MANUAL; DISARMED; explicit START required\n");
                        } else {
                            tm_printf((UB*)"[AUTO] Takeover incomplete; staying DISARMED (control/fault)\n");
                        }
                    }
                    continue;
                }
            }
        }
        /* Sensor-fault recovery or failed takeover requires a new START;
         * never keep an old scanner running while MANUAL is disarmed. */
        if (manual_monitor_active && !robot_mode_manual_allowed(&control)) {
            if (!robot_auto_reap_scanner()) motor_fault = 1U;
            manual_monitor_active = false;
        }

        /* Report *actual* owner through Buddy 1's existing 3-bit state
         * field.  Pico #1 uses this telemetry to pause DRIVE during AUTO.
         * Retry if Buddy 1's mutex was not initialized yet. */
        {
            UINT new_car_mode =
                control.active == ROBOT_OWNER_MANUAL ? WIFI_CAR_MODE_MANUAL :
                control.active == ROBOT_OWNER_AUTO ? WIFI_CAR_MODE_AUTO :
                WIFI_CAR_MODE_UNKNOWN;
            if (new_car_mode != reported_car_mode &&
                wifi_telemetry_publish(WIFI_TOPIC_STATE, (INT)new_car_mode) == E_OK) {
                reported_car_mode = new_car_mode;
            }
        }

        /* This task owns both MANUAL and AUTO motor writes. While the
         * shared bench routine runs, robot_auto_poll() services cancellation. */
        if (robot_mode_auto_allowed(&control) && !motor_fault &&
            wifi_get_state() == WIFI_LINK_CONNECTED) {
            bool completed = robot_auto_run(&control, false);
            robot_mode_disarm(&control);
            if (robot_auto_control_fault || motor_stop_all() != E_OK)
                motor_fault = 1U;
            applied_left_duty = 0;
            applied_right_duty = 0;
            desired_mode = WIFI_DRIVE_MODE_STOP;
            desired_throttle = 0U;
            have_command = 0U; /* Never replay pre-bypass IMU movement. */

            /* A completed bypass is a one-shot AUTO takeover. Subsystem 5
             * has already exited and the motors are stopped. Transfer to
             * MANUAL only after a clean completion, with no STOP/ESTOP/mode
             * command waiting to be replayed and no motor/control fault. */
            if (completed && !lift_state.latched && !motor_fault && !robot_auto_pending &&
                wifi_get_state() == WIFI_LINK_CONNECTED &&
                robot_mode_request(&control, ROBOT_OWNER_MANUAL) &&
                robot_mode_switch_completed(&control) &&
                robot_mode_arm_manual(&control)) {
                tm_printf((UB*)"[AUTO] Obstacle bypass complete; motors stopped; owner=MANUAL; ARMED\n");
                tm_printf((UB*)"[CONTROL] Pico #1 may resume with a fresh DRIVE command\n");
            } else {
                tm_printf((UB*)"[AUTO] %s; DISARMED\n",
                          completed ? "handoff unavailable" : "run stopped");
            }
            continue;
        }

        // Explicit STOP or a latched fault overrides DRIVE.
        if (!robot_mode_manual_allowed(&control) ||
            wifi_get_state() != WIFI_LINK_CONNECTED ||
            stop_requested || motor_fault)
        {
            desired_mode = 0;
        }

        // Stop when valid commands are no longer arriving.
        if (tk_get_tim(&now) != E_OK)
        {
            motor_fault = 1U;
            desired_mode = 0;
        }
        else if (!have_command ||
                 (UW)(now.lo - last_cmd_ms) >= ROBOT_CMD_TIMEOUT_MS)
        {
            desired_mode = 0;
        }
        
        if (desired_mode == WIFI_DRIVE_MODE_STOP)
        {
            desired_throttle = 0U;
        }

        // Retry stopping if the motor driver reports a fault.
        if (motor_fault)
        {
            robot_mode_disarm(&control);
            applied_left_duty = 0;
            applied_right_duty = 0;
            (void)motor_stop_all();
            tk_dly_tsk(20);
            continue;
        }
        INT target_left_duty = 0;
        INT target_right_duty = 0;

        switch (desired_mode)
        {
            case WIFI_DRIVE_MODE_STOP:
                break;

            case WIFI_DRIVE_MODE_FORWARD:
                target_left_duty = ROBOT_DRIVE_DUTY;
                target_right_duty = ROBOT_DRIVE_DUTY;
                break;

            case WIFI_DRIVE_MODE_SPIN_LEFT:
                target_left_duty = -ROBOT_SPIN_DUTY;
                target_right_duty = ROBOT_SPIN_DUTY;
                break;

            case WIFI_DRIVE_MODE_FORWARD_LEFT:
                target_left_duty = ROBOT_TURN_DUTY;
                target_right_duty = ROBOT_DRIVE_DUTY;
                break;

            case WIFI_DRIVE_MODE_SPIN_RIGHT:
                target_left_duty = ROBOT_SPIN_DUTY;
                target_right_duty = -ROBOT_SPIN_DUTY;
                break;

            case WIFI_DRIVE_MODE_FORWARD_RIGHT:
                target_left_duty = ROBOT_DRIVE_DUTY;
                target_right_duty = ROBOT_TURN_DUTY;
                break;

            case WIFI_DRIVE_MODE_REVERSE:
                // Reverse straight only.
                target_left_duty = -ROBOT_DRIVE_DUTY;
                target_right_duty = -ROBOT_DRIVE_DUTY;
                break;

            default:
                desired_mode = WIFI_DRIVE_MODE_STOP;
                desired_throttle = 0U;
                break;
        }

        // Scale target duties using throttle 0-15.
        target_left_duty =
            (target_left_duty * (INT)desired_throttle) / 15;

        target_right_duty =
            (target_right_duty * (INT)desired_throttle) / 15;

        /* Only manual straight FORWARD: leave STOP, reverse, spins and
         * diagonals unchanged. Scale the correction with throttle. */
        if (desired_mode == WIFI_DRIVE_MODE_FORWARD && desired_throttle > 0U)
        {
            target_right_duty +=
                (ROBOT_MANUAL_FORWARD_RIGHT_TRIM_DUTY *
                 (INT)desired_throttle) / 15;
        }

        if (desired_mode == WIFI_DRIVE_MODE_STOP)
        {
            // STOP and safety conditions bypass the ramp.
            applied_left_duty = 0;
            applied_right_duty = 0;
        }
        else
        {
            if (desired_mode == WIFI_DRIVE_MODE_FORWARD_LEFT ||
                desired_mode == WIFI_DRIVE_MODE_FORWARD_RIGHT)
            {
                /* Steering takes priority over symmetrical ramping.
                 * Only forward-diagonal mode uses the faster step; the
                 * helper preserves the zero-crossing reversal guard. */
                int next_left = 0;
                int next_right = 0;
                robot_manual_steer_ramp_diagonal(
                    desired_mode == WIFI_DRIVE_MODE_FORWARD_LEFT,
                    desired_mode == WIFI_DRIVE_MODE_FORWARD_RIGHT,
                    (int)applied_left_duty, (int)applied_right_duty,
                    (int)target_left_duty, (int)target_right_duty,
                    ROBOT_RAMP_STEP, 6,
                    &next_left, &next_right);
                applied_left_duty = (INT)next_left;
                applied_right_duty = (INT)next_right;
            }
            else
            {
                /* Preserve the original ramp for straight, reverse,
                 * spin-left and spin-right movement. */
                applied_left_duty =
                    robot_ramp_duty(applied_left_duty,
                                    target_left_duty);

                applied_right_duty =
                    robot_ramp_duty(applied_right_duty,
                                    target_right_duty);
            }
        }

#if ROBOT_MOTOR_OUTPUT_ENABLED
        if (desired_mode == WIFI_DRIVE_MODE_STOP)
        {
            er = motor_stop_all();
        }
        else
        {
            er = motor_set_duty(MOTOR_1, applied_left_duty);

            if (er == E_OK)
            {
                er = motor_set_duty(MOTOR_2,
                                    applied_right_duty);
            }
        }
#else
        // LOG-ONLY TEST: keep the physical motors stopped.
        er = motor_stop_all();
#endif

        if (er != E_OK)
        {
            motor_fault = 1U;
            robot_mode_disarm(&control);
            desired_mode = WIFI_DRIVE_MODE_STOP;
            desired_throttle = 0U;
            applied_left_duty = 0;
            applied_right_duty = 0;

            (void)motor_stop_all();

            tm_printf(
                (UB*)"[ROBOT] MOTOR FAULT=%d\n",
                (int)er
            );
        }
        else if (desired_mode != logged_mode ||
                 desired_throttle != logged_throttle ||
                 applied_left_duty != target_left_duty ||
                 applied_right_duty != target_right_duty)
        {
            tm_printf(
                (UB*)"[ROBOT] Mode=%d Throttle=%u "
                     "Target L=%d R=%d Applied L=%d R=%d\n",
                desired_mode,
                (unsigned)desired_throttle,
                target_left_duty,
                target_right_duty,
                applied_left_duty,
                applied_right_duty
            );

            logged_mode = desired_mode;
            logged_throttle = desired_throttle;
        }

        tk_dly_tsk(20);   
    }
}



#endif

#if !APP_WIFI_ONLY

#if !APP_REMOTE_DRIVE_TEST
typedef struct { W left; W right; } bench_legacy_encoder_t;
typedef struct {
    int32_t left_ticks;
    int32_t right_ticks;
    float left_speed_cms;
    float right_speed_cms;
    float distance_cm;
    motion_state_t state;
} bench_legacy_feedback_t;

typedef enum {
    BENCH_NOT_RUN = 0,
    BENCH_COMPLETED,
    BENCH_OVERALL_TIMEOUT,
    BENCH_ENCODER_INACTIVE,
    BENCH_MOTION_FAULT,
    BENCH_KERNEL_ERROR,
    BENCH_COMMAND_REJECTED,
    BENCH_OBSTACLE_STOPPED,
    BENCH_SENSOR_FAULT_STOPPED
} bench_result_t;

static void bench_print_sizes(void)
{
    tm_printf((UB *)"[SIZE] encoder old=%u new=%u bytes\n",
              (UINT)sizeof(bench_legacy_encoder_t), (UINT)sizeof(ENCODER_COUNTS));
    tm_printf((UB *)"[SIZE] feedback old=%u new=%u bytes\n",
              (UINT)sizeof(bench_legacy_feedback_t), (UINT)sizeof(motion_feedback_t));
}

static void bench_print_result(UINT result)
{
    switch ((bench_result_t)result) {
    case BENCH_COMPLETED:
#if APP_TEST
        tm_printf((UB *)"[RESULT] servo bearing calibration completed without "
            "latched faults\n");
#else
        tm_printf((UB *)"[RESULT] command completed without latched faults\n");
#endif
        break;
    case BENCH_OVERALL_TIMEOUT:
        tm_printf((UB *)"[RESULT] overall timeout; forced stop\n"); break;
    case BENCH_ENCODER_INACTIVE:
        tm_printf((UB *)"[RESULT] encoder inactivity; forced stop\n"); break;
    case BENCH_MOTION_FAULT:
        tm_printf((UB *)"[RESULT] motion/encoder/motor API fault\n"); break;
    case BENCH_KERNEL_ERROR:
        tm_printf((UB *)"[RESULT] kernel or driver initialisation error\n"); break;
    case BENCH_COMMAND_REJECTED:
        tm_printf((UB *)"[RESULT] command rejected\n"); break;
    case BENCH_OBSTACLE_STOPPED:
        tm_printf((UB *)"[RESULT] obstacle request stopped the car\n"); break;
    case BENCH_SENSOR_FAULT_STOPPED:
        tm_printf((UB *)"[RESULT] sensor fault request stopped the car\n"); break;
    default:
        tm_printf((UB *)"[RESULT] test not run\n"); break;
    }
}

#endif

static ER bench_read_s5_stop_request(UINT *requests)
{
    T_RFLG flag_state = {0};
    ER er;
    if (requests == 0) return E_PAR;
    *requests = 0U;
    er = tk_ref_flg(s5_stop_events, &flag_state);
    if (er != E_OK) return er;
    *requests = (UINT)flag_state.flgptn &
        (S5_STOP_REQUEST_OBSTACLE | S5_STOP_REQUEST_SENSOR_FAULT);
    return E_OK;
}

#if !APP_REMOTE_DRIVE_TEST
static bool bench_s5_stop_requested(bench_result_t *result)
{
    UINT requests;
    ER er = bench_read_s5_stop_request(&requests);
    if (er != E_OK) {
        tm_printf((UB *)"[BENCH] CRITICAL: cannot read Buddy 5 stop flag: %d\n", (INT)er);
        *result = BENCH_KERNEL_ERROR;
        return true;
    }
    if ((requests & S5_STOP_REQUEST_SENSOR_FAULT) != 0U) {
        tm_printf((UB *)"[BENCH] Buddy 5 sensor fault; stopping\n");
        *result = BENCH_SENSOR_FAULT_STOPPED;
        return true;
    }
    if ((requests & S5_STOP_REQUEST_OBSTACLE) != 0U) {
        tm_printf((UB *)"[BENCH] Buddy 5 obstacle request; stopping\n");
        *result = BENCH_OBSTACLE_STOPPED;
        return true;
    }
    return false;
}

static motion_status_t bench_update_approach_speed(
    bool *crawl_speed_selected)
{
    uint16_t forward_distance_cm_x10;
    motion_status_t status;

    if (crawl_speed_selected == 0) return MOTION_INVALID_PARAM;
    if (*crawl_speed_selected) return MOTION_OK;
    if (s5_get_latest_forward_distance(&forward_distance_cm_x10) != E_OK)
        return MOTION_OK;
    if (forward_distance_cm_x10 > BENCH_APPROACH_BRAKE_DISTANCE_CM_X10)
        return MOTION_OK;

    status = motion_set_base_speed(BENCH_APPROACH_CRAWL_SPEED_CMS);
    if (status != MOTION_OK) {
        tm_printf((UB *)"[BENCH] failed to apply approach crawl setting: "
            "status=%u\n", (UINT)status);
        return status;
    }
    *crawl_speed_selected = true;
    tm_printf((UB *)"[BENCH] approach braking band: forward=%u.%u cm; "
        "speed setting changed to %u mm/s (PWM duty clamp applies)\n",
        (UINT)(forward_distance_cm_x10 / 10U),
        (UINT)(forward_distance_cm_x10 % 10U),
        (UINT)(BENCH_APPROACH_CRAWL_SPEED_CMS * 10.0f + 0.5f));
    return MOTION_OK;
}
#endif

static bool bench_capture_uptime_ms(uint32_t *uptime_ms)
{
    SYSTIM now;
    ER error;

    if (uptime_ms == 0) return false;
    error = tk_get_otm(&now);
    if (error != E_OK) {
        tm_printf((UB *)"[BENCH TIMING] monotonic clock read failed: %d\n",
            (INT)error);
        return false;
    }

    *uptime_ms = (uint32_t)now.lo;
    return true;
}

#if TM_REST_SERVER && APP_REMOTE_DRIVE_TEST
/* Check network cancellation before every motor update and segment start.
 * Replay the cancelling command through the regular command handler after
 * the shared bypass unwinds, preserving STOP/ESTOP/mode semantics. */
static bool robot_auto_poll(void)
{
    WIFI_COMMAND cmd;

    robot_telemetry_update(false);  /* main loop is blocked during AUTO */
    if (robot_lift_check()) {
        (void)motor_stop_all();
        return false;
    }

    if (robot_auto_pending || robot_auto_control_fault ||
        wifi_get_state() != WIFI_LINK_CONNECTED) return false;

    SYSTIM now;
    if (tk_get_otm(&now) != E_OK ||
        (UW)(now.lo - robot_auto_started_ms) >= ROBOT_AUTO_RUN_LIMIT_MS)
        return false;

    T_RFLG faults;
    if (tk_ref_flg(robot_wifi_fault_flag, &faults) != E_OK) {
        robot_auto_control_fault = true;
        return false;
    }
    if (faults.flgptn & WIFI_EVT_ESTOP_REQ) return false;

    for (unsigned i = 0; i <= WIFI_RX_DEPTH; ++i) {
        ER error = wifi_command_poll(&cmd);
        if (error == E_TMOUT) return true;
        if (error != E_OK) {
            robot_auto_control_fault = true;
            return false;
        }
        if (cmd.id == WIFI_CMD_STOP || cmd.id == WIFI_CMD_ESTOP ||
            (cmd.id == WIFI_CMD_SET_MODE &&
             cmd.arg == WIFI_CONTROL_MODE_MANUAL)) {
            robot_auto_pending_cmd = cmd;
            robot_auto_pending = true;
            return false;
        }
    }
    /* Avoid advancing a motor segment with a saturated command queue. */
    return false;
}

static bool robot_auto_approach_ok(UINT *requests)
{
    return bench_read_s5_stop_request(requests) == E_OK &&
           (*requests & S5_STOP_REQUEST_SENSOR_FAULT) == 0U;
}
#endif

static motion_status_t bench_execute_bounded_command(
    motion_command_t command,
    uint16_t amount_x10,
    const char *segment_name,
    bool require_obstacle_request
)
{
    motion_status_t status;
    motion_feedback_t feedback;
    int16_t previous_left;
    int16_t previous_right;
    int16_t start_left;
    int16_t start_right;
    uint32_t start_ms;
    uint32_t now_ms;
    uint32_t left_last_progress_ms;
    uint32_t right_last_progress_ms;
    const char *command_name;
    const char *unit_name;
    uint16_t command_limit_x10;
    UINT requests;
    ER stop_error;

    if (command == CMD_LEFT || command == CMD_RIGHT) {
        command_name = command == CMD_LEFT ? "LEFT" : "RIGHT";
        unit_name = "deg";
        command_limit_x10 = BENCH_OBSTACLE_TURN_MAX_DEG_X10;
    } else if (command == CMD_FORWARD) {
        command_name = "FORWARD";
        unit_name = "cm";
        command_limit_x10 = BENCH_OBSTACLE_OFFSET_MAX_CM_X10;
    } else {
        return MOTION_INVALID_PARAM;
    }

    if (segment_name == 0 || amount_x10 == 0U ||
        amount_x10 > command_limit_x10) {
        return MOTION_INVALID_PARAM;
    }

    if (require_obstacle_request) {
        if (bench_read_s5_stop_request(&requests) != E_OK ||
            (requests & S5_STOP_REQUEST_OBSTACLE) == 0U ||
            (requests & S5_STOP_REQUEST_SENSOR_FAULT) != 0U) {
            return MOTION_FAULTED;
        }
    }

#if TM_REST_SERVER && APP_REMOTE_DRIVE_TEST
    if (robot_auto_running && !robot_auto_poll()) return MOTION_FAULTED;
    if (robot_auto_approaching) {
        if (!robot_auto_approach_ok(&requests)) return MOTION_FAULTED;
        if (requests & S5_STOP_REQUEST_OBSTACLE) return MOTION_OK;
    }
#endif

    feedback = motion_get_feedback();
    status = motion_execute(command, (float)amount_x10 / 10.0f);
    if (status != MOTION_OK) {
        stop_error = motor_stop_all();
        tm_printf((UB *)"[BENCH] %s command rejected: status=%u stop=%d\n",
            (UB *)segment_name, (UINT)status, (INT)stop_error);
        return status;
    }
#if TM_REST_SERVER && APP_REMOTE_DRIVE_TEST
    robot_move_begin();   /* each AUTO segment is one "move" */
#endif

    /* motion_execute() resets the encoder counts at the command boundary. */
    start_left = 0;
    start_right = 0;

    feedback = motion_get_feedback();
    previous_left = feedback.left_ticks;
    previous_right = feedback.right_ticks;
    if (!bench_capture_uptime_ms(&start_ms)) {
        motion_stop();
        stop_error = motor_stop_all();
        tm_printf((UB *)"[BENCH] %s aborted: monotonic clock unavailable; "
            "stop=%d\n", (UB *)segment_name, (INT)stop_error);
        return MOTION_FAULTED;
    }
    left_last_progress_ms = start_ms;
    right_last_progress_ms = start_ms;
    tm_printf((UB *)"[BENCH] %s started: %s %u.%u %s\n",
        (UB *)segment_name,
        (UB *)command_name,
        (UINT)(amount_x10 / 10U),
        (UINT)(amount_x10 % 10U),
        (UB *)unit_name);

    while (1) { 
#if TM_REST_SERVER && APP_REMOTE_DRIVE_TEST
        if (robot_auto_running && !robot_auto_poll()) {
            motion_stop();
            return MOTION_FAULTED;
        }
        if (robot_auto_approaching) {
            uint16_t front;
            if (!robot_auto_approach_ok(&requests)) {
                motion_stop();
                return MOTION_FAULTED;
            }
            if (requests & S5_STOP_REQUEST_OBSTACLE) {
                motion_stop();
                return motor_stop_all() == E_OK ? MOTION_OK : MOTION_FAULTED;
            }
            if (s5_get_latest_forward_distance(&front) != E_OK) {
                motion_stop();
                return MOTION_FAULTED;
            }
        }
#endif
        motion_update();
        feedback = motion_get_feedback();

        if ((require_obstacle_request &&
             (bench_read_s5_stop_request(&requests) != E_OK ||
              (requests & S5_STOP_REQUEST_SENSOR_FAULT) != 0U)) ||
            feedback.faults != MOTION_FAULT_NONE ||
            feedback.state == MOTION_FAULT) {
            motion_stop();
            stop_error = motor_stop_all();
            tm_printf((UB *)"[BENCH] motion aborted: safety or "
                "motion fault during %s; stop=%d\n",
                (UB *)segment_name, (INT)stop_error);
            return MOTION_FAULTED;
        }

        if (!feedback.busy) {
            stop_error = motor_stop_all();
            if (stop_error != E_OK) {
                tm_printf((UB *)"[BENCH] %s completed but motor stop "
                    "failed: %d\n", (UB *)segment_name, (INT)stop_error);
                return MOTION_FAULTED;
            }
            tm_printf((UB *)"[BENCH] %s complete; motors stopped; "
                "encoder delta L=%d R=%d\n",
                (UB *)segment_name,
                (INT)((int32_t)feedback.left_ticks - start_left),
                (INT)((int32_t)feedback.right_ticks - start_right));
            return MOTION_OK;
        }

        if (!bench_capture_uptime_ms(&now_ms)) {
            motion_stop();
            stop_error = motor_stop_all();
            tm_printf((UB *)"[BENCH] %s aborted: monotonic clock "
                "unavailable; stop=%d\n",
                (UB *)segment_name, (INT)stop_error);
            return MOTION_FAULTED;
        }
        if ((uint32_t)(now_ms - start_ms) >=
            BENCH_OBSTACLE_SEGMENT_TIMEOUT_MS) {
            break;
        }

        if (feedback.left_ticks != previous_left) {
            previous_left = feedback.left_ticks;
            left_last_progress_ms = now_ms;
        }
        if (feedback.right_ticks != previous_right) {
            previous_right = feedback.right_ticks;
            right_last_progress_ms = now_ms;
        }
        if ((uint32_t)(now_ms - left_last_progress_ms) >=
                BENCH_ENCODER_TIMEOUT_MS ||
            (uint32_t)(now_ms - right_last_progress_ms) >=
                BENCH_ENCODER_TIMEOUT_MS) {
            uint32_t left_idle_ms = (uint32_t)(now_ms - left_last_progress_ms);
            uint32_t right_idle_ms = (uint32_t)(now_ms - right_last_progress_ms);
#if TM_REST_SERVER && APP_REMOTE_DRIVE_TEST
            robot_bypass_fail(WIFI_BYPASS_STALL);
#endif
            motion_stop();
            stop_error = motor_stop_all();
            /* Name the stalled wheel(s) and how far the move got, so a
             * single log line explains the abort. */
            tm_printf((UB *)"[BENCH] %s aborted: encoder inactivity; "
                "stalled=%s idle L=%u R=%u ms; counts L=%d R=%d; "
                "wheel-avg=%u mm of commanded %u.%u %s; stop=%d\n",
                (UB *)segment_name,
                (left_idle_ms >= BENCH_ENCODER_TIMEOUT_MS &&
                 right_idle_ms >= BENCH_ENCODER_TIMEOUT_MS) ? (UB *)"BOTH" :
                left_idle_ms >= BENCH_ENCODER_TIMEOUT_MS ? (UB *)"LEFT" :
                (UB *)"RIGHT",
                (UINT)left_idle_ms, (UINT)right_idle_ms,
                (INT)feedback.left_ticks, (INT)feedback.right_ticks,
                (UINT)feedback.distance_mm,
                (UINT)(amount_x10 / 10U), (UINT)(amount_x10 % 10U),
                (UB *)unit_name,
                (INT)stop_error);
            return MOTION_FAULTED;
        }
        if (tk_dly_tsk(BENCH_UPDATE_DELAY_MS) != E_OK) {
            motion_stop();
            stop_error = motor_stop_all();
            tm_printf((UB *)"[BENCH] %s aborted: delay error; stop=%d\n",
                (UB *)segment_name, (INT)stop_error);
            return MOTION_FAULTED;
        }
    }

    motion_stop();
    stop_error = motor_stop_all();
    tm_printf((UB *)"[BENCH] %s timed out; stop=%d\n",
        (UB *)segment_name, (INT)stop_error);
    return MOTION_FAULTED;
}

static motion_status_t bench_execute_clearance_stage(
    s5_obstacle_direction_t bypass_direction,
    const s5_positioning_plan_t *plan
);

static uint16_t bench_adaptive_clearance_step(
    const s5_clearance_edge_observation_t *observation
)
{
    if (observation == 0) return BENCH_CLEARANCE_STEP_CM_X10;

    /* Near the measured edge, use a half-step so a noisy transition cannot
     * move the car past the obstacle before the next stopped scan. */
    if (observation->edge_confidence == 1U ||
        observation->side_max_near_run <= 2U) {
        return BENCH_CLEARANCE_STEP_CM_X10 / 2U;
    }
    return BENCH_CLEARANCE_STEP_CM_X10;
}

static void bench_publish_obstacle_status(s5_telemetry_status_t status)
{
#if BENCH_WIFI_ENABLE
    ER er = s5_publish_telemetry_status(status);
    if (er != E_OK) {
        tm_printf((UB *)"[BENCH TEL] obstacle status publish failed: %d\n",
            (INT)er);
    }
#else
    (void)status;
#endif
}

static uint16_t bench_measured_turn_angle_deg_x10(
    const motion_feedback_t *feedback,
    s5_obstacle_direction_t direction
)
{
    uint32_t track_mm;
    uint64_t numerator;

    if (feedback == 0) return 0U;

    track_mm = direction == S5_DIRECTION_LEFT
        ? BENCH_TURN_TRACK_LEFT_MM
        : BENCH_TURN_TRACK_RIGHT_MM;
    numerator = (uint64_t)feedback->distance_mm * 3600U *
        BENCH_TURN_PI_SCALE;
    return (uint16_t)((numerator +
        ((uint64_t)BENCH_TURN_PI_SCALED * track_mm) / 2U) /
        ((uint64_t)BENCH_TURN_PI_SCALED * track_mm));
}

static uint16_t bench_sin_q1000_for_angle(uint16_t angle_deg_x10)
{
    static const uint16_t sin_q1000[BENCH_TRIG_Q1000_AT_5DEG_COUNT] = {
        0U, 87U, 174U, 259U, 342U, 423U, 500U,
        574U, 643U, 707U, 766U, 819U, 866U,
        906U, 940U, 966U, 985U, 996U, 1000U
    };
    uint16_t index = (uint16_t)((angle_deg_x10 + 25U) / 50U);

    if (index >= BENCH_TRIG_Q1000_AT_5DEG_COUNT) {
        index = BENCH_TRIG_Q1000_AT_5DEG_COUNT - 1U;
    }
    return sin_q1000[index];
}

static void bench_adjust_forward_for_measured_turn(
    const s5_positioning_plan_t *planned,
    uint16_t measured_turn_angle_deg_x10,
    s5_positioning_plan_t *adjusted,
    const char *segment_name
)
{
    uint16_t measured_sin;
    uint32_t required_distance;

    if (planned == 0 || adjusted == 0 || segment_name == 0) return;
    *adjusted = *planned;
    if (measured_turn_angle_deg_x10 == 0U ||
        measured_turn_angle_deg_x10 >= 900U ||
        planned->lateral_offset_cm_x10 == 0U) {
        return;
    }
    measured_sin = bench_sin_q1000_for_angle(measured_turn_angle_deg_x10);
    if (measured_sin == 0U) return;

    /* A diagonal segment cannot preserve both projections at a new angle.
     * Prioritize the planned lateral offset to avoid overshooting the path. */
    required_distance =
        ((uint32_t)planned->lateral_offset_cm_x10 * 1000U +
            measured_sin - 1U) / measured_sin;
    if (required_distance > UINT16_MAX) return;
    adjusted->advance_distance_cm_x10 = (uint16_t)required_distance;
    tm_printf((UB *)"[BENCH] turn estimate: planned=%u.%u deg "
        "encoder=%u.%u deg; %s diagonal=%u.%u->%u.%u cm for "
        "lateral-offset=%u.%u cm\n",
        (UINT)(planned->turn_angle_deg_x10 / 10U),
        (UINT)(planned->turn_angle_deg_x10 % 10U),
        (UINT)(measured_turn_angle_deg_x10 / 10U),
        (UINT)(measured_turn_angle_deg_x10 % 10U),
        (UB *)segment_name,
        (UINT)(planned->advance_distance_cm_x10 / 10U),
        (UINT)(planned->advance_distance_cm_x10 % 10U),
        (UINT)(adjusted->advance_distance_cm_x10 / 10U),
        (UINT)(adjusted->advance_distance_cm_x10 % 10U),
        (UINT)(planned->lateral_offset_cm_x10 / 10U),
        (UINT)(planned->lateral_offset_cm_x10 % 10U));
}

static motion_status_t bench_correct_offset_heading(
    s5_obstacle_direction_t direction,
    const motion_feedback_t *initial_turn_feedback,
    const motion_feedback_t *counterturn_feedback,
    const char *correction_segment_name
)
{
    uint16_t initial_angle_deg_x10;
    uint16_t counterturn_angle_deg_x10;
    uint16_t correction_deg_x10;
    motion_command_t correction_command;

    initial_angle_deg_x10 = bench_measured_turn_angle_deg_x10(
        initial_turn_feedback, direction);
    counterturn_angle_deg_x10 = bench_measured_turn_angle_deg_x10(
        counterturn_feedback,
        direction == S5_DIRECTION_LEFT ? S5_DIRECTION_RIGHT :
            S5_DIRECTION_LEFT);

    tm_printf((UB *)"[BENCH] encoder-estimated turns: initial=%u.%u deg "
        "counterturn=%u.%u deg\n",
        (UINT)(initial_angle_deg_x10 / 10U),
        (UINT)(initial_angle_deg_x10 % 10U),
        (UINT)(counterturn_angle_deg_x10 / 10U),
        (UINT)(counterturn_angle_deg_x10 % 10U));

    if (initial_angle_deg_x10 >= counterturn_angle_deg_x10) {
        correction_deg_x10 = (uint16_t)(initial_angle_deg_x10 -
            counterturn_angle_deg_x10);
        correction_command = direction == S5_DIRECTION_LEFT
            ? CMD_RIGHT : CMD_LEFT;
    } else {
        correction_deg_x10 = (uint16_t)(counterturn_angle_deg_x10 -
            initial_angle_deg_x10);
        correction_command = direction == S5_DIRECTION_LEFT
            ? CMD_LEFT : CMD_RIGHT;
    }

    if (correction_deg_x10 < BENCH_TURN_CORRECTION_MIN_DEG_X10) {
        tm_printf((UB *)"[BENCH] encoder turn balance within tolerance; "
            "no heading correction\n");
        return MOTION_OK;
    }
    if (correction_deg_x10 > BENCH_TURN_CORRECTION_MAX_DEG_X10) {
        correction_deg_x10 = BENCH_TURN_CORRECTION_MAX_DEG_X10;
    }

    tm_printf((UB *)"[BENCH] heading correction: %s %u.%u deg\n",
        correction_command == CMD_LEFT ? (UB *)"LEFT" : (UB *)"RIGHT",
        (UINT)(correction_deg_x10 / 10U),
        (UINT)(correction_deg_x10 % 10U));
    return bench_execute_bounded_command(
        correction_command,
        correction_deg_x10,
        correction_segment_name,
        true);
}

static motion_status_t bench_execute_offset_stage(
    s5_obstacle_direction_t direction,
    uint16_t turn_angle_deg_x10,
    const s5_positioning_plan_t *plan
)
{
    motion_status_t status;
    motion_command_t initial_turn;
    motion_command_t return_turn;
    motion_feedback_t initial_turn_feedback;
    motion_feedback_t counterturn_feedback;
    s5_positioning_plan_t adjusted_plan;
    uint16_t measured_initial_turn_deg_x10;

    if (plan == 0 || plan->valid == 0U ||
        (direction != S5_DIRECTION_LEFT &&
         direction != S5_DIRECTION_RIGHT) ||
        plan->direction != direction ||
        plan->turn_angle_deg_x10 != turn_angle_deg_x10 ||
        plan->straighten_angle_deg_x10 != turn_angle_deg_x10 ||
        plan->advance_distance_cm_x10 == 0U ||
        plan->advance_distance_cm_x10 >
            BENCH_OBSTACLE_OFFSET_MAX_CM_X10) {
        tm_printf((UB *)"[BENCH] offset stage rejected: invalid plan\n");
        return MOTION_INVALID_PARAM;
    }

    initial_turn = direction == S5_DIRECTION_LEFT ? CMD_LEFT : CMD_RIGHT;
    return_turn = direction == S5_DIRECTION_LEFT ? CMD_RIGHT : CMD_LEFT;
    bench_publish_obstacle_status(S5_TELEMETRY_STATUS_OFFSET);
    tm_printf((UB *)"[BENCH] offset stage: turn=%u.%u deg forward=%u.%u cm "
        "then counterturn; stop for inspection; no live scan during moves\n",
        (UINT)(turn_angle_deg_x10 / 10U),
        (UINT)(turn_angle_deg_x10 % 10U),
        (UINT)(plan->advance_distance_cm_x10 / 10U),
        (UINT)(plan->advance_distance_cm_x10 % 10U));

    status = bench_execute_bounded_command(
        initial_turn,
        turn_angle_deg_x10,
        "offset turn",
        true);
    if (status != MOTION_OK) {
        bench_publish_obstacle_status(S5_TELEMETRY_STATUS_STOPPED);
        return status;
    }
    initial_turn_feedback = motion_get_feedback();
    measured_initial_turn_deg_x10 = bench_measured_turn_angle_deg_x10(
        &initial_turn_feedback, direction);
    bench_adjust_forward_for_measured_turn(
        plan, measured_initial_turn_deg_x10, &adjusted_plan, "offset");
    if (adjusted_plan.advance_distance_cm_x10 == 0U ||
        adjusted_plan.advance_distance_cm_x10 >
            BENCH_OBSTACLE_OFFSET_MAX_CM_X10) {
        tm_printf((UB *)"[BENCH] measured offset turn requires diagonal "
            "distance=%u.%u cm outside limit; remain stopped\n",
            (UINT)(adjusted_plan.advance_distance_cm_x10 / 10U),
            (UINT)(adjusted_plan.advance_distance_cm_x10 % 10U));
        bench_publish_obstacle_status(S5_TELEMETRY_STATUS_STOPPED);
        return MOTION_INVALID_PARAM;
    }

    status = bench_execute_bounded_command(
        CMD_FORWARD,
        adjusted_plan.advance_distance_cm_x10,
        "offset forward",
        true);
    if (status != MOTION_OK) {
        bench_publish_obstacle_status(S5_TELEMETRY_STATUS_STOPPED);
        return status;
    }

    status = bench_execute_bounded_command(
        return_turn,
        plan->straighten_angle_deg_x10,
        "offset counterturn",
        true);
    if (status != MOTION_OK) {
        bench_publish_obstacle_status(S5_TELEMETRY_STATUS_STOPPED);
        return status;
    }
    counterturn_feedback = motion_get_feedback();

    status = bench_correct_offset_heading(
        direction,
        &initial_turn_feedback,
        &counterturn_feedback,
        "offset heading correction");
    if (status != MOTION_OK) {
        bench_publish_obstacle_status(S5_TELEMETRY_STATUS_STOPPED);
        return status;
    }

    tm_printf((UB *)"[BENCH] offset stage complete; beginning clearance "
        "checks; bypass is not complete\n");
    /* Keep the return adjustment based on the scan plan, not the adjusted
     * offset distance, so measured-turn compensation is not compounded. */
    return bench_execute_clearance_stage(direction, plan);
}

static motion_status_t bench_execute_return_to_path(
    s5_obstacle_direction_t bypass_direction,
    const s5_positioning_plan_t *plan
)
{
    motion_status_t status;
    s5_obstacle_direction_t return_direction;
    motion_command_t return_turn;
    motion_command_t straighten_turn;
    motion_feedback_t return_turn_feedback;
    motion_feedback_t straighten_feedback;
    s5_positioning_plan_t adjusted_plan;
    uint16_t measured_return_turn_deg_x10;

    if (plan == 0 || plan->valid == 0U ||
        (bypass_direction != S5_DIRECTION_LEFT &&
         bypass_direction != S5_DIRECTION_RIGHT) ||
        plan->direction != bypass_direction ||
        plan->turn_angle_deg_x10 == 0U ||
        plan->advance_distance_cm_x10 == 0U) {
        tm_printf((UB *)"[BENCH] return-to-path rejected: invalid plan\n");
        return MOTION_INVALID_PARAM;
    }

    return_direction = bypass_direction == S5_DIRECTION_LEFT
        ? S5_DIRECTION_RIGHT : S5_DIRECTION_LEFT;
    return_turn = return_direction == S5_DIRECTION_LEFT
        ? CMD_LEFT : CMD_RIGHT;
    straighten_turn = return_direction == S5_DIRECTION_LEFT
        ? CMD_RIGHT : CMD_LEFT;

    tm_printf((UB *)"[BENCH] return-to-path: turn=%u.%u deg forward=%u.%u cm "
        "then counterturn; no live scan during moves\n",
        (UINT)(plan->turn_angle_deg_x10 / 10U),
        (UINT)(plan->turn_angle_deg_x10 % 10U),
        (UINT)(plan->advance_distance_cm_x10 / 10U),
        (UINT)(plan->advance_distance_cm_x10 % 10U));
    bench_publish_obstacle_status(S5_TELEMETRY_STATUS_RETURNING);

    status = bench_execute_bounded_command(
        return_turn,
        plan->turn_angle_deg_x10,
        "return turn",
        true);
    if (status != MOTION_OK) {
        bench_publish_obstacle_status(S5_TELEMETRY_STATUS_STOPPED);
        return status;
    }
    return_turn_feedback = motion_get_feedback();
    measured_return_turn_deg_x10 = bench_measured_turn_angle_deg_x10(
        &return_turn_feedback, return_direction);
    bench_adjust_forward_for_measured_turn(
        plan, measured_return_turn_deg_x10, &adjusted_plan, "return");
    if (adjusted_plan.advance_distance_cm_x10 >
        BENCH_OBSTACLE_OFFSET_MAX_CM_X10) {
        tm_printf((UB *)"[BENCH] measured return turn requires forward "
            "distance=%u.%u cm above limit; remain stopped\n",
            (UINT)(adjusted_plan.advance_distance_cm_x10 / 10U),
            (UINT)(adjusted_plan.advance_distance_cm_x10 % 10U));
        bench_publish_obstacle_status(S5_TELEMETRY_STATUS_STOPPED);
        return MOTION_INVALID_PARAM;
    }

    status = bench_execute_bounded_command(
        CMD_FORWARD,
        adjusted_plan.advance_distance_cm_x10,
        "return forward",
        true);
    if (status != MOTION_OK) {
        bench_publish_obstacle_status(S5_TELEMETRY_STATUS_STOPPED);
        return status;
    }

    status = bench_execute_bounded_command(
        straighten_turn,
        plan->straighten_angle_deg_x10,
        "return counterturn",
        true);
    if (status != MOTION_OK) {
        bench_publish_obstacle_status(S5_TELEMETRY_STATUS_STOPPED);
        return status;
    }
    straighten_feedback = motion_get_feedback();

    status = bench_correct_offset_heading(
        return_direction,
        &return_turn_feedback,
        &straighten_feedback,
        "return heading correction");
    if (status != MOTION_OK) {
        bench_publish_obstacle_status(S5_TELEMETRY_STATUS_STOPPED);
        return status;
    }

#if TM_REST_SERVER && APP_REMOTE_DRIVE_TEST
    if (robot_auto_running) robot_auto_returned = true;
#endif
    tm_printf((UB *)"[BENCH] return-to-path complete; motors stopped\n");
    bench_publish_obstacle_status(S5_TELEMETRY_STATUS_IDLE);
    return MOTION_OK;
}

static motion_status_t bench_execute_clearance_stage(
    s5_obstacle_direction_t bypass_direction,
    const s5_positioning_plan_t *plan
)
{
    uint16_t advanced_cm_x10 = 0U;
    uint16_t verification_remaining_cm_x10;
    uint8_t consecutive_clear_scans = 0U;
    uint8_t consecutive_unobserved_scans = 0U;
    uint8_t unobserved_safety_steps = 0U;
    bool vehicle_length_verification_done = false;
    s5_clearance_scan_result_t scan_result;
    s5_clearance_edge_observation_t edge_observation;
    motion_status_t status;
    ER scan_error;

    bench_publish_obstacle_status(S5_TELEMETRY_STATUS_VERIFYING);
    tm_printf((UB *)"[BENCH] clearance stage: stopped scans; present-step="
        "%u.%u cm; unobserved-confirm initial=%u after-step=%u; "
        "safety-steps=%u; "
        "verification=%u.%u cm; "
        "limit=%u.%u cm\n",
        (UINT)(BENCH_CLEARANCE_STEP_CM_X10 / 10U),
        (UINT)(BENCH_CLEARANCE_STEP_CM_X10 % 10U),
        (UINT)BENCH_CLEARANCE_UNOBSERVED_CONFIRM_SCANS,
        (UINT)BENCH_CLEARANCE_UNOBSERVED_POST_STEP_CONFIRM_SCANS,
        (UINT)BENCH_CLEARANCE_UNOBSERVED_SAFETY_STEPS,
        (UINT)(BENCH_CLEARANCE_INITIAL_VERIFY_CM_X10 / 10U),
        (UINT)(BENCH_CLEARANCE_INITIAL_VERIFY_CM_X10 % 10U),
        (UINT)(BENCH_CLEARANCE_MAX_CM_X10 / 10U),
        (UINT)(BENCH_CLEARANCE_MAX_CM_X10 % 10U));

    while (1) {
        scan_result = S5_CLEARANCE_RESULT_PRESENT;
        if (vehicle_length_verification_done) {
            scan_error = s5_scan_forward_clearance(&scan_result);
        } else {
            scan_error = s5_scan_obstacle_clearance(
                bypass_direction, &scan_result);
        }
        if (scan_error != E_OK) {
            ER stop_error = motor_stop_all();
            bench_publish_obstacle_status(S5_TELEMETRY_STATUS_STOPPED);
            tm_printf((UB *)"[BENCH] clearance scan failed: %d; "
                "remain stopped (motor stop=%d)\n",
                (INT)scan_error, (INT)stop_error);
            return MOTION_FAULTED;
        }

        if (scan_result == S5_CLEARANCE_RESULT_FORWARD_BLOCKED) {
            bench_publish_obstacle_status(S5_TELEMETRY_STATUS_STOPPED);
            tm_printf((UB *)"[BENCH] forward path blocked; "
                "clearance stage ends with car stopped\n");
            return MOTION_OK;
        }
        if (scan_result == S5_CLEARANCE_RESULT_UNOBSERVED) {
            uint8_t required_unobserved_scans;

            if (vehicle_length_verification_done) {
                ER stop_error = motor_stop_all();
                bench_publish_obstacle_status(
                    S5_TELEMETRY_STATUS_STOPPED);
                tm_printf((UB *)"[BENCH] unexpected side-scan result after "
                    "vehicle-length verification; remain stopped "
                    "(motor stop=%d)\n", (INT)stop_error);
                return MOTION_FAULTED;
            }
            consecutive_clear_scans = 0U;
            consecutive_unobserved_scans++;
            required_unobserved_scans =
                unobserved_safety_steps == 0U
                    ? BENCH_CLEARANCE_UNOBSERVED_CONFIRM_SCANS
                    : BENCH_CLEARANCE_UNOBSERVED_POST_STEP_CONFIRM_SCANS;
            if (consecutive_unobserved_scans <
                required_unobserved_scans) {
                tm_printf((UB *)"[BENCH] side unobserved; forward path "
                    "clear; confirming scan %u/%u without moving\n",
                    (UINT)consecutive_unobserved_scans,
                    (UINT)required_unobserved_scans);
                continue;
            }
            if (unobserved_safety_steps <
                BENCH_CLEARANCE_UNOBSERVED_SAFETY_STEPS) {
                bench_publish_obstacle_status(
                    S5_TELEMETRY_STATUS_VERIFYING);
                status = bench_execute_bounded_command(
                    CMD_FORWARD,
                    BENCH_CLEARANCE_STEP_CM_X10,
                    "unobserved-side safety step",
                    true);
                if (status != MOTION_OK) {
                    bench_publish_obstacle_status(
                        S5_TELEMETRY_STATUS_STOPPED);
                    return status;
                }
                advanced_cm_x10 = (uint16_t)(advanced_cm_x10 +
                    BENCH_CLEARANCE_STEP_CM_X10);
                unobserved_safety_steps++;
                consecutive_unobserved_scans = 0U;
                tm_printf((UB *)"[BENCH] side unobserved; safety step "
                    "%u/%u complete; rescanning before next advance\n",
                    (UINT)unobserved_safety_steps,
                    (UINT)BENCH_CLEARANCE_UNOBSERVED_SAFETY_STEPS);
                continue;
            }
            verification_remaining_cm_x10 =
                BENCH_CLEARANCE_INITIAL_VERIFY_CM_X10;
            if ((uint32_t)advanced_cm_x10 +
                verification_remaining_cm_x10 >
                BENCH_CLEARANCE_MAX_CM_X10) {
                verification_remaining_cm_x10 = (uint16_t)(
                    BENCH_CLEARANCE_MAX_CM_X10 - advanced_cm_x10);
            }
            if (verification_remaining_cm_x10 == 0U) {
                bench_publish_obstacle_status(
                    S5_TELEMETRY_STATUS_STOPPED);
                tm_printf((UB *)"[BENCH] side remained unobserved at "
                    "clearance distance limit; car remains stopped\n");
                return MOTION_OK;
            }
            tm_printf((UB *)"[BENCH] side unobserved on %u scans; "
                "forward path clear; advancing %u.%u cm for "
                "vehicle-length verification\n",
                (UINT)consecutive_unobserved_scans,
                (UINT)(verification_remaining_cm_x10 / 10U),
                (UINT)(verification_remaining_cm_x10 % 10U));
            bench_publish_obstacle_status(
                S5_TELEMETRY_STATUS_VERIFYING);
            status = bench_execute_bounded_command(
                CMD_FORWARD,
                verification_remaining_cm_x10,
                "unobserved-side vehicle-length verification",
                true);
            if (status != MOTION_OK) {
                bench_publish_obstacle_status(
                    S5_TELEMETRY_STATUS_STOPPED);
                return status;
            }
            advanced_cm_x10 = (uint16_t)(advanced_cm_x10 +
                verification_remaining_cm_x10);
            vehicle_length_verification_done = true;
            consecutive_unobserved_scans = 0U;
            continue;
        }
        if (scan_result == S5_CLEARANCE_RESULT_CLEAR) {
            if (advanced_cm_x10 < BENCH_CLEARANCE_INITIAL_VERIFY_CM_X10) {
                /*
                 * Require two stopped clear scans before committing to the
                 * vehicle-length verification advance.  This prevents one
                 * missed side return from skipping the 4 cm observation loop.
                 */
                consecutive_clear_scans++;
                if (consecutive_clear_scans <
                    BENCH_CLEARANCE_REQUIRED_CLEAR_SCANS) {
                    tm_printf((UB *)"[BENCH] first clear side scan; "
                        "confirming without moving\n");
                    continue;
                }
                consecutive_clear_scans = 0U;
                verification_remaining_cm_x10 =
                    (uint16_t)(BENCH_CLEARANCE_INITIAL_VERIFY_CM_X10 -
                    advanced_cm_x10);
                if ((uint32_t)advanced_cm_x10 +
                    verification_remaining_cm_x10 >
                    BENCH_CLEARANCE_MAX_CM_X10) {
                    verification_remaining_cm_x10 =
                        (uint16_t)(BENCH_CLEARANCE_MAX_CM_X10 -
                        advanced_cm_x10);
                }
                tm_printf((UB *)"[BENCH] side clear; advancing %u.%u cm "
                    "for vehicle-length verification\n",
                    (UINT)(verification_remaining_cm_x10 / 10U),
                    (UINT)(verification_remaining_cm_x10 % 10U));
                bench_publish_obstacle_status(
                    S5_TELEMETRY_STATUS_VERIFYING);
                status = bench_execute_bounded_command(
                    CMD_FORWARD,
                    verification_remaining_cm_x10,
                    "clearance verification advance",
                    true);
                if (status != MOTION_OK) {
                    bench_publish_obstacle_status(
                        S5_TELEMETRY_STATUS_STOPPED);
                    return status;
                }
                advanced_cm_x10 = (uint16_t)(advanced_cm_x10 +
                    verification_remaining_cm_x10);
                vehicle_length_verification_done = true;
                continue;
            }
            consecutive_clear_scans++;
            if (consecutive_clear_scans >=
                BENCH_CLEARANCE_REQUIRED_CLEAR_SCANS) {
                tm_printf((UB *)"[BENCH] obstacle clear on two scans; "
                    "starting return-to-path maneuver\n");
                return bench_execute_return_to_path(
                    bypass_direction, plan);
            }
            tm_printf((UB *)"[BENCH] first clear scan; confirming "
                "without moving\n");
            continue;
        }
        if (scan_result == S5_CLEARANCE_RESULT_FORWARD_CLEAR) {
            consecutive_unobserved_scans = 0U;
            consecutive_clear_scans++;
            if (consecutive_clear_scans >=
                BENCH_CLEARANCE_REQUIRED_CLEAR_SCANS) {
                tm_printf((UB *)"[BENCH] forward path clear on %u "
                    "stopped checks after vehicle-length verification; "
                    "starting return-to-path maneuver\n",
                    (UINT)consecutive_clear_scans);
                return bench_execute_return_to_path(
                    bypass_direction, plan);
            }
            tm_printf((UB *)"[BENCH] first forward-only check clear after "
                "vehicle-length verification; confirming while stopped\n");
            continue;
        }

        consecutive_clear_scans = 0U;
        consecutive_unobserved_scans = 0U;
        if (advanced_cm_x10 >= BENCH_CLEARANCE_MAX_CM_X10) {
            bench_publish_obstacle_status(S5_TELEMETRY_STATUS_STOPPED);
            tm_printf((UB *)"[BENCH] clearance distance limit reached; "
                "obstacle still detected; car remains stopped\n");
            return MOTION_OK;
        }

        {
            uint16_t clearance_step_cm_x10;

            if (s5_get_clearance_edge_observation(&edge_observation) != E_OK) {
                clearance_step_cm_x10 = BENCH_CLEARANCE_STEP_CM_X10;
                tm_printf((UB *)"[BENCH] adaptive edge observation unavailable; "
                    "using %u.%u cm step\n",
                    (UINT)(clearance_step_cm_x10 / 10U),
                    (UINT)(clearance_step_cm_x10 % 10U));
            } else {
                clearance_step_cm_x10 = bench_adaptive_clearance_step(
                    &edge_observation);
                tm_printf((UB *)"[BENCH] adaptive edge tracking: near=%u "
                    "run=%u edge-found=%u edge-pulse=%u evidence-confidence=%u "
                    "obstacle=%s next-step=%u.%u cm\n",
                    (UINT)edge_observation.side_near_count,
                    (UINT)edge_observation.side_max_near_run,
                    (UINT)edge_observation.edge_found,
                    (UINT)edge_observation.edge_pulse_us,
                    (UINT)edge_observation.edge_confidence,
                    edge_observation.obstacle_detected != 0U
                        ? (UB *)"PRESENT" : (UB *)"CLEAR",
                    (UINT)(clearance_step_cm_x10 / 10U),
                    (UINT)(clearance_step_cm_x10 % 10U));
            }

            if ((uint32_t)advanced_cm_x10 + clearance_step_cm_x10 >
                BENCH_CLEARANCE_MAX_CM_X10) {
                clearance_step_cm_x10 = (uint16_t)(
                    BENCH_CLEARANCE_MAX_CM_X10 - advanced_cm_x10);
            }
            if (clearance_step_cm_x10 == 0U) {
                bench_publish_obstacle_status(S5_TELEMETRY_STATUS_STOPPED);
                tm_printf((UB *)"[BENCH] clearance distance limit reached; "
                    "obstacle still detected; car remains stopped\n");
                return MOTION_OK;
            }

            bench_publish_obstacle_status(S5_TELEMETRY_STATUS_VERIFYING);
            status = bench_execute_bounded_command(
                CMD_FORWARD,
                clearance_step_cm_x10,
                "clearance step",
                true);
            if (status != MOTION_OK) {
                bench_publish_obstacle_status(
                    S5_TELEMETRY_STATUS_STOPPED);
                return status;
            }
            advanced_cm_x10 = (uint16_t)(advanced_cm_x10 +
                clearance_step_cm_x10);
        }
    }
}

#if TM_REST_SERVER && APP_REMOTE_DRIVE_TEST
/* Board-specific hard-iron offsets in gauss. Defaults use the installed
 * car sensor's raw relative heading until measured offsets are available. */
#ifndef ROBOT_CAR_MAG_X_OFFSET_G
#define ROBOT_CAR_MAG_X_OFFSET_G 0.0f
#endif
#ifndef ROBOT_CAR_MAG_Y_OFFSET_G
#define ROBOT_CAR_MAG_Y_OFFSET_G 0.0f
#endif
#ifndef ROBOT_CAR_MAG_CLOCKWISE_SIGN
#define ROBOT_CAR_MAG_CLOCKWISE_SIGN 1
#endif

static bool robot_auto_read_heading_once(uint16_t *heading)
{
    extern float atan2f(float y, float x);
    float x, y, z;
    float degrees;

    /* Pico #2's installed sensor is used as a compass. Relative
     * horizontal heading assumes a level chassis during the run. */
    if (!imu_magn_read(&x, &y, &z)) return false;

    x -= ROBOT_CAR_MAG_X_OFFSET_G;
    y -= ROBOT_CAR_MAG_Y_OFFSET_G;
    if (x * x + y * y < 0.0025f) return false;
    degrees = atan2f(y, x) * 57.2957795f;
    if (degrees < 0.0f) degrees += 360.0f;
    *heading = (uint16_t)(degrees * 10.0f) % 3600U;
    return true;
}

/* Accept a heading only when two consecutive valid magnetometer samples
 * agree.  The driver rejects stale/locked samples; short bounded retries
 * let the sensor release LOCK and acquire a fresh conversion. */
static bool robot_auto_read_heading(uint16_t *heading)
{
    uint16_t previous = 0U;
    bool have_previous = false;
    if (!heading) return false;
    for (unsigned attempt = 0U; attempt < 6U; ++attempt) {
        uint16_t current;
        if (!robot_auto_poll()) return false;
        if (robot_auto_read_heading_once(&current)) {
            if (have_previous) {
                int32_t difference = (int32_t)current - (int32_t)previous;
                if (difference > 1800) difference -= 3600;
                if (difference < -1800) difference += 3600;
                if (difference >= -50 && difference <= 50) {
                    *heading = current;
                    return true;
                }
            }
            previous = current;
            have_previous = true;
        } else {
            have_previous = false;
        }
        if (tk_dly_tsk(100) != E_OK) return false;
    }
    tm_printf((UB*)"[AUTO HEADING] No two fresh, consistent compass samples\n");
    return false;
}

static bool robot_auto_wait(unsigned milliseconds)
{
    for (unsigned elapsed = 0; elapsed < milliseconds; elapsed += 10U) {
        if (!robot_auto_poll() || tk_dly_tsk(10) != E_OK) return false;
    }
    return robot_auto_poll();
}

/* Preserve the original reference, but close the loop using fresh compass
 * readings after each short encoder-controlled turn. These are deliberately
 * tight bounds: a wrong turn, unreliable sensor or motion failure stops AUTO.
 * The initial small probe checks the sign against real magnetometer feedback. */
#define ROBOT_HEADING_TOLERANCE_X10        (50)  /* 5 degrees */
#define ROBOT_HEADING_MAX_INITIAL_X10      (500) /* 50 degrees (was 35: normal runs return 33-36 deg off, 24 Nov) */
#define ROBOT_HEADING_MAX_TOTAL_TURN_X10   (500) /* 50 degrees, so the budget covers the larger start */
#define ROBOT_HEADING_STEP_X10             (50)  /* 5 degrees */
#define ROBOT_HEADING_PROBE_X10            (30)  /* 3 degrees */
#define ROBOT_HEADING_MAX_CORRECTIONS      (10U)
/* Turns execute in whole mm of wheel arc (1 mm ~= 1.04 deg, rounded to
 * nearest); below ~0.5 deg the arc is 0 mm and the turn is rejected.
 * 2.0 deg -> 2 mm -> ~2.1 deg actual. */
#define ROBOT_HEADING_MIN_STEP_X10         (20)

static bool robot_auto_restore_heading(const ROBOT_MODE_SM *control,
                                       uint16_t reference)
{
    int32_t previous_error = -1;
    uint16_t total_turn_x10 = 0U;
    uint16_t last_step = 0U;

    for (unsigned attempt = 0U; attempt <= ROBOT_HEADING_MAX_CORRECTIONS;
         ++attempt) {
        robot_heading_tracker_t tracker;
        uint16_t sample;
        int32_t delta, magnitude;
        uint16_t step;
        motion_command_t turn;

        if (!robot_auto_wait(200) || !robot_auto_read_heading(&sample) ||
            !robot_auto_heading_is_owner(control) ||
            !robot_heading_zero(&tracker, reference) ||
            !robot_heading_update(&tracker, sample))
            return false;

        delta = tracker.cumulative_turn_x10;
        magnitude = delta < 0 ? -delta : delta;
        robot_publish_heading_error(delta);
        tm_printf((UB*)"[AUTO HEADING] reference=%u measured=%u error=%d (0.1 deg) correction=%u.%u deg\n",
                  (unsigned)reference, (unsigned)sample, (int)delta,
                  (unsigned)(total_turn_x10 / 10U),
                  (unsigned)(total_turn_x10 % 10U));

        if (magnitude <= ROBOT_HEADING_TOLERANCE_X10) {
            tm_printf((UB*)"[AUTO HEADING] Alignment verified; AUTO may resume\n");
            return true;
        }
        if (attempt == 0U && magnitude > ROBOT_HEADING_MAX_INITIAL_X10) {
            tm_printf((UB*)"[AUTO HEADING] Initial error exceeds safe correction envelope; STOP\n");
            return false;
        }
        /* An actual turn that did not reduce the compass error might mean
         * sign inversion, wheel slip or magnetic interference. Never chain
         * more motor commands on this evidence. Skipped after a minimum-size
         * step: a ~2 deg turn is within compass noise (samples may differ
         * by up to 5 deg), and the direction is re-derived from the error
         * sign every pass, so the 50 deg total budget
         * (ROBOT_HEADING_MAX_TOTAL_TURN_X10) still bounds it. */
        if (previous_error >= 0 && last_step > ROBOT_HEADING_MIN_STEP_X10 &&
            magnitude >= previous_error) {
            tm_printf((UB*)"[AUTO HEADING] Error did not improve after turn; STOP (check compass axis/sign)\n");
            return false;
        }
        if (attempt == ROBOT_HEADING_MAX_CORRECTIONS ||
            total_turn_x10 >= ROBOT_HEADING_MAX_TOTAL_TURN_X10) {
            tm_printf((UB*)"[AUTO HEADING] Correction budget exhausted; STOP\n");
            return false;
        }

        step = (uint16_t)(magnitude - ROBOT_HEADING_TOLERANCE_X10);
        if (step > ROBOT_HEADING_STEP_X10)
            step = ROBOT_HEADING_STEP_X10;
        if (attempt == 0U && step > ROBOT_HEADING_PROBE_X10)
            step = ROBOT_HEADING_PROBE_X10;
        /* Never request a turn too small to execute: error - tolerance can
         * be 0.1-0.4 deg, whose wheel arc rounds to 0 mm and turn_left/right
         * reject it (seen: error=53 -> 0.3 deg -> rejected -> Incomplete). */
        if (step < ROBOT_HEADING_MIN_STEP_X10)
            step = ROBOT_HEADING_MIN_STEP_X10;
        if ((uint16_t)(ROBOT_HEADING_MAX_TOTAL_TURN_X10 - total_turn_x10) <
                ROBOT_HEADING_MIN_STEP_X10) {
            tm_printf((UB*)"[AUTO HEADING] Correction budget exhausted; STOP\n");
            return false;
        }
        if (step > ROBOT_HEADING_MAX_TOTAL_TURN_X10 - total_turn_x10)
            step = ROBOT_HEADING_MAX_TOTAL_TURN_X10 - total_turn_x10;

        turn = delta * ROBOT_CAR_MAG_CLOCKWISE_SIGN > 0
            ? CMD_LEFT : CMD_RIGHT;
        tm_printf((UB*)"[AUTO HEADING] correction step=%u.%u deg direction=%s\n",
                  (unsigned)(step / 10U), (unsigned)(step % 10U),
                  turn == CMD_LEFT ? (UB*)"LEFT" : (UB*)"RIGHT");
        previous_error = magnitude;
        last_step = step;
        if (bench_execute_bounded_command(turn, step,
                "compass correction", true) != MOTION_OK)
            return false;
        total_turn_x10 = (uint16_t)(total_turn_x10 + step);
    }
    return false;
}

static bool robot_auto_approach(uint16_t distance_x10, UINT *requests)
{
    uint16_t front;
    for (unsigned i = 0; i < 500U; ++i) {
        if (!robot_auto_poll() || !robot_auto_approach_ok(requests))
            return false;
        if (*requests & S5_STOP_REQUEST_OBSTACLE) return true;
        if (s5_get_latest_forward_distance(&front) == E_OK) {
            robot_auto_approaching = true;
            motion_set_base_speed(BENCH_APPROACH_CRAWL_SPEED_CMS);
            motion_status_t status = bench_execute_bounded_command(
                CMD_FORWARD, distance_x10, "AUTO approach", false);
            robot_auto_approaching = false;
            return status == MOTION_OK && robot_auto_approach_ok(requests);
        }
        if (tk_dly_tsk(10) != E_OK) return false;
    }
    return false;
}

static bool robot_auto_bypass(const ROBOT_MODE_SM *control)
{
    UINT flags = 0U;
    uint8_t ids[3];
    uint16_t heading, angle;
    s5_obstacle_direction_t direction;
    s5_positioning_plan_t plan;

    /* Bypass distance and result are measured from here (the obstacle
     * stop) to the end of robot_auto_run(). */
    robot_bypass_begin();
    if (motor_stop_all() != E_OK ||
        tk_set_flg(s5_stop_events, S5_STOP_ACKNOWLEDGED) != E_OK)
        return false;

    /* Dense scans include refinement, a possible opposite-side rescan,
     * and servo recentering. Stay stopped and keep polling commands. */
    const UINT ready = S5_DIRECTION_RESULT_READY | S5_STOP_REQUEST_SENSOR_FAULT;
    SYSTIM scan_started, now;
    if (tk_get_otm(&scan_started) != E_OK) return false;
    for (;;) {
        if (!robot_auto_poll() || tk_get_otm(&now) != E_OK) return false;
        if ((UW)(now.lo - scan_started.lo) >= 60000U) {
            tm_printf((UB*)"[AUTO] Bypass plan wait timed out; remaining stopped\n");
            robot_bypass_fail(WIFI_BYPASS_NO_PLAN);
            return false;
        }
        ER error = tk_wai_flg(s5_stop_events, ready, TWF_ORW, &flags, 10);
        if (error == E_OK) break;
        if (error != E_TMOUT) {
            tm_printf((UB*)"[AUTO] Bypass plan wait error=%d\n", (int)error);
            robot_bypass_fail(WIFI_BYPASS_NO_PLAN);
            return false;
        }
    }

    /* Preference bits describe the initial scan hint. The scanner can
     * verify a different side or find a plan with no initial preference. */
    if ((flags & S5_STOP_REQUEST_SENSOR_FAULT) ||
        !(flags & S5_DIRECTION_RESULT_READY) ||
        s5_get_turn_candidate(&direction, &angle) != E_OK ||
        s5_get_positioning_plan(&plan) != E_OK ||
        !plan.valid ||
        (direction != S5_DIRECTION_LEFT && direction != S5_DIRECTION_RIGHT) ||
        plan.direction != direction || plan.turn_angle_deg_x10 != angle ||
        plan.straighten_angle_deg_x10 != angle ||
        !plan.advance_distance_cm_x10 ||
        plan.advance_distance_cm_x10 > BENCH_OBSTACLE_OFFSET_MAX_CM_X10) {
        tm_printf((UB*)"[AUTO] No verified bypass plan; remaining stopped\n");
        robot_bypass_fail(WIFI_BYPASS_NO_PLAN);
        return false;
    }

    if (!robot_auto_poll()) return false;
    tm_printf((UB*)"[AUTO] Accepted %s bypass plan; initializing compass\n",
              direction == S5_DIRECTION_LEFT ? "LEFT" : "RIGHT");
    (void)wifi_telemetry_publish(WIFI_TOPIC_BYPASS_SIDE,
        direction == S5_DIRECTION_LEFT ? WIFI_SIDE_LEFT : WIFI_SIDE_RIGHT);
    (void)wifi_telemetry_publish(WIFI_TOPIC_BYPASS_OFFSET_CM_X10,
        (INT)(plan.lateral_offset_cm_x10 > WIFI_MAX_BYPASS_OFFSET_CM_X10
              ? WIFI_MAX_BYPASS_OFFSET_CM_X10 : plan.lateral_offset_cm_x10));
    if (!imu_magn_begin() || !imu_magn_probe(ids) ||
        ids[0] != 0x48U || ids[1] != 0x34U || ids[2] != 0x33U) {
        tm_printf((UB*)"[AUTO HEADING] Magnetometer init/probe failed; bypass cancelled\n");
        robot_bypass_fail(WIFI_BYPASS_HEADING);
        return false;
    }
    if (!robot_auto_poll()) return false;
    tm_printf((UB*)"[AUTO HEADING] Magnetometer ready; waiting for sample\n");
    if (!robot_auto_wait(200)) return false;
    tm_printf((UB*)"[AUTO HEADING] Reading compass reference\n");
    if (!robot_auto_read_heading(&heading)) {
        tm_printf((UB*)"[AUTO HEADING] Invalid compass reading; bypass cancelled\n");
        robot_bypass_fail(WIFI_BYPASS_HEADING);
        return false;
    }
    if (!robot_auto_poll()) return false;
    tm_printf((UB*)"[AUTO HEADING] Reference=%u (0.1 deg)\n", (unsigned)heading);

    robot_auto_returned = false;
    motion_set_base_speed(BENCH_BYPASS_SPEED_CMS);
    if (bench_execute_offset_stage(direction, angle, &plan) != MOTION_OK ||
        !robot_auto_returned)
        return false;   /* a wheel stall is recorded where it happens */
    if (!robot_auto_restore_heading(control, heading)) {
        robot_bypass_fail(WIFI_BYPASS_HEADING);
        return false;
    }
    return true;
}

static bool robot_auto_close_scanner(void)
{
    for (unsigned i = 0; i < 100U; ++i) {
        ER error = s5_auto_cancel();
        if (error == E_OK) return true;
        if (error != E_BUSY || !robot_auto_wait(10)) return false;
    }
    return false;
}

static bool robot_auto_run(const ROBOT_MODE_SM *control, bool scanner_inherited)
{
    UINT requests = 0U;
    SYSTIM started;
    SYSTIM now;
    bool completed = false;

    if (tk_get_otm(&started) != E_OK) return false;
    robot_auto_started_ms = started.lo;
    robot_auto_running = true;
    robot_auto_control_fault = false;
    motion_init();

    if (scanner_inherited || s5_auto_start(robot_auto_poll) == E_OK) {
        tm_printf((UB*)"[AUTO] Integrated navigation: obstacle bypass and return\n");
        if (scanner_inherited) {
            /* MANUAL detected the obstacle and stopped the motors. Buddy 5
             * is already waiting for our ACK; skip a new approach segment. */
            if (robot_auto_poll() && robot_auto_bypass(control) &&
                robot_auto_close_scanner()) {
                completed = true;
                tm_printf((UB*)"[AUTO] Back on path; handing control to MANUAL\n");
            } else {
                tm_printf((UB*)"[AUTO] Takeover bypass/return incomplete; stopping\n");
            }
        } else {
        for (;;) {
            requests = 0U;
            if (tk_get_otm(&now) != E_OK) {
                robot_auto_control_fault = true;
                break;
            }
            if ((UW)(now.lo - robot_auto_started_ms) >= ROBOT_AUTO_RUN_LIMIT_MS) {
                /* A timeout is not a successful bypass: remain disarmed. */
                tm_printf((UB*)"[AUTO] run time limit reached\n");
                break;
            }
            if (!robot_auto_poll() || !robot_auto_approach(240U, &requests))
                break;

            /* Continue encoder-controlled forward segments until Buddy 5
             * requests an obstacle stop; then execute its existing bypass. */
            if ((requests & S5_STOP_REQUEST_OBSTACLE) == 0U)
                continue;

            tm_printf((UB*)"[AUTO] Obstacle: executing Buddy 5/Buddy 2 bypass\n");
            if (!robot_auto_bypass(control) ||
                !robot_auto_close_scanner()) {
                if (robot_auto_pending)
                    tm_printf((UB*)"[AUTO] Navigation cancelled by control command\n");
                else
                    tm_printf((UB*)"[AUTO] Bypass/return incomplete; stopping\n");
                break;
            }
            /* One obstacle is one AUTO takeover. Do not re-start the scanner
             * or drive another approach segment: return to the main task
             * for safe, stopped MANUAL handoff. */
            completed = true;
            tm_printf((UB*)"[AUTO] Back on path; handing control to MANUAL\n");
            break;
        }
        }
    } else {
        tm_printf((UB*)"[AUTO] Cannot start Buddy 5 scanner\n");
    }
    motion_stop();
    if ((motion_get_feedback().faults & MOTION_FAULT_MOTOR_IO) ||
        motor_stop_all() != E_OK)
        robot_auto_control_fault = true;
    /* Wait until Buddy 5 has exited before the main task can consume a
     * pending SET_MODE(MANUAL) and rearm the handheld-drive path. */
    if (!robot_auto_reap_scanner()) robot_auto_control_fault = true;
    robot_auto_running = false;
    robot_bypass_end(completed && !robot_auto_control_fault);
    return completed && !robot_auto_control_fault;
}
#endif

#if !APP_REMOTE_DRIVE_TEST
#if APP_TEST
static bench_result_t bench_run_servo_bearing_calibration(void)
{
    ER error;

    tm_printf((UB *)"[SERVO CAL] running Buddy 5 scan/planner self-tests\n");
    subsystem5_test();

    error = subsystem5_init();
    if (error != E_OK) {
        tm_printf((UB *)"[SERVO CAL] subsystem5_init failed: %d\n",
            (INT)error);
        return BENCH_KERNEL_ERROR;
    }

    error = subsystem5_calibrate_servo_bearing();
    return error == E_OK ? BENCH_COMPLETED : BENCH_KERNEL_ERROR;
}
#endif

/* Only the motion-owning task obtains feedback. WiFi receives a value copy.
 * This API takes a short mutex; it never waits for network transmission.
 * A failed publish is counted, without printing in the control loop.
 */
static void bench_publish_distance(const motion_feedback_t *feedback,
                                   UH *publish_errors)
{
#if BENCH_WIFI_ENABLE
    ER er = wifi_telemetry_publish(WIFI_TOPIC_DISTANCE_MM,
                                   (INT)feedback->distance_mm);
    if (er != E_OK && *publish_errors != 65535U) {
        (*publish_errors)++;
    }
#else
    (void)feedback;
    (void)publish_errors;
#endif
}

#endif /* !APP_REMOTE_DRIVE_TEST */

#endif /* !APP_WIFI_ONLY: reusable bench motion and obstacle helpers */

#if !APP_WIFI_ONLY && !APP_REMOTE_DRIVE_TEST

EXPORT INT usermain(void)
{
    ER er;
    motion_status_t status;
    motion_feedback_t feedback = {0};
    bench_result_t result = BENCH_NOT_RUN;
    bool motion_ready = false;
    bool wifi_ready = false;
    bool s5_started = false;
    bool s5_obstacle_acknowledged = false;
    bool obstacle_turn_handled = false;
    UH publish_errors = 0U;
    int16_t previous_left = 0;
    int16_t previous_right = 0;
    uint32_t approach_start_ms = 0U;
    uint32_t now_ms = 0U;
    uint32_t left_last_progress_ms = 0U;
    uint32_t right_last_progress_ms = 0U;
    uint32_t print_elapsed_ms = 0U;
    uint32_t telemetry_elapsed_ms = 0U;
    uint32_t start_wait_ms;
    UINT s5_requests;
    bool approach_crawl_speed_selected = false;

    er = motor_init();
    if (er != E_OK) {
        tm_printf((UB *)"[BENCH] motor_init failed: %d\n", (INT)er);
        result = BENCH_KERNEL_ERROR;
        goto stopped;
    }
    er = motor_stop_all();
    if (er != E_OK) {
        tm_printf((UB *)"[BENCH] initial motor stop failed: %d\n", (INT)er);
        result = BENCH_MOTION_FAULT;
        goto stopped;
    }
    er = encoder_init();
    if (er != E_OK) {
        tm_printf((UB *)"[BENCH] encoder_init failed: %d\n", (INT)er);
        result = BENCH_KERNEL_ERROR;
        goto stopped;
    }
    motion_init();
    motion_ready = true;
    motion_reset_encoders();
    status = motion_set_base_speed(BENCH_APPROACH_SPEED_CMS);
    if (status != MOTION_OK) {
        tm_printf((UB *)"[BENCH] initial speed setting failed: status=%u\n",
            (UINT)status);
        result = BENCH_COMMAND_REJECTED;
        goto stopped;
    }

#if APP_TEST
    result = bench_run_servo_bearing_calibration();
    goto stopped;
#endif

#if BENCH_WIFI_ENABLE
    er = subsystem1_init();
    if (er != E_OK) {
        tm_printf((UB *)"[BENCH] subsystem1_init failed: %d\n", (INT)er);
        result = BENCH_KERNEL_ERROR;
        goto stopped;
    }
    er = subsystem1_start();
    if (er != E_OK) {
        tm_printf((UB *)"[BENCH] subsystem1_start failed: %d\n", (INT)er);
        result = BENCH_KERNEL_ERROR;
        goto stopped;
    }
    wifi_ready = true;
#else
    tm_printf((UB *)"[WIFI] temporarily disabled for local serial bench; "
        "set BENCH_WIFI_ENABLE=1 for final integration\n");
#endif
    feedback = motion_get_feedback();
    bench_publish_distance(&feedback, &publish_errors);

#if BENCH_WIFI_ENABLE && BENCH_WIFI_START_GATE_ENABLE
    /* START GATE: Buddy 5's scan and the bench drive must not begin until
     * the car and the remote are talking to each other.  Motors are
     * already stopped (motor_stop_all above), so waiting here is safe.
     *
     * Gate 1: the car has joined WiFi, has an IP and its REST server is
     *         listening (wifi_get_state() == WIFI_LINK_CONNECTED).
     * Gate 2: the remote has sent START.  The remote only sends it once
     *         the car has answered it, so receiving START proves the link
     *         works in both directions.  PINGs are answered inside
     *         subsystem 1 and never reach wifi_command_poll().
     */
    {
        uint32_t gate_waited_ms = 0U;

        tm_printf((UB *)"[GATE] waiting for WiFi\n");
        while (wifi_get_state() != WIFI_LINK_CONNECTED) {
            if (gate_waited_ms % 5000U == 0U) {
                tm_printf((UB *)"[GATE] WiFi state=%u, waited %u s\n",
                          (UINT)wifi_get_state(),
                          (UINT)(gate_waited_ms / 1000U));
            }
            (void)tk_dly_tsk(100);
            gate_waited_ms += 100U;
        }
        tm_printf((UB *)"[GATE] WiFi connected\n");
    }
    {
        WIFI_COMMAND gate_cmd;
        uint32_t gate_waited_ms = 0U;

        tm_printf((UB *)"[GATE] waiting for START from remote\n");
        for (;;) {
            er = wifi_command_poll(&gate_cmd);
            if (er == E_OK) {
                if (gate_cmd.id == WIFI_CMD_START) {
                    tm_printf((UB *)"[GATE] START received (seq=%u); "
                                    "starting Buddy 5 and bench\n",
                              (UINT)gate_cmd.seq);
                    break;
                }
                /* Car is not moving yet: log and drop anything else. */
                tm_printf((UB *)"[GATE] ignoring cmd id=%u before START\n",
                          (UINT)gate_cmd.id);
            } else if (er != E_TMOUT) {
                tm_printf((UB *)"[GATE] wifi_command_poll failed: %d\n",
                          (INT)er);
                result = BENCH_KERNEL_ERROR;
                goto stopped;
            }
            if (gate_waited_ms % 5000U == 0U) {
                tm_printf((UB *)"[GATE] still waiting for START (%u s)\n",
                          (UINT)(gate_waited_ms / 1000U));
            }
            (void)tk_dly_tsk(100);
            gate_waited_ms += 100U;
        }
    }
#else
    tm_printf((UB *)"[GATE] WiFi/remote START gate disabled for local Buddy 5 test\n");
#endif

    er = subsystem5_init();
    if (er != E_OK) {
        tm_printf((UB *)"[BENCH] subsystem5_init failed: %d\n", (INT)er);
        result = BENCH_KERNEL_ERROR;
        goto stopped;
    }
    er = subsystem5_start();
    if (er != E_OK) {
        tm_printf((UB *)"[BENCH] subsystem5_start failed: %d\n", (INT)er);
        result = BENCH_KERNEL_ERROR;
        goto stopped;
    }
    s5_started = true;
    feedback = motion_get_feedback();
    if (feedback.faults != MOTION_FAULT_NONE || feedback.state == MOTION_FAULT) {
        tm_printf((UB *)"[BENCH] initial motion fault: 0x%x\n", (UINT)feedback.faults);
        result = BENCH_MOTION_FAULT;
        goto stopped;
    }
    bench_print_sizes();
    tm_printf((UB *)"\n[BENCH] one-shot command=%u value_x10=%u\n"
                    "[BENCH] forward/backward value is cm; turns are degrees\n"
                    "[BENCH] left encoder GP2/GP3; right GP4/GP5\n"
                    "[BENCH] approach-speed setting=%u mm/s; crawl=%u mm/s; "
                    "braking band=%u.%u cm\n"
                    "[BENCH] starting in %u ms\n",
              (UINT)BENCH_COMMAND, (UINT)(BENCH_COMMAND_VALUE * 10.0f + 0.5f),
              (UINT)(BENCH_APPROACH_SPEED_CMS * 10.0f + 0.5f),
              (UINT)(BENCH_APPROACH_CRAWL_SPEED_CMS * 10.0f + 0.5f),
              (UINT)(BENCH_APPROACH_BRAKE_DISTANCE_CM_X10 / 10U),
              (UINT)(BENCH_APPROACH_BRAKE_DISTANCE_CM_X10 % 10U),
              (UINT)BENCH_START_DELAY_MS);

    for (start_wait_ms = 0U; start_wait_ms < BENCH_START_DELAY_MS;
         start_wait_ms += BENCH_UPDATE_DELAY_MS) {
        if (bench_s5_stop_requested(&result)) goto stopped;
        er = tk_dly_tsk(BENCH_UPDATE_DELAY_MS);
        if (er != E_OK) {
            tm_printf((UB *)"[BENCH] start delay failed: %d\n", (INT)er);
            result = BENCH_KERNEL_ERROR;
            goto stopped;
        }
    }
    if (bench_s5_stop_requested(&result)) goto stopped;
    status = motion_execute(BENCH_COMMAND, BENCH_COMMAND_VALUE);
    if (status != MOTION_OK) {
        tm_printf((UB *)"[BENCH] command rejected: status=%u\n", (UINT)status);
        result = BENCH_COMMAND_REJECTED;
        goto stopped;
    }
    feedback = motion_get_feedback();
    previous_left = feedback.left_ticks;
    previous_right = feedback.right_ticks;
    if (!bench_capture_uptime_ms(&approach_start_ms)) {
        motion_stop();
        result = BENCH_KERNEL_ERROR;
        goto stopped;
    }
    left_last_progress_ms = approach_start_ms;
    right_last_progress_ms = approach_start_ms;
    bench_publish_distance(&feedback, &publish_errors);
    tm_printf((UB *)"[BENCH] command accepted\n");

    for (;;) {
        motion_update();
        feedback = motion_get_feedback();
        status = bench_update_approach_speed(&approach_crawl_speed_selected);
        if (status != MOTION_OK) {
            result = BENCH_MOTION_FAULT;
            break;
        }
        if (bench_s5_stop_requested(&result)) break;
        if (feedback.faults != MOTION_FAULT_NONE || feedback.state == MOTION_FAULT) {
            tm_printf((UB *)"[BENCH] motion fault: 0x%x\n", (UINT)feedback.faults);
            result = BENCH_MOTION_FAULT;
            break;
        }
        if (!feedback.busy) {
            result = BENCH_COMPLETED;
            break;
        }
        if (!bench_capture_uptime_ms(&now_ms)) {
            result = BENCH_KERNEL_ERROR;
            break;
        }
        if ((uint32_t)(now_ms - approach_start_ms) >= BENCH_TIMEOUT_MS) {
            result = BENCH_OVERALL_TIMEOUT;
            break;
        }
        er = tk_dly_tsk(BENCH_UPDATE_DELAY_MS);
        if (er != E_OK) {
            tm_printf((UB *)"[BENCH] update delay failed: %d\n", (INT)er);
            result = BENCH_KERNEL_ERROR;
            break;
        }
        /* Periodic diagnostics retain nominal update-loop intervals. */
        print_elapsed_ms += BENCH_UPDATE_DELAY_MS;
        telemetry_elapsed_ms += BENCH_UPDATE_DELAY_MS;
        motion_update();
        feedback = motion_get_feedback();
        status = bench_update_approach_speed(&approach_crawl_speed_selected);
        if (status != MOTION_OK) {
            result = BENCH_MOTION_FAULT;
            break;
        }
        if (bench_s5_stop_requested(&result)) break;
        if (feedback.faults != MOTION_FAULT_NONE || feedback.state == MOTION_FAULT) {
            tm_printf((UB *)"[BENCH] motion fault: 0x%x\n", (UINT)feedback.faults);
            result = BENCH_MOTION_FAULT;
            break;
        }
        if (!feedback.busy) {
            result = BENCH_COMPLETED;
            break;
        }
        if (!bench_capture_uptime_ms(&now_ms)) {
            result = BENCH_KERNEL_ERROR;
            break;
        }
        if (feedback.left_ticks != previous_left) {
            previous_left = feedback.left_ticks;
            left_last_progress_ms = now_ms;
        }
        if (feedback.right_ticks != previous_right) {
            previous_right = feedback.right_ticks;
            right_last_progress_ms = now_ms;
        }
        if ((uint32_t)(now_ms - left_last_progress_ms) >=
                BENCH_ENCODER_TIMEOUT_MS ||
            (uint32_t)(now_ms - right_last_progress_ms) >=
                BENCH_ENCODER_TIMEOUT_MS) {
            tm_printf((UB *)"[BENCH] encoder inactivity: left=%u ms right=%u ms\n",
                      (UINT)(now_ms - left_last_progress_ms),
                      (UINT)(now_ms - right_last_progress_ms));
            result = BENCH_ENCODER_INACTIVE;
            break;
        }
        if (telemetry_elapsed_ms >= BENCH_TELEMETRY_PERIOD_MS) {
            telemetry_elapsed_ms = 0U;
            bench_publish_distance(&feedback, &publish_errors);
        }
        if (print_elapsed_ms >= 250U) {
            print_elapsed_ms = 0U;
            tm_printf((UB *)"[MOVE] L=%d R=%d distance=%u mm state=%u busy=%u faults=0x%x\n",
                      (INT)feedback.left_ticks, (INT)feedback.right_ticks,
                      (UINT)feedback.distance_mm, (UINT)feedback.state,
                      (UINT)feedback.busy, (UINT)feedback.faults);
        }
    }

stopped:
    if (motion_ready) motion_stop();
    er = motor_stop_all();
    if (er != E_OK) {
        tm_printf((UB *)"[BENCH] final motor stop failed: %d\n", (INT)er);
        result = BENCH_MOTION_FAULT;
    }
    if (s5_started && er == E_OK &&
        bench_read_s5_stop_request(&s5_requests) == E_OK &&
        (s5_requests & S5_STOP_REQUEST_OBSTACLE) != 0U) {
        ER ack_error = tk_set_flg(s5_stop_events, S5_STOP_ACKNOWLEDGED);
        if (ack_error == E_OK) {
            s5_obstacle_acknowledged = true;
            tm_printf((UB *)"[BENCH] stopped; Buddy 5 may measure side ranges\n");
        } else {
            tm_printf((UB *)"[BENCH] stop acknowledgement failed: %d\n", (INT)ack_error);
            result = BENCH_MOTION_FAULT;
        }
    }
    if (motion_ready) {
        feedback = motion_get_feedback();
        if (wifi_ready) bench_publish_distance(&feedback, &publish_errors);
        if (feedback.faults != MOTION_FAULT_NONE || feedback.state == MOTION_FAULT)
            result = BENCH_MOTION_FAULT;
        tm_printf((UB *)"[FINAL] L=%d R=%d distance=%u mm state=%u faults=0x%x\n",
                  (INT)feedback.left_ticks, (INT)feedback.right_ticks,
                  (UINT)feedback.distance_mm, (UINT)feedback.state, (UINT)feedback.faults);
    }
    tm_printf((UB *)"[TEL] publish errors=%u\n", (UINT)publish_errors);
    bench_print_result((UINT)result);
    for (;;) {
        if (s5_started && !s5_obstacle_acknowledged &&
            bench_read_s5_stop_request(&s5_requests) == E_OK &&
            (s5_requests & S5_STOP_REQUEST_OBSTACLE) != 0U) {
            er = motor_stop_all();
            if (er == E_OK) er = tk_set_flg(s5_stop_events, S5_STOP_ACKNOWLEDGED);
            if (er == E_OK) {
                s5_obstacle_acknowledged = true;
                tm_printf((UB *)"[BENCH] already stopped; Buddy 5 may measure sides\n");
            } else {
                tm_printf((UB *)"[BENCH] late stop acknowledgement failed: %d\n", (INT)er);
            }
        }
        if (result == BENCH_OBSTACLE_STOPPED &&
            s5_obstacle_acknowledged && !obstacle_turn_handled) {
            T_RFLG direction_flags = {0};
            UINT direction_bits;

            er = tk_ref_flg(s5_stop_events, &direction_flags);
            if (er != E_OK) {
                tm_printf((UB *)"[BENCH] cannot read Buddy 5 direction result: "
                    "%d; turn prohibited\n", (INT)er);
                obstacle_turn_handled = true;
            } else {
                direction_bits = (UINT)direction_flags.flgptn;
                if ((direction_bits & S5_STOP_REQUEST_SENSOR_FAULT) != 0U) {
                    tm_printf((UB *)"[BENCH] sensor fault; turn prohibited\n");
                    obstacle_turn_handled = true;
                } else if ((direction_bits &
                        S5_DIRECTION_RESULT_READY) != 0U) {
                    s5_positioning_plan_t plan;
                    s5_obstacle_direction_t turn_direction;
                    uint16_t turn_angle_deg_x10;
                    UINT preference_bits;
                    ER plan_error;
                    ER positioning_error;
                    motion_status_t turn_status;

                    obstacle_turn_handled = true;
                    preference_bits = direction_bits &
                        (S5_DIRECTION_PREFERRED_LEFT |
                         S5_DIRECTION_PREFERRED_RIGHT);
                    plan_error = s5_get_turn_candidate(
                        &turn_direction, &turn_angle_deg_x10);
                    positioning_error =
                        s5_get_positioning_plan(&plan);
                    if (preference_bits == 0U &&
                        (direction_bits &
                         S5_DIRECTION_NO_SCAN_PREFERENCE) == 0U) {
                        tm_printf((UB *)"[BENCH] no valid direction result; "
                            "car remains stopped\n");
                    } else if (plan_error != E_OK ||
                        (turn_direction != S5_DIRECTION_LEFT &&
                         turn_direction != S5_DIRECTION_RIGHT)) {
                        tm_printf((UB *)"[BENCH] no bounded turn candidate "
                            "(error=%d); car remains stopped\n",
                            (INT)plan_error);
                    } else if (positioning_error != E_OK ||
                        plan.valid == 0U ||
                        plan.direction != turn_direction ||
                        plan.turn_angle_deg_x10 != turn_angle_deg_x10 ||
                        plan.straighten_angle_deg_x10 !=
                            turn_angle_deg_x10 ||
                        plan.advance_distance_cm_x10 == 0U ||
                        plan.advance_distance_cm_x10 >
                            BENCH_OBSTACLE_OFFSET_MAX_CM_X10) {
                        tm_printf((UB *)"[BENCH] no valid bounded offset plan "
                            "(error=%d); car remains stopped\n",
                            (INT)positioning_error);
                    } else {
                        /* Keep bypass motion slower from the initial offset
                         * through clearance verification and return-to-path. */
                        turn_status =
                            motion_set_base_speed(BENCH_BYPASS_SPEED_CMS);
                        if (turn_status != MOTION_OK) {
                            tm_printf((UB *)"[BENCH] bypass speed setting "
                                "failed: status=%u; remain stopped\n",
                                (UINT)turn_status);
                            result = BENCH_MOTION_FAULT;
                            goto stopped;
                        }
                        tm_printf((UB *)"[BENCH] bypass speed setting=%u mm/s "
                            "(same as approach cruise; PWM duty clamp applies)\n",
                            (UINT)(BENCH_BYPASS_SPEED_CMS * 10.0f + 0.5f));
                        tm_printf((UB *)"[BENCH] selected %s using open-side "
                            "scan preference=%s\n",
                            turn_direction == S5_DIRECTION_LEFT
                                ? (UB *)"LEFT" : (UB *)"RIGHT",
                            (direction_bits & S5_DIRECTION_PREFERRED_LEFT) !=
                                0U ? (UB *)"LEFT" :
                            (direction_bits & S5_DIRECTION_PREFERRED_RIGHT) !=
                                0U ? (UB *)"RIGHT" : (UB *)"NONE");
                        turn_status = bench_execute_offset_stage(
                            turn_direction,
                            turn_angle_deg_x10,
                            &plan);
                        if (turn_status != MOTION_OK) {
                            tm_printf((UB *)"[BENCH] offset stage stopped "
                                "with status=%u; no further movement\n",
                                (UINT)turn_status);
                        }
                        status = motion_set_base_speed(
                            approach_crawl_speed_selected
                                ? BENCH_APPROACH_CRAWL_SPEED_CMS
                                : BENCH_APPROACH_SPEED_CMS);
                        if (status != MOTION_OK) {
                            tm_printf((UB *)"[BENCH] approach speed restore "
                                "failed: status=%u\n", (UINT)status);
                            result = BENCH_MOTION_FAULT;
                            goto stopped;
                        }
                        tm_printf((UB *)"[BENCH] bypass sequence ended; "
                            "approach speed restored to %u mm/s\n",
                            (UINT)((approach_crawl_speed_selected
                                ? BENCH_APPROACH_CRAWL_SPEED_CMS
                                : BENCH_APPROACH_SPEED_CMS) * 10.0f + 0.5f));
                    }
                }
            }
        }
        (void)tk_dly_tsk(BENCH_UPDATE_DELAY_MS);
    }
    return 0;
}

#else

EXPORT INT usermain(void)
{
    T_RVER ver;
    ER er;
    tk_ref_ver(&ver);
    tm_printf((UB *)"\n=== micro T-Kernel on Raspberry Pi Pico W (spec 0x%04x, product 0x%04x) ===\n",
              ver.spver, ver.prver);
#if TK_SUPPORT_SMP
    tm_printf((UB *)"dual-core (SMP) build, usermain on core %d\n", tk_get_prc() - 1);
#else
    tm_printf((UB *)"single-core build\n");
#endif

#if TM_REST_CLIENT && IMU_DIAGNOSTIC_ONLY

    tm_printf((UB*)"[IMU DIAG] Starting standalone IMU test\n");

    ID imu_diag_tid = app_start_task(
        imu_task,
        19,
        0,
        "imu_diag"
    );

    if (imu_diag_tid < E_OK)
    {
        tm_printf(
            (UB*)"[IMU DIAG] Task startup failed=%d\n",
            (int)imu_diag_tid
        );
    }

    for (;;)
    {
        (void)tk_slp_tsk(TMO_FEVR);
    }

#endif
    er = subsystem1_init();
    CHECK(er, "subsystem1_init");
    if (er != E_OK) goto wifi_stopped;
    er = subsystem1_start();
    CHECK(er, "subsystem1_start");
    if (er != E_OK) goto wifi_stopped;


    #if TM_REST_SERVER && APP_REMOTE_DRIVE_TEST && APP_TEST
    /* TEST=1: subsystem1_test() injects START, DRIVE and SET_MODE (incl.
     * AUTO arm) into the command queue.  The drive task must not consume
     * them: it would steal the tests' commands and could move the car. */
    tm_printf((UB*)"[ROBOT] TEST build: drive task not started (motors idle)\n");
    #elif TM_REST_SERVER && APP_REMOTE_DRIVE_TEST

    T_CFLG wifi_fault_config = {0};
    wifi_fault_config.flgatr = TA_TFIFO | TA_WMUL;
    robot_wifi_fault_flag = tk_cre_flg(&wifi_fault_config);
    if (robot_wifi_fault_flag <= 0 ||
        wifi_attach_fault_flag(robot_wifi_fault_flag) != E_OK) {
        tm_printf((UB*)"[ROBOT] Cannot attach Wi-Fi fault flag; drive task disabled\n");
        goto wifi_stopped;
    }

    ID robot_tid = app_start_task_with_stack(
        robot_cmd_test_task, 20, 0, "robot_cmd_test", 4096
    );

    if (robot_tid < E_OK)
    {
        tm_printf((UB*)"[ROBOT] Failed to start task: %d\n",
                (int)robot_tid);
    }

    #endif


    tm_printf((UB *)"WIFI_ONLY build: application tasks started\n\n");
    

#if TM_REST_CLIENT && !APP_TEST
    /* START GATE, remote side: on the client, CONNECTED means the car has
     * answered at least once.  Then tell the car to begin its run.
     * E_TMOUT = outgoing command queue full (demo PINGs); wait and retry. */
    while (wifi_get_state() != WIFI_LINK_CONNECTED) {
        (void)tk_dly_tsk(100);
    }
    while ((er = wifi_command_send(WIFI_CMD_START, 0)) == E_TMOUT) {
        (void)tk_dly_tsk(100);
    }
    tm_printf((UB *)"[GATE] START queued for car: %d\n", (INT)er);
#endif

#if TM_REST_CLIENT

    if (er == E_OK)
    {
        ID imu_tid = app_start_task(
            imu_task, 19, 0, "imu_task"
        );

        if (imu_tid < E_OK)
        {
            tm_printf(
                (UB*)"[IMU] Failed to start task\n"
            );
        }
    }
#endif

#if APP_TEST
    tk_dly_tsk(2000);
    /* Give WiFi up to 20 s to connect, so S1-U18/S1-U25 test the
     * CONNECTED case when a hotspot (and, for the remote, the car) is
     * available.  Without one, the tests run anyway, offline. */
    {
        INT waited_ms = 0;
        while (wifi_get_state() != WIFI_LINK_CONNECTED && waited_ms < 20000) {
            (void)tk_dly_tsk(100);
            waited_ms += 100;
        }
        tm_printf((UB *)"[TEST] link %s after %d ms wait\n",
                  (wifi_get_state() == WIFI_LINK_CONNECTED) ?
                  "CONNECTED" : "NOT connected (offline tests)",
                  (int)waited_ms);
    }
    tm_printf((UB *)"[TEST] === test run start ===\n");
    subsystem1_test();
    tm_printf((UB *)"[TEST] === test run end ===\n");
#endif
wifi_stopped:
    for (;;) (void)tk_slp_tsk(TMO_FEVR);
    return 0;
}
#endif
