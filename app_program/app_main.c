/*
 * Buddy 2 motion bench with Buddy 1 telemetry and Buddy 5 stop requests.
 * Build the car with SMP=0, WIFI_ONLY=0, NET=lwip and REST=server.
 * WIFI_ONLY=1 retains Buddy 1's standalone communication image.
 * The selected movement runs once after boot. Lift wheels for first test.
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
#include <sys/machine.h>
#include <bsp/libbsp.h> 
#include "subsystem4/imu.h"

#define BENCH_COMMAND             (CMD_FORWARD)
#define BENCH_COMMAND_VALUE       (60.0f)
#define BENCH_BASE_SPEED_CMS      (8.0f)
#define BENCH_START_DELAY_MS      (5000U)
#define BENCH_TIMEOUT_MS          (30000U)
#define BENCH_ENCODER_TIMEOUT_MS  (750U)
#define BENCH_UPDATE_DELAY_MS     (10U)
#define BENCH_TELEMETRY_PERIOD_MS (100U)
#define BENCH_WIFI_START_GATE_ENABLE (0U)

#if TK_SUPPORT_SMP && !APP_WIFI_ONLY
#error "Buddy 2 bench test requires SMP=0"
#endif

EXPORT ID app_start_task(FP entry, PRI pri, UW prc, const char *name)
{
    T_CTSK ctsk = {0};
    ID tid;
    ER er;
    ctsk.task = entry;
    ctsk.itskpri = pri;
    ctsk.stksz = TASK_STACK_SIZE;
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


#if TM_REST_SERVER && APP_REMOTE_DRIVE_TEST

#define ROBOT_DRIVE_DUTY       25
#define ROBOT_TURN_DUTY        15
#define ROBOT_SPIN_DUTY        25
#define ROBOT_CMD_TIMEOUT_MS   1500U
#define ROBOT_MOTOR_OUTPUT_ENABLED 1
#define ROBOT_RAMP_STEP 2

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
    UINT estop_latched = 0U;
    UINT motor_fault = 0U;
    UINT armed = 0U; // cannot move at all 
    UINT debug_cycles = 0U;

    // Packed movement modes: 0 through 5.
    INT desired_mode = WIFI_DRIVE_MODE_STOP;
    UINT desired_throttle = 0U;

    // Simulated motor outputs, updated gradually.
    INT applied_left_duty = 0;
    INT applied_right_duty = 0;

    // Remember what was last printed.
    INT logged_mode = -1;
    UINT logged_throttle = 16U;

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

    tm_printf((UB*)"[ROBOT] IMU motor control ready\n");

    for (;;)
    {
        UINT stop_requested = 0U;

        if (++debug_cycles >= 100U)
        {
            debug_cycles = 0U;

            tm_printf(
                (UB*)"[ROBOT DEBUG] Armed=%u Mode=%d Throttle=%u\n",
                (unsigned)armed,
                desired_mode,
                (unsigned)desired_throttle
            );
        }

        if (wifi_get_state() != WIFI_LINK_CONNECTED)
        {
            armed = 0U;
            desired_mode = 0;
            have_command = 0U;
        }

        // Drain queued commands, keeping the latest valid DRIVE.
        for (INT i = 0; i < 8; i++)
        {
            er = wifi_command_poll(&cmd);

            if (er == E_TMOUT)
                break;

            if (er != E_OK)
            {
                tm_printf((UB*)"[ROBOT] Queue error=%d\n", (int)er);
                motor_fault = 1U;
                break;
            }

            if (cmd.id == WIFI_CMD_START)
            {
                if (wifi_get_state() == WIFI_LINK_CONNECTED &&
                    !estop_latched && !motor_fault)
                {
                    armed = 1U;
                    desired_mode = 0;
                    have_command = 0U;

                    tm_printf((UB*)"[ROBOT] START received - armed\n");
                }

                // Do not execute any queued DRIVE in this iteration.
                break;
            }
            else if (cmd.id == WIFI_CMD_ESTOP)
            {
                estop_latched = 1U;
                stop_requested = 1U;
                desired_mode = 0;
            }
            else if (cmd.id == WIFI_CMD_STOP)
            {
                stop_requested = 1U;
                desired_mode = 0;
            }
            else if (cmd.id == WIFI_CMD_DRIVE)
            {
                if (!armed || wifi_get_state() != WIFI_LINK_CONNECTED)
                {
                    desired_mode = 0;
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

        // Explicit STOP or a latched fault overrides DRIVE.
        if (!armed || wifi_get_state() != WIFI_LINK_CONNECTED ||
            stop_requested ||
            estop_latched ||
            motor_fault)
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

        if (desired_mode == WIFI_DRIVE_MODE_STOP)
        {
            // STOP and safety conditions bypass the ramp.
            applied_left_duty = 0;
            applied_right_duty = 0;
        }
        else
        {
            // Gradually approach the requested motor duties.
            applied_left_duty =
                robot_ramp_duty(applied_left_duty,
                                target_left_duty);

            applied_right_duty =
                robot_ramp_duty(applied_right_duty,
                                target_right_duty);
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

#if !APP_WIFI_ONLY && !APP_REMOTE_DRIVE_TEST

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
        tm_printf((UB *)"[RESULT] command completed without latched faults\n"); break;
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

/* Only the motion-owning task obtains feedback. WiFi receives a value copy.
 * This API takes a short mutex; it never waits for network transmission.
 * A failed publish is counted, without printing in the control loop.
 */
static void bench_publish_distance(const motion_feedback_t *feedback,
                                   UH *publish_errors)
{
    ER er = wifi_telemetry_publish(WIFI_TOPIC_DISTANCE_MM,
                                   (INT)feedback->distance_mm);
    if (er != E_OK && *publish_errors != 65535U) {
        (*publish_errors)++;
    }
}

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
    UH publish_errors = 0U;
    int16_t previous_left = 0;
    int16_t previous_right = 0;
    uint32_t elapsed_ms = 0U;
    uint32_t left_inactive_ms = 0U;
    uint32_t right_inactive_ms = 0U;
    uint32_t print_elapsed_ms = 0U;
    uint32_t telemetry_elapsed_ms = 0U;
    uint32_t start_wait_ms;
    UINT s5_requests;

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
    motion_set_base_speed(BENCH_BASE_SPEED_CMS);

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
    feedback = motion_get_feedback();
    bench_publish_distance(&feedback, &publish_errors);

#if BENCH_WIFI_START_GATE_ENABLE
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
                    "[BENCH] base-speed setting=%u mm/s\n"
                    "[BENCH] starting in %u ms\n",
              (UINT)BENCH_COMMAND, (UINT)(BENCH_COMMAND_VALUE * 10.0f + 0.5f),
              (UINT)(BENCH_BASE_SPEED_CMS * 10.0f + 0.5f), (UINT)BENCH_START_DELAY_MS);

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
    bench_publish_distance(&feedback, &publish_errors);
    tm_printf((UB *)"[BENCH] command accepted\n");

    for (;;) {
        motion_update();
        feedback = motion_get_feedback();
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
        if (elapsed_ms >= BENCH_TIMEOUT_MS) {
            result = BENCH_OVERALL_TIMEOUT;
            break;
        }
        er = tk_dly_tsk(BENCH_UPDATE_DELAY_MS);
        if (er != E_OK) {
            tm_printf((UB *)"[BENCH] update delay failed: %d\n", (INT)er);
            result = BENCH_KERNEL_ERROR;
            break;
        }
        /* Nominal delay-based budgets; not wall-clock deadlines. */
        elapsed_ms += BENCH_UPDATE_DELAY_MS;
        print_elapsed_ms += BENCH_UPDATE_DELAY_MS;
        telemetry_elapsed_ms += BENCH_UPDATE_DELAY_MS;
        motion_update();
        feedback = motion_get_feedback();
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
        if (feedback.left_ticks != previous_left) {
            previous_left = feedback.left_ticks;
            left_inactive_ms = 0U;
        } else {
            left_inactive_ms += BENCH_UPDATE_DELAY_MS;
        }
        if (feedback.right_ticks != previous_right) {
            previous_right = feedback.right_ticks;
            right_inactive_ms = 0U;
        } else {
            right_inactive_ms += BENCH_UPDATE_DELAY_MS;
        }
        if (left_inactive_ms >= BENCH_ENCODER_TIMEOUT_MS ||
            right_inactive_ms >= BENCH_ENCODER_TIMEOUT_MS) {
            tm_printf((UB *)"[BENCH] encoder inactivity: left=%u ms right=%u ms\n",
                      (UINT)left_inactive_ms, (UINT)right_inactive_ms);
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
    er = subsystem1_init();
    CHECK(er, "subsystem1_init");
    if (er != E_OK) goto wifi_stopped;
    er = subsystem1_start();
    CHECK(er, "subsystem1_start");
    if (er != E_OK) goto wifi_stopped;


    #if TM_REST_SERVER && APP_REMOTE_DRIVE_TEST

    ID robot_tid = app_start_task(
        robot_cmd_test_task,
        20,
        0,
        "robot_cmd_test"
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
    tm_printf((UB *)"[TEST] === test run start ===\n");
    subsystem1_test();
    tm_printf((UB *)"[TEST] === test run end ===\n");
#endif
wifi_stopped:
    for (;;) (void)tk_slp_tsk(TMO_FEVR);
    return 0;
}
#endif