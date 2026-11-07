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
#include <sys/machine.h>
#include <bsp/libbsp.h> 
#include "subsystem4/imu.h"

#define BENCH_COMMAND             (CMD_FORWARD)
#define BENCH_COMMAND_VALUE       (60.0f)
#define BENCH_BASE_SPEED_CMS      (8.0f)
#define BENCH_START_DELAY_MS      (3000U)
#define BENCH_TIMEOUT_MS          (30000U)
#define BENCH_ENCODER_TIMEOUT_MS  (750U)
#define BENCH_UPDATE_DELAY_MS     (10U)
#define BENCH_TELEMETRY_PERIOD_MS (100U)
#define BENCH_WIFI_START_GATE_ENABLE (0U)
#define BENCH_OBSTACLE_SEGMENT_TIMEOUT_MS (10000U)
#define BENCH_OBSTACLE_TURN_MAX_DEG_X10 (3600U)
#define BENCH_OBSTACLE_OFFSET_MAX_CM_X10 (400U)
#define BENCH_TURN_TRACK_LEFT_MM (122U)
#define BENCH_TURN_TRACK_RIGHT_MM (120U)
#define BENCH_TURN_PI_SCALED (314159U)
#define BENCH_TURN_PI_SCALE (100000U)
#define BENCH_TURN_CORRECTION_MIN_DEG_X10 (5U)
#define BENCH_TURN_CORRECTION_MAX_DEG_X10 (150U)
#define BENCH_CLEARANCE_STEP_CM_X10 (40U)
/* About one vehicle length plus margin, aligned to the 4 cm step size. */
#define BENCH_CLEARANCE_INITIAL_VERIFY_CM_X10 (240U)
#ifndef BENCH_CLEARANCE_MAX_CM_X10
/* Bounded cumulative travel after the lateral offset, not an object length. */
#define BENCH_CLEARANCE_MAX_CM_X10 (1000U)
#endif
#define BENCH_CLEARANCE_REQUIRED_CLEAR_SCANS (2U)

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


#if TM_REST_SERVER && APP_WIFI_ONLY

#define ROBOT_DRIVE_DUTY       25
#define ROBOT_TURN_DUTY        15
#define ROBOT_SPIN_DUTY        25
#define ROBOT_CMD_TIMEOUT_MS   1500U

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

    // Packed movement modes: 0 through 5.
    INT desired_mode = 0;
    INT applied_mode = 0;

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

            if (cmd.id == WIFI_CMD_ESTOP)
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
                UINT move = WIFI_DRIVE_MOVE(cmd.arg);
                UINT steer = WIFI_DRIVE_STEER(cmd.arg);

                if (move <= 1U && steer <= 2U)
                {
                    desired_mode = (INT)(move | (steer << 1));
                }
                else
                {
                    stop_requested = 1U;
                    desired_mode = 0;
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
        if (stop_requested || estop_latched || motor_fault)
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

        // Retry stopping if the motor driver reports a fault.
        if (motor_fault)
        {
            (void)motor_stop_all();
            tk_dly_tsk(20);
            continue;
        }

        // Only update PWM when the desired mode changes.
        if (desired_mode != applied_mode)
        {
            INT left_duty = 0;
            INT right_duty = 0;

            switch (desired_mode)
            {
                case 0: // STOP
                    break;

                case 1: // FORWARD
                    left_duty  = ROBOT_DRIVE_DUTY;
                    right_duty = ROBOT_DRIVE_DUTY;
                    break;

                case 2: // LEFT on the spot
                    left_duty  = -ROBOT_SPIN_DUTY;
                    right_duty =  ROBOT_SPIN_DUTY;
                    break;

                case 3: // FORWARD + LEFT
                    left_duty  = ROBOT_TURN_DUTY;
                    right_duty = ROBOT_DRIVE_DUTY;
                    break;

                case 4: // RIGHT on the spot
                    left_duty  =  ROBOT_SPIN_DUTY;
                    right_duty = -ROBOT_SPIN_DUTY;
                    break;

                case 5: // FORWARD + RIGHT
                    left_duty  = ROBOT_DRIVE_DUTY;
                    right_duty = ROBOT_TURN_DUTY;
                    break;

                default:
                    desired_mode = 0;
                    break;
            }

            if (desired_mode == 0)
            {
                er = motor_stop_all();
            }
            else
            {
                er = motor_set_duty(MOTOR_1, left_duty);

                if (er == E_OK)
                {
                    er = motor_set_duty(MOTOR_2, right_duty);
                }
            }

            if (er != E_OK)
            {
                motor_fault = 1U;
                desired_mode = 0;

                ER stop_er = motor_stop_all();

                tm_printf(
                    (UB*)"[ROBOT] MOTOR FAULT: %d, stop=%d\n",
                    (int)er,
                    (int)stop_er
                );
            }
            else
            {
                applied_mode = desired_mode;

                tm_printf(
                    (UB*)"[ROBOT] Mode=%d L=%d R=%d\n",
                    applied_mode,
                    left_duty,
                    right_duty
                );
            }
        }

        tk_dly_tsk(20);
    }
}



#endif

#if !APP_WIFI_ONLY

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
    uint32_t elapsed_ms = 0U;
    uint32_t left_inactive_ms = 0U;
    uint32_t right_inactive_ms = 0U;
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

    feedback = motion_get_feedback();
    status = motion_execute(command, (float)amount_x10 / 10.0f);
    if (status != MOTION_OK) {
        stop_error = motor_stop_all();
        tm_printf((UB *)"[BENCH] %s command rejected: status=%u stop=%d\n",
            (UB *)segment_name, (UINT)status, (INT)stop_error);
        return status;
    }

    /* motion_execute() resets the encoder counts at the command boundary. */
    start_left = 0;
    start_right = 0;

    previous_left = feedback.left_ticks;
    previous_right = feedback.right_ticks;
    tm_printf((UB *)"[BENCH] %s started: %s %u.%u %s\n",
        (UB *)segment_name,
        (UB *)command_name,
        (UINT)(amount_x10 / 10U),
        (UINT)(amount_x10 % 10U),
        (UB *)unit_name);

    while (elapsed_ms < BENCH_OBSTACLE_SEGMENT_TIMEOUT_MS) {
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
            motion_stop();
            stop_error = motor_stop_all();
            tm_printf((UB *)"[BENCH] %s aborted: encoder inactivity; "
                "stop=%d\n", (UB *)segment_name, (INT)stop_error);
            return MOTION_FAULTED;
        }
        if (tk_dly_tsk(BENCH_UPDATE_DELAY_MS) != E_OK) {
            motion_stop();
            stop_error = motor_stop_all();
            tm_printf((UB *)"[BENCH] %s aborted: delay error; stop=%d\n",
                (UB *)segment_name, (INT)stop_error);
            return MOTION_FAULTED;
        }
        elapsed_ms += BENCH_UPDATE_DELAY_MS;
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

static uint16_t bench_measured_turn_angle_deg_x10(
    const motion_feedback_t *feedback,
    s5_obstacle_direction_t direction
)
{
    uint32_t track_mm;
    uint64_t numerator;

    if (feedback == 0U) return 0U;

    track_mm = direction == S5_DIRECTION_LEFT
        ? BENCH_TURN_TRACK_LEFT_MM
        : BENCH_TURN_TRACK_RIGHT_MM;
    numerator = (uint64_t)feedback->distance_mm * 3600U *
        BENCH_TURN_PI_SCALE;
    return (uint16_t)((numerator +
        ((uint64_t)BENCH_TURN_PI_SCALED * track_mm) / 2U) /
        ((uint64_t)BENCH_TURN_PI_SCALED * track_mm));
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

    tm_printf((UB *)"[BENCH] measured turns: initial=%u.%u deg "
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
    if (status != MOTION_OK) return status;
    initial_turn_feedback = motion_get_feedback();

    status = bench_execute_bounded_command(
        CMD_FORWARD,
        plan->advance_distance_cm_x10,
        "offset forward",
        true);
    if (status != MOTION_OK) return status;

    status = bench_execute_bounded_command(
        return_turn,
        plan->straighten_angle_deg_x10,
        "offset counterturn",
        true);
    if (status != MOTION_OK) return status;
    counterturn_feedback = motion_get_feedback();

    status = bench_correct_offset_heading(
        direction,
        &initial_turn_feedback,
        &counterturn_feedback,
        "offset heading correction");
    if (status != MOTION_OK) return status;

    tm_printf((UB *)"[BENCH] offset stage complete; beginning clearance "
        "checks; bypass is not complete\n");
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

    status = bench_execute_bounded_command(
        return_turn,
        plan->turn_angle_deg_x10,
        "return turn",
        true);
    if (status != MOTION_OK) return status;
    return_turn_feedback = motion_get_feedback();

    status = bench_execute_bounded_command(
        CMD_FORWARD,
        plan->advance_distance_cm_x10,
        "return forward",
        true);
    if (status != MOTION_OK) return status;

    status = bench_execute_bounded_command(
        straighten_turn,
        plan->straighten_angle_deg_x10,
        "return counterturn",
        true);
    if (status != MOTION_OK) return status;
    straighten_feedback = motion_get_feedback();

    status = bench_correct_offset_heading(
        return_direction,
        &return_turn_feedback,
        &straighten_feedback,
        "return heading correction");
    if (status != MOTION_OK) return status;

    tm_printf((UB *)"[BENCH] return-to-path complete; motors stopped\n");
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
    s5_clearance_scan_result_t scan_result;
    motion_status_t status;
    ER scan_error;

    tm_printf((UB *)"[BENCH] clearance stage: stopped scans between "
        "%u.%u cm forward steps; limit=%u.%u cm\n",
        (UINT)(BENCH_CLEARANCE_STEP_CM_X10 / 10U),
        (UINT)(BENCH_CLEARANCE_STEP_CM_X10 % 10U),
        (UINT)(BENCH_CLEARANCE_MAX_CM_X10 / 10U),
        (UINT)(BENCH_CLEARANCE_MAX_CM_X10 % 10U));

    while (1) {
        scan_result = S5_CLEARANCE_RESULT_PRESENT;
        scan_error = s5_scan_obstacle_clearance(
            bypass_direction, &scan_result);
        if (scan_error != E_OK) {
            ER stop_error = motor_stop_all();
            tm_printf((UB *)"[BENCH] clearance scan failed: %d; "
                "remain stopped (motor stop=%d)\n",
                (INT)scan_error, (INT)stop_error);
            return MOTION_FAULTED;
        }

        if (scan_result == S5_CLEARANCE_RESULT_FORWARD_BLOCKED) {
            tm_printf((UB *)"[BENCH] forward path blocked; "
                "clearance stage ends with car stopped\n");
            return MOTION_OK;
        }
        if (scan_result == S5_CLEARANCE_RESULT_UNOBSERVED) {
            tm_printf((UB *)"[BENCH] obstacle side was not positively "
                "observed; cannot confirm clearance; car remains stopped\n");
            return MOTION_OK;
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
                status = bench_execute_bounded_command(
                    CMD_FORWARD,
                    verification_remaining_cm_x10,
                    "clearance verification advance",
                    true);
                if (status != MOTION_OK) return status;
                advanced_cm_x10 = (uint16_t)(advanced_cm_x10 +
                    verification_remaining_cm_x10);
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

        consecutive_clear_scans = 0U;
        if (advanced_cm_x10 >= BENCH_CLEARANCE_MAX_CM_X10) {
            tm_printf((UB *)"[BENCH] clearance distance limit reached; "
                "obstacle still detected; car remains stopped\n");
            return MOTION_OK;
        }

        {
            uint16_t clearance_step_cm_x10 = BENCH_CLEARANCE_STEP_CM_X10;

            if ((uint32_t)advanced_cm_x10 + clearance_step_cm_x10 >
                BENCH_CLEARANCE_MAX_CM_X10) {
                clearance_step_cm_x10 = (uint16_t)(
                    BENCH_CLEARANCE_MAX_CM_X10 - advanced_cm_x10);
            }
            if (clearance_step_cm_x10 == 0U) {
                tm_printf((UB *)"[BENCH] clearance distance limit reached; "
                    "obstacle still detected; car remains stopped\n");
                return MOTION_OK;
            }

            status = bench_execute_bounded_command(
            CMD_FORWARD,
            clearance_step_cm_x10,
            "clearance step",
            true);
            if (status != MOTION_OK) return status;
            advanced_cm_x10 = (uint16_t)(advanced_cm_x10 +
                clearance_step_cm_x10);
        }
    }
}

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
    bool obstacle_turn_handled = false;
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

#if APP_TEST
    result = bench_run_servo_bearing_calibration();
    goto stopped;
#endif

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
                    bool direction_matches_selection;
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
                    direction_matches_selection =
                        ((preference_bits &
                          S5_DIRECTION_PREFERRED_LEFT) != 0U &&
                         turn_direction == S5_DIRECTION_LEFT) ||
                        ((preference_bits &
                          S5_DIRECTION_PREFERRED_RIGHT) != 0U &&
                         turn_direction == S5_DIRECTION_RIGHT) ||
                        (preference_bits == 0U &&
                         (direction_bits &
                          S5_DIRECTION_DEFAULTED_RIGHT) != 0U &&
                         turn_direction == S5_DIRECTION_RIGHT);
                    if (preference_bits == 0U &&
                        (direction_bits &
                         S5_DIRECTION_DEFAULTED_RIGHT) == 0U) {
                        tm_printf((UB *)"[BENCH] no valid direction result; "
                            "car remains stopped\n");
                    } else if (plan_error != E_OK ||
                        (turn_direction != S5_DIRECTION_LEFT &&
                         turn_direction != S5_DIRECTION_RIGHT) ||
                        !direction_matches_selection) {
                        tm_printf((UB *)"[BENCH] no matching bounded turn "
                            "candidate (error=%d); car remains stopped\n",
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
                        if (preference_bits == 0U) {
                            tm_printf((UB *)"[BENCH] no clear preference; "
                                "using default RIGHT direction\n");
                        }
                        turn_status = bench_execute_offset_stage(
                            turn_direction,
                            turn_angle_deg_x10,
                            &plan);
                        if (turn_status != MOTION_OK) {
                            tm_printf((UB *)"[BENCH] offset stage stopped "
                                "with status=%u; no further movement\n",
                                (UINT)turn_status);
                        }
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
    er = subsystem1_init();
    CHECK(er, "subsystem1_init");
    if (er != E_OK) goto wifi_stopped;
    er = subsystem1_start();
    CHECK(er, "subsystem1_start");
    if (er != E_OK) goto wifi_stopped;


    #if TM_REST_SERVER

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
    
    #if TM_REST_CLIENT

    ID imu_tid = app_start_task(imu_task, 19, 0, "imu_task");

    if (imu_tid < E_OK)
    {
        tm_printf((UB*)"[IMU] Failed to start task\n");
    }

    #endif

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
