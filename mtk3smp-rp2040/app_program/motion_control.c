#include "motion_control.h"
#include "motor.h"
#include "encoder.h"
#include <stdint.h>

#define PI_F                          (3.14159265f)

#define WHEEL_DIAMETER_CM             (7.4f)
#define WHEEL_CIRCUMFERENCE_CM        (PI_F * WHEEL_DIAMETER_CM)

#define LEFT_COUNTS_PER_REV           (630.0f)
#define RIGHT_COUNTS_PER_REV          (630.0f)

/* Straight-line tuning */
#define FORWARD_LEFT_TRIM_DUTY        (2)
#define BACKWARD_LEFT_TRIM_DUTY       (0)
#define FORWARD_RIGHT_TRIM_DUTY       (0)
#define BACKWARD_RIGHT_TRIM_DUTY      (16)
#define STRAIGHT_KP                   (0.0f)

/*
 * Turn tuning.
 * These are effective values calibrated from your actual robot behaviour,
 * not necessarily the physical axle-to-axle distance.
 */
#define TURN_TRACK_LEFT_CM            (9.0f)
#define TURN_TRACK_RIGHT_CM           (10.0f)
#define TURN_TRIM_DUTY                (0)
#define TURN_KP                       (0.12f)

typedef struct
{
    uint8_t state : 3;
    uint8_t busy  : 1;
    uint8_t reserved : 4;
} motion_flags_t;

static volatile int32_t g_motion_left_ticks = 0;
static volatile int32_t g_motion_right_ticks = 0;

static float g_motion_base_speed_cms = 10.0f;
static float g_motion_distance_cm = 0.0f;
static float g_motion_target_distance_cm = 0.0f;
static float g_motion_target_turn_cm = 0.0f;

static motion_flags_t g_motion_flags = { MOTION_IDLE, 0, 0 };

static int8_t g_motion_command_left_duty = 0;
static int8_t g_motion_command_right_duty = 0;

static INT motion_speed_to_duty(float speed_cms)
{
    INT duty;

    if (speed_cms <= 0.0f)
    {
        duty = 30;
    }
    else
    {
        duty = (INT)(speed_cms * 3.0f);
    }

    if (duty < 20)
    {
        duty = 20;
    }

    if (duty > 100)
    {
        duty = 100;
    }

    return duty;
}

static INT motion_clamp_duty(INT duty)
{
    if (duty > 100)
    {
        return 100;
    }

    if (duty < -100)
    {
        return -100;
    }

    return duty;
}

static int32_t motion_abs32(int32_t value)
{
    return (value < 0) ? -value : value;
}

static void motion_refresh_encoder_counts(void)
{
    encoder_counts_t counts;

    encoder_get_counts(&counts);

    g_motion_left_ticks = (int32_t)counts.left;
    g_motion_right_ticks = (int32_t)counts.right;
}

static float motion_left_ticks_to_cm(int32_t ticks)
{
    return ((float)motion_abs32(ticks) / LEFT_COUNTS_PER_REV) *
           WHEEL_CIRCUMFERENCE_CM;
}

static float motion_right_ticks_to_cm(int32_t ticks)
{
    return ((float)motion_abs32(ticks) / RIGHT_COUNTS_PER_REV) *
           WHEEL_CIRCUMFERENCE_CM;
}

static float motion_average_wheel_distance_cm(void)
{
    float left_distance_cm;
    float right_distance_cm;

    left_distance_cm = motion_left_ticks_to_cm(g_motion_left_ticks);
    right_distance_cm = motion_right_ticks_to_cm(g_motion_right_ticks);

    return (left_distance_cm + right_distance_cm) * 0.5f;
}

static float motion_angle_to_turn_distance_left_cm(float angle_deg)
{
    return (PI_F * TURN_TRACK_LEFT_CM * angle_deg) / 360.0f;
}

static float motion_angle_to_turn_distance_right_cm(float angle_deg)
{
    return (PI_F * TURN_TRACK_RIGHT_CM * angle_deg) / 360.0f;
}

static void motion_apply_straight_correction(INT base_left, INT base_right)
{
    (void)STRAIGHT_KP;

    motor_set_duty(MOTOR_1, base_left);
    motor_set_duty(MOTOR_2, base_right);
}

static void motion_apply_turn_correction(INT base_left, INT base_right)
{
    float left_progress_cm;
    float right_progress_cm;
    float error_cm;
    INT correction;
    INT corrected_left;
    INT corrected_right;

    left_progress_cm = motion_left_ticks_to_cm(g_motion_left_ticks);
    right_progress_cm = motion_right_ticks_to_cm(g_motion_right_ticks);

    error_cm = left_progress_cm - right_progress_cm;
    correction = (INT)(TURN_KP * error_cm);

    corrected_left = motion_clamp_duty(base_left - correction);
    corrected_right = motion_clamp_duty(base_right + correction);

    motor_set_duty(MOTOR_1, corrected_left);
    motor_set_duty(MOTOR_2, corrected_right);
}

void motion_init(void)
{
    g_motion_left_ticks = 0;
    g_motion_right_ticks = 0;
    g_motion_base_speed_cms = 10.0f;
    g_motion_distance_cm = 0.0f;
    g_motion_target_distance_cm = 0.0f;
    g_motion_target_turn_cm = 0.0f;
    g_motion_flags.state = MOTION_IDLE;
    g_motion_flags.busy = 0;
    g_motion_command_left_duty = 0;
    g_motion_command_right_duty = 0;

    motor_stop_all();
}

void motion_update(void)
{
    if (g_motion_flags.busy == 0U)
    {
        return;
    }

    motion_refresh_encoder_counts();
    g_motion_distance_cm = motion_average_wheel_distance_cm();

    switch ((motion_state_t)g_motion_flags.state)
    {
    case MOTION_FORWARD:
        motion_apply_straight_correction((INT)g_motion_command_left_duty,
                                         (INT)g_motion_command_right_duty);

        if (g_motion_distance_cm >= g_motion_target_distance_cm)
        {
            motion_stop();
        }
        break;

    case MOTION_BACKWARD:
        motion_apply_straight_correction((INT)g_motion_command_left_duty,
                                         (INT)g_motion_command_right_duty);

        if (g_motion_distance_cm >= g_motion_target_distance_cm)
        {
            motion_stop();
        }
        break;

    case MOTION_TURN_LEFT:
    case MOTION_TURN_RIGHT:
        motion_apply_turn_correction((INT)g_motion_command_left_duty,
                                     (INT)g_motion_command_right_duty);

        if (g_motion_distance_cm >= g_motion_target_turn_cm)
        {
            motion_stop();
        }
        break;

    case MOTION_IDLE:
    case MOTION_STOPPED:
    default:
        break;
    }
}

motion_status_t move_forward(float distance_cm)
{
    INT duty;

    if (distance_cm <= 0.0f)
    {
        return MOTION_INVALID_PARAM;
    }

    if (g_motion_flags.busy != 0U)
    {
        return MOTION_BUSY;
    }

    duty = motion_speed_to_duty(g_motion_base_speed_cms);

    g_motion_command_left_duty = (int8_t)motion_clamp_duty(duty + FORWARD_LEFT_TRIM_DUTY);
    g_motion_command_right_duty = (int8_t)motion_clamp_duty(duty + FORWARD_RIGHT_TRIM_DUTY);

    encoder_reset_counts();
    g_motion_left_ticks = 0;
    g_motion_right_ticks = 0;
    g_motion_distance_cm = 0.0f;
    g_motion_target_distance_cm = distance_cm;
    g_motion_target_turn_cm = 0.0f;

    motor_set_duty(MOTOR_1, (INT)g_motion_command_left_duty);
    motor_set_duty(MOTOR_2, (INT)g_motion_command_right_duty);

    g_motion_flags.state = MOTION_FORWARD;
    g_motion_flags.busy = 1U;

    return MOTION_OK;
}

motion_status_t move_backward(float distance_cm)
{
    INT duty;

    if (distance_cm <= 0.0f)
    {
        return MOTION_INVALID_PARAM;
    }

    if (g_motion_flags.busy != 0U)
    {
        return MOTION_BUSY;
    }

    duty = motion_speed_to_duty(g_motion_base_speed_cms);

    g_motion_command_left_duty = (int8_t)motion_clamp_duty(-(duty + BACKWARD_LEFT_TRIM_DUTY));
    g_motion_command_right_duty = (int8_t)motion_clamp_duty(-(duty + BACKWARD_RIGHT_TRIM_DUTY));

    encoder_reset_counts();
    g_motion_left_ticks = 0;
    g_motion_right_ticks = 0;
    g_motion_distance_cm = 0.0f;
    g_motion_target_distance_cm = distance_cm;
    g_motion_target_turn_cm = 0.0f;

    motor_set_duty(MOTOR_1, (INT)g_motion_command_left_duty);
    motor_set_duty(MOTOR_2, (INT)g_motion_command_right_duty);

    g_motion_flags.state = MOTION_BACKWARD;
    g_motion_flags.busy = 1U;

    return MOTION_OK;
}

motion_status_t turn_left(float angle_deg)
{
    INT duty;

    if (angle_deg <= 0.0f)
    {
        return MOTION_INVALID_PARAM;
    }

    if (g_motion_flags.busy != 0U)
    {
        return MOTION_BUSY;
    }

    duty = motion_speed_to_duty(g_motion_base_speed_cms);

    g_motion_command_left_duty = (int8_t)motion_clamp_duty(-(duty + TURN_TRIM_DUTY));
    g_motion_command_right_duty = (int8_t)motion_clamp_duty(duty);

    encoder_reset_counts();
    g_motion_left_ticks = 0;
    g_motion_right_ticks = 0;
    g_motion_distance_cm = 0.0f;
    g_motion_target_distance_cm = 0.0f;
    g_motion_target_turn_cm = motion_angle_to_turn_distance_left_cm(angle_deg);

    motor_set_duty(MOTOR_1, (INT)g_motion_command_left_duty);
    motor_set_duty(MOTOR_2, (INT)g_motion_command_right_duty);

    g_motion_flags.state = MOTION_TURN_LEFT;
    g_motion_flags.busy = 1U;

    return MOTION_OK;
}

motion_status_t turn_right(float angle_deg)
{
    INT duty;

    if (angle_deg <= 0.0f)
    {
        return MOTION_INVALID_PARAM;
    }

    if (g_motion_flags.busy != 0U)
    {
        return MOTION_BUSY;
    }

    duty = motion_speed_to_duty(g_motion_base_speed_cms);

    g_motion_command_left_duty = (int8_t)motion_clamp_duty(duty + TURN_TRIM_DUTY);
    g_motion_command_right_duty = (int8_t)motion_clamp_duty(-duty);

    encoder_reset_counts();
    g_motion_left_ticks = 0;
    g_motion_right_ticks = 0;
    g_motion_distance_cm = 0.0f;
    g_motion_target_distance_cm = 0.0f;
    g_motion_target_turn_cm = motion_angle_to_turn_distance_right_cm(angle_deg);

    motor_set_duty(MOTOR_1, (INT)g_motion_command_left_duty);
    motor_set_duty(MOTOR_2, (INT)g_motion_command_right_duty);

    g_motion_flags.state = MOTION_TURN_RIGHT;
    g_motion_flags.busy = 1U;

    return MOTION_OK;
}

motion_status_t motion_execute(motion_command_t command, float value)
{
    switch (command)
    {
    case CMD_FORWARD:
        return move_forward(value);

    case CMD_BACKWARD:
        return move_backward(value);

    case CMD_LEFT:
        return turn_left(value);

    case CMD_RIGHT:
        return turn_right(value);

    case CMD_STOP:
        motion_stop();
        return MOTION_OK;

    default:
        return MOTION_INVALID_PARAM;
    }
}

void motion_stop(void)
{
    motion_refresh_encoder_counts();
    g_motion_distance_cm = motion_average_wheel_distance_cm();

    motor_stop_all();

    g_motion_command_left_duty = 0;
    g_motion_command_right_duty = 0;
    g_motion_flags.state = MOTION_STOPPED;
    g_motion_flags.busy = 0U;
}

void motion_set_base_speed(float speed_cms)
{
    if (speed_cms > 0.0f)
    {
        g_motion_base_speed_cms = speed_cms;
    }
}

float motion_get_base_speed(void)
{
    return g_motion_base_speed_cms;
}

int32_t motion_get_left_ticks(void)
{
    motion_refresh_encoder_counts();
    return g_motion_left_ticks;
}

int32_t motion_get_right_ticks(void)
{
    motion_refresh_encoder_counts();
    return g_motion_right_ticks;
}

float motion_get_distance_cm(void)
{
    motion_refresh_encoder_counts();
    g_motion_distance_cm = motion_average_wheel_distance_cm();

    return g_motion_distance_cm;
}

motion_state_t motion_get_state(void)
{
    return (motion_state_t)g_motion_flags.state;
}

motion_feedback_t motion_get_feedback(void)
{
    motion_feedback_t feedback;

    motion_refresh_encoder_counts();
    g_motion_distance_cm = motion_average_wheel_distance_cm();

    feedback.left_ticks = g_motion_left_ticks;
    feedback.right_ticks = g_motion_right_ticks;
    feedback.left_speed_cms = 0.0f;
    feedback.right_speed_cms = 0.0f;
    feedback.distance_cm = g_motion_distance_cm;
    feedback.state = (motion_state_t)g_motion_flags.state;

    return feedback;
}

bool motion_is_busy(void)
{
    return (g_motion_flags.busy != 0U);
}

void motion_reset_encoders(void)
{
    encoder_reset_counts();

    g_motion_left_ticks = 0;
    g_motion_right_ticks = 0;
    g_motion_distance_cm = 0.0f;
    g_motion_target_distance_cm = 0.0f;
    g_motion_target_turn_cm = 0.0f;
}