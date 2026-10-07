#ifndef MOTION_CONTROL_H
#define MOTION_CONTROL_H

#include <tk/tkernel.h>
#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    MOTION_IDLE = 0,
    MOTION_FORWARD,
    MOTION_BACKWARD,
    MOTION_TURN_LEFT,
    MOTION_TURN_RIGHT,
    MOTION_STOPPED
} motion_state_t;

typedef enum
{
    MOTION_OK = 0,
    MOTION_BUSY,
    MOTION_INVALID_PARAM
} motion_status_t;

typedef enum
{
    CMD_FORWARD = 0,
    CMD_BACKWARD,
    CMD_LEFT,
    CMD_RIGHT,
    CMD_STOP
} motion_command_t;

typedef struct
{
    int32_t left_ticks;
    int32_t right_ticks;
    float left_speed_cms;
    float right_speed_cms;
    float distance_cm;
    motion_state_t state;
} motion_feedback_t;

/* Initialization and periodic update */
void motion_init(void);
void motion_update(void);
void motion_stop(void);

/*
 * Team-level command API
 * CMD_FORWARD / CMD_BACKWARD: value in cm
 * CMD_LEFT / CMD_RIGHT: value in degrees
 * CMD_STOP: value ignored
 */
motion_status_t motion_execute(motion_command_t command, float value);

/*
 * Low-level direct motion API
 * Use for testing, tuning, or internal motion dispatch.
 */
motion_status_t move_forward(float distance_cm);
motion_status_t move_backward(float distance_cm);
motion_status_t turn_left(float angle_deg);
motion_status_t turn_right(float angle_deg);

/* Motion configuration */
void motion_set_base_speed(float speed_cms);
float motion_get_base_speed(void);

/* Motion feedback */
int32_t motion_get_left_ticks(void);
int32_t motion_get_right_ticks(void);
float motion_get_distance_cm(void);
motion_state_t motion_get_state(void);
motion_feedback_t motion_get_feedback(void);
bool motion_is_busy(void);
void motion_reset_encoders(void);

#endif /* MOTION_CONTROL_H */