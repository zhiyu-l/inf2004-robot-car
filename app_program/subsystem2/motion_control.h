#ifndef MOTION_CONTROL_H
#define MOTION_CONTROL_H
#include <tk/tkernel.h>
#include <stdbool.h>
#include <stdint.h>

typedef enum { MOTION_IDLE=0, MOTION_FORWARD, MOTION_BACKWARD,
    MOTION_TURN_LEFT, MOTION_TURN_RIGHT, MOTION_STOPPED, MOTION_FAULT } motion_state_t;
typedef enum { MOTION_OK=0, MOTION_BUSY, MOTION_INVALID_PARAM,
    MOTION_FAULTED } motion_status_t;
typedef enum { CMD_FORWARD=0, CMD_BACKWARD, CMD_LEFT, CMD_RIGHT,
    CMD_STOP } motion_command_t;
#define MOTION_DISTANCE_MAX_MM 10000U
#define MOTION_BASE_SPEED_MIN_MM_S 1U
#define MOTION_BASE_SPEED_MAX_MM_S 500U
#define MOTION_ANGLE_MAX_DECI_DEG 3600U
#define MOTION_FEEDBACK_DISTANCE_MAX_MM 16383U
#define MOTION_FAULT_NONE 0U
#define MOTION_FAULT_LEFT_ENCODER (1U<<0)
#define MOTION_FAULT_RIGHT_ENCODER (1U<<1)
#define MOTION_FAULT_MOTOR_IO (1U<<2)
/* New bit: missed control deadline/time failure or missing encoder progress.
 * This is a control fault, not proof of the physical cause of a stall. */
#define MOTION_FAULT_CONTROL (1U<<3)

typedef struct {
    int16_t left_ticks, right_ticks;
    int32_t left_speed_mm_s:10;
    int32_t right_speed_mm_s:10;
    uint32_t distance_mm:14;
    uint32_t state:3;
    uint32_t busy:1;
    uint32_t faults:4;
    uint32_t speed_valid:1;
} motion_feedback_t;

/* Diagnostics are value copies, never raw wire formats. Speeds use logical
 * forward-positive wheel signs (raw left encoder forward sign is negative).
 * sample_valid requires a fresh sample; feedback.speed_valid additionally
 * requires both speeds to fit the legacy +/-500 mm/s feedback range. */
typedef struct {
    float left_target_mm_s, right_target_mm_s;
    float left_measured_mm_s, right_measured_mm_s;
    int left_duty, right_duty;
    uint32_t sample_age_ms;
    bool sample_valid;
} motion_pid_feedback_t;

/* Drivers must already be initialised. All calls belong to the same owner
 * task/core, SMP=0. No ISR calls. Other tasks consume synchronised copies.
 * Init and stop preserve faults. Explicit stopped-state reset clears faults.
 * In experimental PID mode call motion_update every 10-20 ms while busy.
 * The default legacy path has no new clock/no-progress faults.
 * The inner speed loop samples
 * at >=50 ms; gaps over 250 ms latch MOTION_FAULT_CONTROL when observed.
 * No software polling loop guarantees a stop while its task cannot execute.
 */
void motion_init(void);
void motion_update(void);
void motion_stop(void);
motion_status_t motion_execute(motion_command_t command, float value);
motion_status_t move_forward(float distance_cm);
motion_status_t move_backward(float distance_cm);
motion_status_t turn_left(float angle_deg);
motion_status_t turn_right(float angle_deg);
/* Default legacy mode: 0.1..50 cm/s labels retain duty-mapping semantics.
 * Experimental S2_PID_ENABLED=1: actual speed targets, minimum 10 cm/s;
 * smaller requests fail without changing the previous setting. This is an
 * engineering restriction, not a measured supported operating range.
 * No automatic conversion of AUTO labels into faster physical targets. */
motion_status_t motion_set_base_speed(float speed_cms);
float motion_get_base_speed(void);
int32_t motion_get_left_ticks(void);
int32_t motion_get_right_ticks(void);
float motion_get_distance_cm(void);
motion_state_t motion_get_state(void);
motion_feedback_t motion_get_feedback(void);
motion_pid_feedback_t motion_get_pid_feedback(void);
bool motion_is_busy(void);
void motion_reset_encoders(void);
void motion_odometer_reset(void);
uint32_t motion_odometer_update(void);
#endif
