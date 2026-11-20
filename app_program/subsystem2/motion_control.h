#ifndef MOTION_CONTROL_H
#define MOTION_CONTROL_H

#include <tk/tkernel.h>
#include <stdbool.h>
#include <stdint.h>

/*
 * Public API enums.
 *
 * Enum parameters/return values retain normal C enum types.
 * Stored application state uses explicitly sized fields below.
 */
typedef enum
{
    MOTION_IDLE = 0,
    MOTION_FORWARD,
    MOTION_BACKWARD,
    MOTION_TURN_LEFT,
    MOTION_TURN_RIGHT,
    MOTION_STOPPED,
    MOTION_FAULT
} motion_state_t;

typedef enum
{
    MOTION_OK = 0,
    MOTION_BUSY,
    MOTION_INVALID_PARAM,
    MOTION_FAULTED
} motion_status_t;

typedef enum
{
    CMD_FORWARD = 0,
    CMD_BACKWARD,
    CMD_LEFT,
    CMD_RIGHT,
    CMD_STOP
} motion_command_t;

/*
 * Application limits for the revised implementation.
 *
 * Distance resolution: 1 mm = 0.1 cm.
 * Speed resolution: 1 mm/s = 0.1 cm/s.
 * Angle resolution: 0.1 degree.
 *
 * These are deliberate bounded application ranges, not hardware limits.
 */
#define MOTION_DISTANCE_MAX_MM          (10000U)
#define MOTION_BASE_SPEED_MIN_MM_S       (1U)
#define MOTION_BASE_SPEED_MAX_MM_S       (500U)
#define MOTION_ANGLE_MAX_DECI_DEG        (3600U)

/*
 * Feedback distance has a wider range than the command limit.
 * This provides room for measured overshoot.
 *
 * Encoded range: 0 through 16383 mm, requiring 14 bits.
 */
#define MOTION_FEEDBACK_DISTANCE_MAX_MM  (16383U)

/*
 * Shared motion fault bitmask.
 *
 * The encoder overflow masks use the same bit positions as encoder.h.
 * Motor I/O failure means a motor API call returned an error;
 * it is not a physical motor-stall detector.
 */
#define MOTION_FAULT_NONE                (0U)
#define MOTION_FAULT_LEFT_ENCODER        (1U << 0)
#define MOTION_FAULT_RIGHT_ENCODER       (1U << 1)
#define MOTION_FAULT_MOTOR_IO            (1U << 2)

/*
 * Compact application feedback.
 *
 * left_ticks/right_ticks:
 *     -32768 through +32767, signed 16-bit counts.
 *
 * left_speed_mm_s/right_speed_mm_s:
 *     intended valid range -500 through +500 mm/s.
 *     signed 10-bit fields.
 *     Ignore both values unless speed_valid is 1.
 *
 * distance_mm:
 *     non-negative average wheel-travel magnitude.
 *     0 through 16383 mm, 14 bits.
 *
 * state:
 *     seven defined states, 3 bits.
 *
 * busy:
 *     0 or 1, 1 bit.
 *
 * faults:
 *     three independent fault flags, 3 bits.
 *
 * speed_valid:
 *     0 or 1, 1 bit.
 *
 * Compiler padding/layout is implementation-defined.
 * Measure sizeof(motion_feedback_t) on the actual target.
 * Do not transmit this struct's raw memory as a wire format.
 */
typedef struct
{
    int16_t left_ticks;
    int16_t right_ticks;

    int32_t left_speed_mm_s  : 10;
    int32_t right_speed_mm_s : 10;

    uint32_t distance_mm : 14;
    uint32_t state : 3;
    uint32_t busy : 1;
    uint32_t faults : 3;
    uint32_t speed_valid : 1;
} motion_feedback_t;

/*
 * Initialise application motion state.
 *
 * motor_init() and encoder_init() must already have succeeded.
 * Initialisation must not clear a hardware fault by assumption.
 */
void motion_init(void);

/*
 * Periodic owner-task update.
 *
 * Must be called repeatedly while motion is active.
 * The implementation must check encoder and motor API faults.
 */
void motion_update(void);

/*
 * Stop movement without automatically clearing latched faults.
 */
void motion_stop(void);

/*
 * Team-level command API.
 *
 * CMD_FORWARD / CMD_BACKWARD:
 *     value in cm, supported range 0.1 through 1000.0 cm.
 *
 * CMD_LEFT / CMD_RIGHT:
 *     value in degrees, supported range 0.1 through 360.0 degrees.
 *
 * CMD_STOP:
 *     value ignored.
 *
 * Valid finite inputs are converted to fixed-point application data.
 * Fractional inputs are rounded to the nearest supported unit.
 *
 * MOTION_OK means accepted, not completed.
 * Completion requires periodic motion_update() calls.
 *
 * New movement must be rejected while faults remain latched.
 */
motion_status_t motion_execute(
    motion_command_t command,
    float value
);

/* Direct command wrappers using the same ranges and units. */
motion_status_t move_forward(float distance_cm);
motion_status_t move_backward(float distance_cm);
motion_status_t turn_left(float angle_deg);
motion_status_t turn_right(float angle_deg);

/*
 * Base-speed setting:
 *     supported range 0.1 through 50.0 cm/s.
 *     stored internally in mm/s.
 *
 * Invalid/non-finite inputs leave the previous setting unchanged and return
 * MOTION_INVALID_PARAM. When a command is active, its motor duties are
 * updated immediately; a motor I/O failure returns MOTION_FAULTED.
 *
 * This remains a duty-mapped setting unless measured-speed
 * closed-loop control is implemented.
 */
motion_status_t motion_set_base_speed(float speed_cms);
float motion_get_base_speed(void);

/*
 * Convenience getters preserve the existing API return types.
 * They convert from compact internal application data.
 */
int32_t motion_get_left_ticks(void);
int32_t motion_get_right_ticks(void);
float motion_get_distance_cm(void);
motion_state_t motion_get_state(void);
motion_feedback_t motion_get_feedback(void);
bool motion_is_busy(void);

/*
 * Explicit stopped-state reset/recovery.
 *
 * Must not reset counters during active movement.
 * Clears encoder counters and their overflow flags.
 * A motor I/O fault must not be cleared without a successful
 * motor stop attempt.
 *
 * Matching behaviour must be implemented in motion_control.c.
 */
void motion_reset_encoders(void);

/*
 * Cumulative odometer (car-centre distance, mm), independent of the
 * per-command distance above: not cleared by motion_execute() or
 * motion_reset_encoders(). Reset sets zero at the current position;
 * update samples the encoders, accumulates, and returns the total.
 * Call from the motion-owning task, as the rest of this API.
 */
void motion_odometer_reset(void);
uint32_t motion_odometer_update(void);

/*
 * Concurrency contract:
 *
 * One task owns the motion API.
 * That task must satisfy encoder.c's same-core access contract.
 * Use SMP=0 for the present isolated bench test.
 *
 * Other tasks must obtain copied feedback via a synchronised
 * queue/mailbox or another properly synchronised interface.
 * Packing does not make concurrent access atomic.
 */

#endif /* MOTION_CONTROL_H */