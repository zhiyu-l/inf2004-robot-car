#include "motion_control.h"
#include "motor.h"
#include "encoder.h"

#include <stdint.h>

/*
 * Retain the existing calibration:
 * wheel diameter = 74 mm
 * counts/revolution = 630
 *
 * Circumference rounded to micrometres:
 * pi * 74 mm = approximately 232478 um.
 */
#define WHEEL_CIRCUMFERENCE_UM       (232478U)
#define LEFT_COUNTS_PER_REV          (630U)
#define RIGHT_COUNTS_PER_REV         (630U)

/* Existing straight-line duty trims. */
#define FORWARD_LEFT_TRIM_DUTY       (0)
#define FORWARD_RIGHT_TRIM_DUTY      (2)
#define BACKWARD_LEFT_TRIM_DUTY      (0)
#define BACKWARD_RIGHT_TRIM_DUTY     (16)

/*
 * Measured drive-wheel center-to-center track, used for both turn targets
 * and the obstacle-bypass encoder angle estimate.
 */
#define TURN_TRACK_LEFT_MM           (110U)
#define TURN_TRACK_RIGHT_MM          (110U)
#define TURN_TRIM_DUTY               (0)

/*
 * Original TURN_KP = 0.12 duty/cm.
 * Equivalent integer calculation:
 * correction = error_mm * 12 / 1000.
 */
#define TURN_KP_NUMERATOR            (12)
#define TURN_KP_DENOMINATOR          (1000)
#define TURN_SLOWDOWN_REMAINING_MM   (25U)
#define TURN_MIN_APPROACH_DUTY       (16U)
#define STRAIGHT_CORRECTION_SCALE_UM (5000)
#define STRAIGHT_CORRECTION_MAX_DUTY  (8)

#define PI_SCALED                    (314159U)
#define PI_SCALE                     (100000U)

/*
 * One task owns this structure.
 * No other task or ISR may directly access it.
 *
 * Application fields:
 * speed_mm_s : 1..500, 9 bits
 * distance_mm: 0..16383, 14 bits
 * target_mm  : 0..10000, 14 bits
 * state      : seven states, 3 bits
 * busy       : Boolean, 1 bit
 * faults     : shared fault mask, 3 bits
 *
 * Encoder counts are not duplicated in persistent motion storage.
 */
typedef struct
{
    uint32_t speed_mm_s : 9;
    uint32_t distance_mm : 14;
    uint32_t target_mm : 14;
    uint32_t state : 3;
    uint32_t busy : 1;
    uint32_t faults : 3;

    int8_t left_duty;
    int8_t right_duty;
} motion_data_t;

static motion_data_t g_motion = {
    .speed_mm_s = 100U,
    .state = MOTION_IDLE
};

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

static INT motion_speed_to_duty(void)
{
    INT duty;

    /* mm/s divided by 10 gives cm/s. */
    duty = (INT)(((UINT)g_motion.speed_mm_s * 3U) / 10U);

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

/*
 * Promote before negation so that -32768 is handled safely.
 */
static uint32_t motion_tick_magnitude(int16_t ticks)
{
    int32_t value = (int32_t)ticks;

    return (value < 0) ? (uint32_t)(-value) : (uint32_t)value;
}

/*
 * Calculate wheel travel in micrometres.
 * Wide arithmetic intermediates prevent multiplication overflow.
 * They are not persistent application fields.
 */
static uint32_t motion_ticks_to_um(
    int16_t ticks,
    uint32_t counts_per_rev
)
{
    uint64_t numerator;

    numerator = (uint64_t)motion_tick_magnitude(ticks) *
                WHEEL_CIRCUMFERENCE_UM;

    return (uint32_t)(numerator / counts_per_rev);
}

static uint32_t motion_average_mm(const ENCODER_COUNTS *counts)
{
    uint32_t left_um;
    uint32_t right_um;

    left_um = motion_ticks_to_um(
        counts->left,
        LEFT_COUNTS_PER_REV
    );

    right_um = motion_ticks_to_um(
        counts->right,
        RIGHT_COUNTS_PER_REV
    );

    /*
     * Average the two wheel distances, then convert to mm.
     * Truncation avoids reporting a rounded-up target prematurely.
     */
    return (left_um + right_um) / 2000U;
}

/*
 * Stop output and latch a fault.
 * Do not automatically clear faults when stopping.
 */
static void motion_latch_fault(UINT faults)
{
    g_motion.faults =
        (UINT)g_motion.faults | faults;

    g_motion.busy = 0U;
    g_motion.state = MOTION_FAULT;
    g_motion.left_duty = 0;
    g_motion.right_duty = 0;

    if (motor_stop_all() != E_OK)
    {
        g_motion.faults =
            (UINT)g_motion.faults | MOTION_FAULT_MOTOR_IO;
    }
}

/*
 * Refresh measured distance and latch newly observed encoder faults.
 * A getter may therefore stop motion when it discovers a fault.
 */
static void motion_read_counts(ENCODER_COUNTS *counts)
{
    uint32_t distance_mm;
    UINT faults;

    encoder_get_counts(counts);

    distance_mm = motion_average_mm(counts);

    if (distance_mm > MOTION_FEEDBACK_DISTANCE_MAX_MM)
    {
        distance_mm = MOTION_FEEDBACK_DISTANCE_MAX_MM;
    }

    g_motion.distance_mm = distance_mm;

    faults = (UINT)counts->faults;

    if ((faults & ~(UINT)g_motion.faults) != 0U)
    {
        motion_latch_fault(faults);
    }
}

/*
 * Both writes must succeed.
 * If either fails, attempt to stop both motors and latch a fault.
 */
static bool motion_apply_duties(INT left, INT right)
{
    if (motor_set_duty(MOTOR_1, left) != E_OK)
    {
        motion_latch_fault(MOTION_FAULT_MOTOR_IO);
        return false;
    }

    if (motor_set_duty(MOTOR_2, right) != E_OK)
    {
        motion_latch_fault(MOTION_FAULT_MOTOR_IO);
        return false;
    }

    return true;
}

/*
 * Range comparisons also reject NaN and infinities before conversion.
 * Call only with positive, bounded application quantities.
 */
static bool motion_quantise(
    float value,
    float minimum,
    float maximum,
    float scale,
    uint32_t *result
)
{
    if (!(value >= minimum && value <= maximum))
    {
        return false;
    }

    *result = (uint32_t)(value * scale + 0.5f);
    return true;
}

static uint32_t motion_turn_target_mm(
    uint32_t angle_deci_deg,
    uint32_t track_mm
)
{
    uint64_t numerator;
    uint64_t denominator;

    /*
     * distance = pi * track * angle / 360.
     * angle_deci_deg stores tenths of a degree.
     */
    numerator = (uint64_t)PI_SCALED *
                track_mm *
                angle_deci_deg;

    denominator = (uint64_t)PI_SCALE * 3600U;

    return (uint32_t)(
        (numerator + denominator / 2U) / denominator
    );
}

/*
 * Per-wheel trim for an in-place turn. Each wheel gets the same trim it
 * gets when driving straight in that direction: in a spin one wheel runs
 * forward and the other backward. The right motor is weak in reverse
 * (BACKWARD_RIGHT_TRIM_DUTY), and without this trim it stalled in RIGHT
 * turns, aborting AUTO with encoder inactivity.
 *   TURN_LEFT : left backward, right forward
 *   TURN_RIGHT: left forward,  right backward
 */
static INT motion_turn_wheel_trim(motion_state_t state, bool left_wheel)
{
    if (state == MOTION_TURN_LEFT)
    {
        return left_wheel ? BACKWARD_LEFT_TRIM_DUTY : FORWARD_RIGHT_TRIM_DUTY;
    }
    return left_wheel ? FORWARD_LEFT_TRIM_DUTY : BACKWARD_RIGHT_TRIM_DUTY;
}

/*
 * Ramp one wheel's turn duty down over the last TURN_SLOWDOWN_REMAINING_MM.
 * floor = TURN_MIN_APPROACH_DUTY + that wheel's trim, so the ramp never
 * removes the trim a weak wheel needs to keep moving.
 */
static INT motion_turn_approach_duty(INT duty, uint32_t remaining_mm,
                                     INT trim)
{
    uint32_t magnitude = (uint32_t)(duty < 0 ? -duty : duty);
    uint32_t floor_magnitude = TURN_MIN_APPROACH_DUTY + (uint32_t)trim;
    uint32_t ramped_magnitude;

    if (remaining_mm >= TURN_SLOWDOWN_REMAINING_MM ||
        magnitude <= floor_magnitude) {
        return duty;
    }

    ramped_magnitude = floor_magnitude +
        ((magnitude - floor_magnitude) * remaining_mm) /
            TURN_SLOWDOWN_REMAINING_MM;
    return duty < 0 ? -(INT)ramped_magnitude : (INT)ramped_magnitude;
}

static motion_status_t motion_begin(
    motion_state_t state,
    uint32_t target_mm,
    INT left_duty,
    INT right_duty
)
{
    ENCODER_COUNTS counts;

    motion_read_counts(&counts);

    if (g_motion.faults != MOTION_FAULT_NONE)
    {
        return MOTION_FAULTED;
    }

    if (g_motion.busy != 0U)
    {
        return MOTION_BUSY;
    }

    if (motor_stop_all() != E_OK)
    {
        motion_latch_fault(MOTION_FAULT_MOTOR_IO);
        return MOTION_FAULTED;
    }

    /* Stopped-state command boundary. */
    encoder_reset_counts();
    motion_read_counts(&counts);

    if (g_motion.faults != MOTION_FAULT_NONE)
    {
        return MOTION_FAULTED;
    }

    g_motion.distance_mm = 0U;
    g_motion.target_mm = target_mm;
    g_motion.left_duty = (int8_t)motion_clamp_duty(left_duty);
    g_motion.right_duty = (int8_t)motion_clamp_duty(right_duty);

    if (!motion_apply_duties(
            (INT)g_motion.left_duty,
            (INT)g_motion.right_duty))
    {
        return MOTION_FAULTED;
    }

    g_motion.state = (UINT)state;
    g_motion.busy = 1U;

    return MOTION_OK;
}

void motion_init(void)
{
    ENCODER_COUNTS counts;

    /*
     * Drivers must already be initialised.
     * Preserve existing latched motion faults on repeated calls.
     */
    g_motion.busy = 0U;
    g_motion.left_duty = 0;
    g_motion.right_duty = 0;
    g_motion.target_mm = 0U;
    g_motion.distance_mm = 0U;
    g_motion.speed_mm_s = 100U;

    if (motor_stop_all() != E_OK)
    {
        motion_latch_fault(MOTION_FAULT_MOTOR_IO);
    }

    motion_read_counts(&counts);

    g_motion.state =
        (g_motion.faults != MOTION_FAULT_NONE) ?
        MOTION_FAULT : MOTION_IDLE;
}

void motion_update(void)
{
    ENCODER_COUNTS counts;
    uint32_t remaining_mm;
    INT turn_left_duty;
    INT turn_right_duty;
    int32_t error_um;
    INT correction;

    if (g_motion.busy == 0U)
    {
        return;
    }

    motion_read_counts(&counts);

    if (g_motion.faults != MOTION_FAULT_NONE)
    {
        return;
    }

    /*
     * Check completion before applying another motor command.
     */
    if ((UINT)g_motion.distance_mm >= (UINT)g_motion.target_mm)
    {
        motion_stop();
        return;
    }

    switch ((motion_state_t)g_motion.state)
    {
    case MOTION_FORWARD:
    case MOTION_BACKWARD:
        /*
         * Keep both straight-line segments aligned with the chassis
         * heading.  The fixed duty trims remove the average motor mismatch,
         * while this encoder correction removes the residual drift that was
         * previously accumulated during the return-forward segment.
         */
        error_um =
            (int32_t)motion_ticks_to_um(
                counts.left,
                LEFT_COUNTS_PER_REV
            ) -
            (int32_t)motion_ticks_to_um(
                counts.right,
                RIGHT_COUNTS_PER_REV
            );

        /*
         * Use one duty-count per 5 mm of travel imbalance to react
         * sooner during the short AUTO bypass diagonals. Bound the
         * correction so a large count mismatch cannot abruptly reverse
         * a wheel or overwhelm the base driving duty.
         */
        correction = (INT)(error_um / STRAIGHT_CORRECTION_SCALE_UM);
        if (correction > STRAIGHT_CORRECTION_MAX_DUTY) {
            correction = STRAIGHT_CORRECTION_MAX_DUTY;
        } else if (correction < -STRAIGHT_CORRECTION_MAX_DUTY) {
            correction = -STRAIGHT_CORRECTION_MAX_DUTY;
        }

        if (g_motion.state == MOTION_FORWARD)
        {
            (void)motion_apply_duties(
                motion_clamp_duty(
                    (INT)g_motion.left_duty - correction
                ),
                motion_clamp_duty(
                    (INT)g_motion.right_duty + correction
                )
            );
        }
        else
        {
            (void)motion_apply_duties(
                motion_clamp_duty(
                    (INT)g_motion.left_duty + correction
                ),
                motion_clamp_duty(
                    (INT)g_motion.right_duty - correction
                )
            );
        }
        break;

    case MOTION_TURN_LEFT:
    case MOTION_TURN_RIGHT:
        remaining_mm = (UINT)g_motion.target_mm -
            (UINT)g_motion.distance_mm;
        turn_left_duty = motion_turn_approach_duty(
            (INT)g_motion.left_duty, remaining_mm,
            motion_turn_wheel_trim((motion_state_t)g_motion.state, true));
        turn_right_duty = motion_turn_approach_duty(
            (INT)g_motion.right_duty, remaining_mm,
            motion_turn_wheel_trim((motion_state_t)g_motion.state, false));
        error_um =
            (int32_t)motion_ticks_to_um(
                counts.left,
                LEFT_COUNTS_PER_REV
            ) -
            (int32_t)motion_ticks_to_um(
                counts.right,
                RIGHT_COUNTS_PER_REV
            );

        /*
         * Convert um to mm inside the scaled calculation.
         * int64_t avoids overflow in the intermediate product.
         *
         * Preserve the original signed-duty correction formula.
         */
        correction = (INT)(
            ((int64_t)error_um * TURN_KP_NUMERATOR) /
            ((int64_t)TURN_KP_DENOMINATOR * 1000)
        );

        (void)motion_apply_duties(
            motion_clamp_duty(
                turn_left_duty - correction
            ),
            motion_clamp_duty(
                turn_right_duty + correction
            )
        );
        break;

    default:
        motion_stop();
        break;
    }
}

motion_status_t move_forward(float distance_cm)
{
    uint32_t target_mm;
    INT duty;

    if (!motion_quantise(
            distance_cm,
            0.1f,
            (float)MOTION_DISTANCE_MAX_MM / 10.0f,
            10.0f,
            &target_mm))
    {
        return MOTION_INVALID_PARAM;
    }

    duty = motion_speed_to_duty();

    return motion_begin(
        MOTION_FORWARD,
        target_mm,
        duty + FORWARD_LEFT_TRIM_DUTY,
        duty + FORWARD_RIGHT_TRIM_DUTY
    );
}

motion_status_t move_backward(float distance_cm)
{
    uint32_t target_mm;
    INT duty;

    if (!motion_quantise(
            distance_cm,
            0.1f,
            (float)MOTION_DISTANCE_MAX_MM / 10.0f,
            10.0f,
            &target_mm))
    {
        return MOTION_INVALID_PARAM;
    }

    duty = motion_speed_to_duty();

    return motion_begin(
        MOTION_BACKWARD,
        target_mm,
        -(duty + BACKWARD_LEFT_TRIM_DUTY),
        -(duty + BACKWARD_RIGHT_TRIM_DUTY)
    );
}

motion_status_t turn_left(float angle_deg)
{
    uint32_t angle_deci_deg;
    uint32_t target_mm;
    INT duty;

    if (!motion_quantise(
            angle_deg,
            0.1f,
            (float)MOTION_ANGLE_MAX_DECI_DEG / 10.0f,
            10.0f,
            &angle_deci_deg))
    {
        return MOTION_INVALID_PARAM;
    }

    target_mm = motion_turn_target_mm(
        angle_deci_deg,
        TURN_TRACK_LEFT_MM
    );

    /*
     * A positive command below one representable millimetre
     * cannot be executed faithfully with this target format.
     */
    if (target_mm == 0U)
    {
        return MOTION_INVALID_PARAM;
    }

    duty = motion_speed_to_duty();

    return motion_begin(
        MOTION_TURN_LEFT,
        target_mm,
        -(duty + TURN_TRIM_DUTY +
          motion_turn_wheel_trim(MOTION_TURN_LEFT, true)),
        duty + motion_turn_wheel_trim(MOTION_TURN_LEFT, false)
    );
}

motion_status_t turn_right(float angle_deg)
{
    uint32_t angle_deci_deg;
    uint32_t target_mm;
    INT duty;

    if (!motion_quantise(
            angle_deg,
            0.1f,
            (float)MOTION_ANGLE_MAX_DECI_DEG / 10.0f,
            10.0f,
            &angle_deci_deg))
    {
        return MOTION_INVALID_PARAM;
    }

    target_mm = motion_turn_target_mm(
        angle_deci_deg,
        TURN_TRACK_RIGHT_MM
    );

    if (target_mm == 0U)
    {
        return MOTION_INVALID_PARAM;
    }

    duty = motion_speed_to_duty();

    return motion_begin(
        MOTION_TURN_RIGHT,
        target_mm,
        duty + TURN_TRIM_DUTY +
            motion_turn_wheel_trim(MOTION_TURN_RIGHT, true),
        -(duty + motion_turn_wheel_trim(MOTION_TURN_RIGHT, false))
    );
}

motion_status_t motion_execute(
    motion_command_t command,
    float value
)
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

        return (g_motion.faults == MOTION_FAULT_NONE) ?
               MOTION_OK : MOTION_FAULTED;

    default:
        return MOTION_INVALID_PARAM;
    }
}

void motion_stop(void)
{
    ENCODER_COUNTS counts;

    /*
     * Stop output first, before feedback processing.
     */
    if (motor_stop_all() != E_OK)
    {
        g_motion.faults =
            (UINT)g_motion.faults | MOTION_FAULT_MOTOR_IO;
    }

    g_motion.busy = 0U;
    g_motion.left_duty = 0;
    g_motion.right_duty = 0;

    motion_read_counts(&counts);

    g_motion.state =
        (g_motion.faults != MOTION_FAULT_NONE) ?
        MOTION_FAULT : MOTION_STOPPED;
}

motion_status_t motion_set_base_speed(float speed_cms)
{
    uint32_t speed_mm_s;
    INT duty;
    INT left_duty;
    INT right_duty;

    if (!motion_quantise(
            speed_cms,
            (float)MOTION_BASE_SPEED_MIN_MM_S / 10.0f,
            (float)MOTION_BASE_SPEED_MAX_MM_S / 10.0f,
            10.0f,
            &speed_mm_s)) {
        return MOTION_INVALID_PARAM;
    }

    if (g_motion.faults != MOTION_FAULT_NONE) return MOTION_FAULTED;
    g_motion.speed_mm_s = speed_mm_s;

    if (g_motion.busy == 0U) return MOTION_OK;

    duty = motion_speed_to_duty();
    switch ((motion_state_t)g_motion.state) {
    case MOTION_FORWARD:
        left_duty = duty + FORWARD_LEFT_TRIM_DUTY;
        right_duty = duty + FORWARD_RIGHT_TRIM_DUTY;
        break;
    case MOTION_BACKWARD:
        left_duty = -(duty + BACKWARD_LEFT_TRIM_DUTY);
        right_duty = -(duty + BACKWARD_RIGHT_TRIM_DUTY);
        break;
    case MOTION_TURN_LEFT:
        left_duty = -(duty + TURN_TRIM_DUTY +
                      motion_turn_wheel_trim(MOTION_TURN_LEFT, true));
        right_duty = duty + motion_turn_wheel_trim(MOTION_TURN_LEFT, false);
        break;
    case MOTION_TURN_RIGHT:
        left_duty = duty + TURN_TRIM_DUTY +
                    motion_turn_wheel_trim(MOTION_TURN_RIGHT, true);
        right_duty = -(duty + motion_turn_wheel_trim(MOTION_TURN_RIGHT, false));
        break;
    default:
        motion_stop();
        return MOTION_FAULTED;
    }

    g_motion.left_duty = (int8_t)motion_clamp_duty(left_duty);
    g_motion.right_duty = (int8_t)motion_clamp_duty(right_duty);
    if (!motion_apply_duties(
            (INT)g_motion.left_duty,
            (INT)g_motion.right_duty)) {
        return MOTION_FAULTED;
    }
    return MOTION_OK;
}

float motion_get_base_speed(void)
{
    return (float)g_motion.speed_mm_s / 10.0f;
}

int32_t motion_get_left_ticks(void)
{
    ENCODER_COUNTS counts;

    motion_read_counts(&counts);
    return (int32_t)counts.left;
}

int32_t motion_get_right_ticks(void)
{
    ENCODER_COUNTS counts;

    motion_read_counts(&counts);
    return (int32_t)counts.right;
}

float motion_get_distance_cm(void)
{
    ENCODER_COUNTS counts;

    motion_read_counts(&counts);
    return (float)g_motion.distance_mm / 10.0f;
}

motion_state_t motion_get_state(void)
{
    return (motion_state_t)g_motion.state;
}

motion_feedback_t motion_get_feedback(void)
{
    ENCODER_COUNTS counts;
    motion_feedback_t feedback = {0};

    motion_read_counts(&counts);

    feedback.left_ticks = counts.left;
    feedback.right_ticks = counts.right;

    /*
     * Speed estimation is not implemented in the existing controller.
     * Never label placeholder zeros as measured speed.
     */
    feedback.left_speed_mm_s = 0;
    feedback.right_speed_mm_s = 0;
    feedback.speed_valid = 0U;

    feedback.distance_mm = g_motion.distance_mm;
    feedback.state = g_motion.state;
    feedback.busy = g_motion.busy;
    feedback.faults = g_motion.faults;

    return feedback;
}

bool motion_is_busy(void)
{
    return g_motion.busy != 0U;
}

void motion_reset_encoders(void)
{
    ENCODER_COUNTS counts;

    /*
     * Refuse an active-move reset.
     * Caller must first stop the movement.
     */
    if (g_motion.busy != 0U)
    {
        return;
    }

    if (motor_stop_all() != E_OK)
    {
        motion_latch_fault(MOTION_FAULT_MOTOR_IO);
        return;
    }

    encoder_reset_counts();
    encoder_get_counts(&counts);

    /*
     * A successful stop permits clearing the motor-I/O latch.
     * Retain any encoder faults still reported after reset.
     */
    g_motion.faults = (UINT)counts.faults;
    g_motion.distance_mm = motion_average_mm(&counts);
    g_motion.target_mm = 0U;
    g_motion.left_duty = 0;
    g_motion.right_duty = 0;

    g_motion.state =
        (g_motion.faults != MOTION_FAULT_NONE) ?
        MOTION_FAULT : MOTION_STOPPED;
}

/*
 * Odometer: car-centre distance travelled since motion_odometer_reset().
 *
 * Built on encoder_get_odometer(), which motion_execute() and
 * motion_reset_encoders() never clear, so the total survives every
 * command boundary and also counts MANUAL driving (direct motor duty).
 *
 * Wheel sign convention, measured on the car: driving FORWARD makes the
 * left count fall and the right count rise (e.g. "encoder delta L=-1174
 * R=1147"). Centre travel per sample is therefore |dR - dL| / 2 edges.
 * A spin in place moves both counts the same way and adds ~0.
 * Reverse travel is added as distance too (absolute value per sample),
 * so sample often (each control-loop pass) to avoid cancellation.
 */
#define ODOMETER_LEFT_FORWARD_SIGN   (-1)
#define ODOMETER_RIGHT_FORWARD_SIGN  (1)

static int32_t g_odometer_last_left;
static int32_t g_odometer_last_right;
static uint64_t g_odometer_um;

void motion_odometer_reset(void)
{
    encoder_get_odometer(&g_odometer_last_left, &g_odometer_last_right);
    g_odometer_um = 0U;
}

uint32_t motion_odometer_update(void)
{
    int32_t left;
    int32_t right;
    int32_t centre_x2;
    uint32_t edges_x2;

    encoder_get_odometer(&left, &right);

    centre_x2 =
        ODOMETER_LEFT_FORWARD_SIGN * (int32_t)(left - g_odometer_last_left) +
        ODOMETER_RIGHT_FORWARD_SIGN * (int32_t)(right - g_odometer_last_right);
    g_odometer_last_left = left;
    g_odometer_last_right = right;

    edges_x2 = (centre_x2 < 0) ? (uint32_t)(-centre_x2) : (uint32_t)centre_x2;

    /* Both wheels share the same counts per revolution today. */
    g_odometer_um += ((uint64_t)edges_x2 * WHEEL_CIRCUMFERENCE_UM) /
                     (2U * LEFT_COUNTS_PER_REV);

    return (uint32_t)(g_odometer_um / 1000U);
}
