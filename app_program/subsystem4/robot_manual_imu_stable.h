/* Phase 7E: safety-first tilt mode stabilizer for Pico #1 only.
 * Inputs are accelerations in g (NOT mg). No Wi-Fi or RTOS dependencies.
 * Do not change the 3-bit mode + 4-bit throttle protocol.
 */
#ifndef ROBOT_MANUAL_IMU_STABLE_H
#define ROBOT_MANUAL_IMU_STABLE_H

/* Mirrored from subsystem1's WIFI_DRIVE_MODE_* definitions.
 * A host regression test checks the expected protocol values. */
#define ROBOT_IMU_MODE_STOP          0U
#define ROBOT_IMU_MODE_FORWARD       1U
#define ROBOT_IMU_MODE_SPIN_LEFT     2U
#define ROBOT_IMU_MODE_FORWARD_LEFT  3U
#define ROBOT_IMU_MODE_SPIN_RIGHT    4U
#define ROBOT_IMU_MODE_FORWARD_RIGHT 5U
#define ROBOT_IMU_MODE_REVERSE       6U

typedef struct {
    unsigned int mode;
    unsigned int pending_spin;
} robot_manual_imu_stable_state;

static inline void robot_manual_imu_stable_reset(
    robot_manual_imu_stable_state *s)
{
    s->mode = ROBOT_IMU_MODE_STOP;
    s->pending_spin = ROBOT_IMU_MODE_STOP;
}

/* The accelerometer's ±2g full-scale clipping shows up around ±2.04g
 * in the current driver. Reject implausible samples rather than commanding
 * maximum throttle from a potentially corrupted reading.
 * The magnitude limits are conservative for hand-held tilt control;
 * rapid hand acceleration may intentionally trigger STOP. */
static inline int robot_manual_imu_sample_valid(float x, float y, float z)
{
    float magnitude_squared = x * x + y * y + z * z;
    return x > -1.6f && x < 1.6f &&
           y > -1.6f && y < 1.6f &&
           z > -1.6f && z < 1.6f &&
           magnitude_squared >= 0.04f &&
           magnitude_squared <= 2.56f;
}

/* Return the requested DRIVE mode. A false read or invalid sample
 * immediately returns STOP and forgets all pending movements.
 *
 * Forward: starts at y >= 0.40g, stays active down to y > 0.35g.
 * Steering: starts at |x| > 0.30g, releases below 0.22g.
 * Spin: needs TWO consecutive readings with |x| > 0.30g and
 *       |y| <= 0.25g; no immediate forward->spin jump.
 * Reverse is still immediate and always straight.
 */
static inline unsigned int robot_manual_imu_stable_step(
    robot_manual_imu_stable_state *s,
    int read_ok, float x, float y, float z)
{
    unsigned int previous = s->mode;
    unsigned int desired = ROBOT_IMU_MODE_STOP;
    unsigned int is_forward =
        previous == ROBOT_IMU_MODE_FORWARD ||
        previous == ROBOT_IMU_MODE_FORWARD_LEFT ||
        previous == ROBOT_IMU_MODE_FORWARD_RIGHT;

    if (!read_ok || !robot_manual_imu_sample_valid(x, y, z)) {
        robot_manual_imu_stable_reset(s);
        return ROBOT_IMU_MODE_STOP;
    }

    if (y < -0.35f) {
        s->pending_spin = ROBOT_IMU_MODE_STOP;
        s->mode = ROBOT_IMU_MODE_REVERSE;
        return s->mode;
    }

    if (y > 0.35f && (y >= 0.40f || is_forward)) {
        if (x > 0.45f ||
            (previous == ROBOT_IMU_MODE_FORWARD_LEFT && x > 0.22f)) {
            desired = ROBOT_IMU_MODE_FORWARD_LEFT;
        } else if (x < -0.45f ||
                   (previous == ROBOT_IMU_MODE_FORWARD_RIGHT && x < -0.22f)) {
            desired = ROBOT_IMU_MODE_FORWARD_RIGHT;
        } else {
            desired = ROBOT_IMU_MODE_FORWARD;
        }

        /* A single opposite-side sample could be hand acceleration.
         * Pass through straight-forward instead of instantly steering
         * the opposite way. The next consistent sample is accepted. */
        if ((previous == ROBOT_IMU_MODE_FORWARD_LEFT &&
             desired == ROBOT_IMU_MODE_FORWARD_RIGHT) ||
            (previous == ROBOT_IMU_MODE_FORWARD_RIGHT &&
             desired == ROBOT_IMU_MODE_FORWARD_LEFT)) {
            desired = ROBOT_IMU_MODE_FORWARD;
        }
        s->pending_spin = ROBOT_IMU_MODE_STOP;
        s->mode = desired;
        return s->mode;
    }

    /* Keep an already-entered spin while its gesture is held. */
    if (previous == ROBOT_IMU_MODE_SPIN_LEFT &&
        x > 0.25f && y >= -0.35f && y <= 0.35f) {
        s->pending_spin = ROBOT_IMU_MODE_STOP;
        return previous;
    }
    if (previous == ROBOT_IMU_MODE_SPIN_RIGHT &&
        x < -0.25f && y >= -0.35f && y <= 0.35f) {
        s->pending_spin = ROBOT_IMU_MODE_STOP;
        return previous;
    }

    /* Intentional spins must be held across two valid 200ms samples.
     * An isolated dip out of a diagonal turn therefore requests STOP,
     * not an abrupt reversal of one wheel. */
    if (y >= -0.25f && y <= 0.25f) {
        if (x > 0.30f)
            desired = ROBOT_IMU_MODE_SPIN_LEFT;
        else if (x < -0.30f)
            desired = ROBOT_IMU_MODE_SPIN_RIGHT;
    }

    if (desired == ROBOT_IMU_MODE_SPIN_LEFT ||
        desired == ROBOT_IMU_MODE_SPIN_RIGHT) {
        if (s->pending_spin == desired) {
            s->pending_spin = ROBOT_IMU_MODE_STOP;
            s->mode = desired;
            return s->mode;
        }
        s->pending_spin = desired;
        s->mode = ROBOT_IMU_MODE_STOP;
        return s->mode;
    }

    robot_manual_imu_stable_reset(s);
    return ROBOT_IMU_MODE_STOP;
}

#endif /* ROBOT_MANUAL_IMU_STABLE_H */
