/* Phase 7B: bounded assist for forward-diagonal tilt commands only.
 * No new wire fields: the existing 4-bit throttle remains in 0..15.
 * This function does NOT decide the mode; callers must first verify that
 * a valid forward-left / forward-right mode has been requested.
 */
#ifndef ROBOT_MANUAL_DIAGONAL_H
#define ROBOT_MANUAL_DIAGONAL_H

static inline unsigned int robot_manual_diagonal_throttle(
    unsigned int forward_throttle, float accel_x)
{
    /* Never create movement from a neutral throttle. */
    if (forward_throttle == 0U)
        return 0U;

    if (forward_throttle >= 15U)
        return 15U;

    const float steering_deadzone = 0.30f;
    const float full_side_tilt = 1.00f;
    const float maximum_extra_levels = 6.0f;
    float side = (accel_x < 0.0f) ? -accel_x : accel_x;

    /* Also leaves the throttle alone if the sensor value is NaN. */
    if (!(side > steering_deadzone))
        return forward_throttle;

    float fraction = (side - steering_deadzone) /
                     (full_side_tilt - steering_deadzone);
    if (fraction > 1.0f)
        fraction = 1.0f;

    unsigned int extra = (unsigned int)
        (fraction * maximum_extra_levels + 0.5f);
    unsigned int boosted = forward_throttle + extra;

    return (boosted > 15U) ? 15U : boosted;
}

#endif /* ROBOT_MANUAL_DIAGONAL_H */
