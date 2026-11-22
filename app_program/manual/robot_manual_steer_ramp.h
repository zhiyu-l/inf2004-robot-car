/* Phase 7C: steering-priority ramp for forward-diagonal commands only.
 * Avoids an initial equal-duty phase when steering from straight driving.
 * No changes to STOP, reverse, spin, or command bit packing.
 */
#ifndef ROBOT_MANUAL_STEER_RAMP_H
#define ROBOT_MANUAL_STEER_RAMP_H

static inline int robot_manual_steer_ramp_axis(int current, int target,
                                                int step)
{
    /* Preserve the existing reverse-direction rule: cross zero first. */
    if ((current > 0 && target < 0) ||
        (current < 0 && target > 0))
        target = 0;

    if (step < 1)
        step = 1;

    if (current < target)
    {
        current += step;
        if (current > target)
            current = target;
    }
    else if (current > target)
    {
        current -= step;
        if (current < target)
            current = target;
    }
    return current;
}

static inline void robot_manual_steer_ramp_diagonal(
    unsigned int is_forward_left, unsigned int is_forward_right,
    int current_left, int current_right,
    int target_left, int target_right,
    int normal_step, int priority_step,
    int *next_left, int *next_right)
{
    int left_step = normal_step;
    int right_step = normal_step;

    /* Only prioritize differential steering when both wheels are already
     * nonnegative and the target is a forward-only arc. When transitioning
     * from reverse/spin, retain the normal gradual stop-through-zero rule.
     */
    if (current_left >= 0 && current_right >= 0 &&
        target_left >= 0 && target_right >= 0)
    {
        if (is_forward_left && target_left < target_right)
        {
            /* Slow the inner (left) wheel and speed the outer (right). */
            if (current_left > target_left)
                left_step = priority_step;
            if (current_right < target_right)
                right_step = priority_step;
        }
        else if (is_forward_right && target_right < target_left)
        {
            /* Mirror precisely for right-hand steering. */
            if (current_right > target_right)
                right_step = priority_step;
            if (current_left < target_left)
                left_step = priority_step;
        }
    }

    *next_left = robot_manual_steer_ramp_axis(
        current_left, target_left, left_step);
    *next_right = robot_manual_steer_ramp_axis(
        current_right, target_right, right_step);
}

#endif /* ROBOT_MANUAL_STEER_RAMP_H */
