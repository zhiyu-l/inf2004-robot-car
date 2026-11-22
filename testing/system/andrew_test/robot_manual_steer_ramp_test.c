#include <assert.h>
#include <stdio.h>
#include "../../../app_program/manual/robot_manual_steer_ramp.h"

static void ramp(unsigned int left, unsigned int right,
                 int current_left, int current_right,
                 int target_left, int target_right,
                 int *out_left, int *out_right)
{
    robot_manual_steer_ramp_diagonal(
        left, right, current_left, current_right,
        target_left, target_right, 2, 6, out_left, out_right);
}

int main(void)
{
    int left, right;

    /* Forward 20/20 -> left 9/16: steer left on the first update. */
    ramp(1U, 0U, 20, 20, 9, 16, &left, &right);
    assert(left == 14 && right == 18 && left < right);

    /* Mirror for right-turn transitions. */
    ramp(0U, 1U, 20, 20, 16, 9, &left, &right);
    assert(left == 18 && right == 14 && left > right);

    /* From standstill, prioritize the outside wheel immediately. */
    ramp(1U, 0U, 0, 0, 9, 16, &left, &right);
    assert(left == 2 && right == 6);
    ramp(0U, 1U, 0, 0, 16, 9, &left, &right);
    assert(left == 6 && right == 2);

    /* Smoothly approach the target without overshooting. */
    ramp(1U, 0U, 14, 18, 9, 16, &left, &right);
    assert(left == 9 && right == 16);

    /* A reverse-to-forward transition must still pass through zero. */
    ramp(1U, 0U, -10, -10, 9, 16, &left, &right);
    assert(left == -8 && right == -8);

    /* A forward-to-reverse axis change cannot instantly invert a wheel. */
    assert(robot_manual_steer_ramp_axis(20, -16, 6) == 14);

    /* If no diagonal is requested, maintain the original ramp step. */
    ramp(0U, 0U, 20, 20, 9, 16, &left, &right);
    assert(left == 18 && right == 18);

    puts("PASS: steering-priority ramp, mirrored turns, reverse guard");
    return 0;
}
