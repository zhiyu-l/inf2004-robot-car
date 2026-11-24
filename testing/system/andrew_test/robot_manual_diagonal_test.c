#include <assert.h>
#include <stdio.h>
#include "../../../app_program/subsystem4/robot_manual_diagonal.h"

int main(void)
{
    /* Old behavior preserved when the caller has no forward demand. */
    assert(robot_manual_diagonal_throttle(0U, 1.0f) == 0U);
    assert(robot_manual_diagonal_throttle(0U, -1.0f) == 0U);
    assert(robot_manual_diagonal_throttle(2U, 0.0f) == 2U);
    assert(robot_manual_diagonal_throttle(2U, 0.30f) == 2U);

    /* Strong left/right tilts get the same moderate assist. */
    assert(robot_manual_diagonal_throttle(2U, 1.0f) == 8U);
    assert(robot_manual_diagonal_throttle(2U, -1.0f) == 8U);
    assert(robot_manual_diagonal_throttle(2U, 0.80f) == 6U);
    assert(robot_manual_diagonal_throttle(2U, -0.80f) == 6U);

    /* Never exceeds the 4-bit throttle range. */
    assert(robot_manual_diagonal_throttle(14U, 1.0f) == 15U);
    assert(robot_manual_diagonal_throttle(15U, 1.0f) == 15U);
    assert(robot_manual_diagonal_throttle(2U, 2.0f) == 8U);
    assert(robot_manual_diagonal_throttle(2U, -2.0f) == 8U);

    puts("PASS: symmetric bounded diagonal assist; neutral and 4-bit limit preserved");
    return 0;
}
