#include <assert.h>
#include <stdio.h>
#include "../../../app_program/subsystem4/robot_manual_imu_stable.h"
#include "../../../app_program/subsystem4/robot_manual_diagonal.h"

/* Subsystem 1's existing 3-bit mode layout must remain unchanged. */
static void protocol_layout(void)
{
    assert(ROBOT_IMU_MODE_STOP == 0U);
    assert(ROBOT_IMU_MODE_FORWARD == 1U);
    assert(ROBOT_IMU_MODE_SPIN_LEFT == 2U);
    assert(ROBOT_IMU_MODE_FORWARD_LEFT == 3U);
    assert(ROBOT_IMU_MODE_SPIN_RIGHT == 4U);
    assert(ROBOT_IMU_MODE_FORWARD_RIGHT == 5U);
    assert(ROBOT_IMU_MODE_REVERSE == 6U);
    assert((3U | (11U << 3)) == 91U);
}

int main(void)
{
    robot_manual_imu_stable_state s = {0U, 0U};
    protocol_layout();

    /* A natural upright neutral gesture stays stopped. */
    assert(robot_manual_imu_stable_step(&s, 1, 0.0f, 0.0f, -1.0f) == 0U);
    assert(robot_manual_imu_stable_step(&s, 1, 0.0f, 0.37f, -0.93f) == 0U);

    /* Steady left/right orientation remains correct. */
    assert(robot_manual_imu_stable_step(&s, 1, 0.60f, 0.70f, -0.40f) == 3U);
    assert(robot_manual_imu_stable_step(&s, 1, 0.25f, 0.72f, -0.40f) == 3U);
    assert(robot_manual_imu_stable_step(&s, 1, 0.20f, 0.72f, -0.40f) == 1U);
    assert(robot_manual_imu_stable_step(&s, 1, -0.60f, 0.70f, -0.40f) == 5U);
    assert(robot_manual_diagonal_throttle(2U, -1.0f) == 8U);

    /* One opposite-side sample does not instantly reverse steering. */
    assert(robot_manual_imu_stable_step(&s, 1, 0.60f, 0.70f, -0.40f) == 1U);
    assert(robot_manual_imu_stable_step(&s, 1, 0.60f, 0.70f, -0.40f) == 3U);
    assert(robot_manual_imu_stable_step(&s, 1, -0.60f, 0.70f, -0.40f) == 1U);
    assert(robot_manual_imu_stable_step(&s, 1, -0.60f, 0.70f, -0.40f) == 5U);

    /* Forward->sideways transient never becomes a one-sample spin. */
    assert(robot_manual_imu_stable_step(&s, 1, 0.80f, 0.70f, -0.50f) == 1U);
    assert(robot_manual_imu_stable_step(&s, 1, 0.82f, 0.22f, -0.56f) == 0U);
    assert(robot_manual_imu_stable_step(&s, 1, 0.82f, 0.66f, -0.56f) == 3U);

    /* Intentional spin: two consecutive samples; return to STOP promptly. */
    assert(robot_manual_imu_stable_step(&s, 1, 0.85f, 0.0f, -0.53f) == 0U);
    assert(robot_manual_imu_stable_step(&s, 1, 0.85f, 0.0f, -0.53f) == 2U);
    assert(robot_manual_imu_stable_step(&s, 1, 0.75f, 0.12f, -0.60f) == 2U);
    assert(robot_manual_imu_stable_step(&s, 1, 0.0f, 0.0f, -1.0f) == 0U);
    assert(robot_manual_imu_stable_step(&s, 1, -0.85f, 0.0f, -0.53f) == 0U);
    assert(robot_manual_imu_stable_step(&s, 1, -0.85f, 0.0f, -0.53f) == 4U);

    /* Modest X tilt is still enough for a deliberate two-sample spin. */
    robot_manual_imu_stable_reset(&s);
    assert(robot_manual_imu_stable_step(&s, 1, -0.344f, -0.192f, -0.224f) == 0U);
    assert(robot_manual_imu_stable_step(&s, 1, -0.344f, -0.192f, -0.224f) == 4U);
    assert(robot_manual_imu_stable_step(&s, 1, 0.0f, 0.0f, -1.0f) == 0U);

    /* Reverse is immediate, always straight, and returns to STOP. */
    assert(robot_manual_imu_stable_step(&s, 1, 0.70f, -0.60f, -0.50f) == 6U);
    assert(robot_manual_imu_stable_step(&s, 1, 0.0f, 0.0f, -1.0f) == 0U);

    /* Unreliable I2C / overrange / high acceleration -> immediate STOP. */
    assert(robot_manual_imu_stable_step(&s, 1, 0.60f, 0.70f, -0.40f) == 3U);
    assert(robot_manual_imu_stable_step(&s, 0, 0.60f, 0.70f, -0.40f) == 0U);
    assert(robot_manual_imu_stable_step(&s, 1, 0.60f, 0.70f, -0.40f) == 3U);
    assert(robot_manual_imu_stable_step(&s, 1, -2.04f, 2.04f, -0.42f) == 0U);
    assert(robot_manual_imu_stable_step(&s, 1, 0.0f, 0.0f, 0.0f) == 0U);
    assert(robot_manual_imu_stable_step(&s, 1, 0.0f, 1.50f, 0.90f) == 0U);

    puts("PASS: IMU stabilization, deliberate spins, opposite turns, STOP, invalid reads, 7-bit protocol");
    return 0;
}
