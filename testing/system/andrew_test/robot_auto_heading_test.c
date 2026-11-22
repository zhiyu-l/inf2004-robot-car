#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "../../../app_program/auto/robot_auto_heading.h"

int main(void)
{
    ROBOT_MODE_SM mode;
    robot_heading_tracker_t heading;
    robot_mode_init(&mode);
    robot_auto_heading_reset(&heading);

    /* MANUAL cannot borrow the AUTO compass reference. */
    assert(!robot_auto_heading_begin(&heading, &mode, 1, 1, 1, 3590U));
    assert(!robot_auto_heading_sample(&heading, &mode, 1, 1, 10U));

    /* Ownership is denied while the motors are being stopped. */
    assert(robot_mode_request(&mode, ROBOT_OWNER_AUTO));
    assert(mode.active == ROBOT_OWNER_NONE);
    assert(!robot_auto_heading_begin(&heading, &mode, 1, 1, 1, 3590U));
    /* A failed motor stop must NOT complete the transition. */
    assert(mode.switching);
    assert(robot_mode_switch_completed(&mode)); /* simulated stop success */
    assert(mode.active == ROBOT_OWNER_AUTO && !mode.armed);

    /* AUTO is selected but disarmed; no real motor operation is enabled. */
    assert(!robot_auto_heading_begin(&heading, &mode, 0, 1, 1, 3590U));
    assert(!robot_auto_heading_begin(&heading, &mode, 1, 0, 1, 3590U));
    assert(!robot_auto_heading_begin(&heading, &mode, 1, 1, 0, 3590U));
    assert(!robot_auto_heading_begin(&heading, &mode, 1, 1, 1, 3600U));
    assert(robot_auto_heading_begin(&heading, &mode, 1, 1, 1, 3590U));
    assert(robot_auto_heading_sample(&heading, &mode, 1, 1, 10U));
    assert(heading.cumulative_turn_x10 == 20);
    assert(robot_auto_heading_sample(&heading, &mode, 1, 1, 910U));
    assert(heading.cumulative_turn_x10 == 920);

    /* Sensor fault: refuse stale heading; reset until new safe AUTO zero. */
    assert(!robot_auto_heading_sample(&heading, &mode, 0, 1, 920U));
    assert(heading.flags == 0U);
    assert(!robot_auto_heading_sample(&heading, &mode, 1, 1, 930U));
    assert(robot_auto_heading_begin(&heading, &mode, 1, 1, 1, 1200U));
    assert(heading.cumulative_turn_x10 == 0);
    assert(!robot_auto_heading_sample(&heading, &mode, 1, 0, 1250U));
    assert(heading.flags == 0U);

    /* Mode change clears reference; old AUTO samples cannot be reused. */
    assert(robot_auto_heading_begin(&heading, &mode, 1, 1, 1, 1200U));
    assert(robot_mode_request(&mode, ROBOT_OWNER_MANUAL));
    robot_auto_heading_reset(&heading);
    assert(!robot_auto_heading_sample(&heading, &mode, 1, 1, 1350U));
    assert(robot_mode_switch_completed(&mode)); /* stop success */
    assert(!robot_auto_heading_begin(&heading, &mode, 1, 1, 1, 1350U));

    /* AUTO re-entry requires another explicit zero. */
    assert(robot_mode_request(&mode, ROBOT_OWNER_AUTO));
    assert(robot_mode_switch_completed(&mode)); /* stop success */
    assert(robot_auto_heading_begin(&heading, &mode, 1, 1, 1, 1350U));
    assert(robot_auto_heading_sample(&heading, &mode, 1, 1, 1450U));
    assert(heading.cumulative_turn_x10 == 100);

    /* STOP and ESTOP must not leave a usable heading. */
    robot_mode_disarm(&mode);
    robot_auto_heading_reset(&heading);
    assert(!robot_auto_heading_sample(&heading, &mode, 1, 1, 1470U));
    robot_mode_estop(&mode);
    robot_auto_heading_reset(&heading);
    assert(!robot_auto_heading_begin(&heading, &mode, 1, 1, 1, 1470U));
    assert(!robot_mode_request(&mode, ROBOT_OWNER_AUTO));

    puts("PASS: AUTO heading gate, stopped zero, fault, switch, re-entry, ESTOP");
    return 0;
}
