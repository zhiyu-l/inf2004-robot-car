#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "../../../app_program/navigation/robot_heading_tracker.h"

int main(void)
{
    robot_heading_tracker_t tracker;
    robot_heading_clear(&tracker);

    /* Cannot track movement before AUTO establishes its zero reference. */
    assert(!robot_heading_update(&tracker, 1170U));
    assert(robot_heading_zero(&tracker, 1170U));
    assert(tracker.cumulative_turn_x10 == 0);

    /* Clockwise full circle: 117 -> 207 -> 297 -> 27 -> 117. */
    assert(robot_heading_update(&tracker, 2070U));
    assert(tracker.cumulative_turn_x10 == 900);
    assert(robot_heading_update(&tracker, 2970U));
    assert(tracker.cumulative_turn_x10 == 1800);
    assert(robot_heading_update(&tracker, 270U));
    assert(tracker.cumulative_turn_x10 == 2700);
    assert(robot_heading_update(&tracker, 1170U));
    assert(tracker.cumulative_turn_x10 == 3600);

    /* Counterclockwise return to the exact original reference. */
    assert(robot_heading_update(&tracker, 270U));
    assert(robot_heading_update(&tracker, 2970U));
    assert(robot_heading_update(&tracker, 2070U));
    assert(robot_heading_update(&tracker, 1170U));
    assert(tracker.cumulative_turn_x10 == 0);

    /* Invalid samples must not corrupt stored heading or yaw. */
    assert(!robot_heading_update(&tracker, 3600U));
    assert(tracker.previous_heading_x10 == 1170U);
    assert(tracker.cumulative_turn_x10 == 0);

    /* Dedicated boundary test: 359 -> 1 degrees = +2 degrees. */
    assert(robot_heading_zero(&tracker, 3590U));
    assert(robot_heading_update(&tracker, 10U));
    assert(tracker.cumulative_turn_x10 == 20);
    assert(robot_heading_update(&tracker, 3590U));
    assert(tracker.cumulative_turn_x10 == 0);

    /* AUTO re-entry establishes a NEW zero, without rebooting Pico. */
    assert(robot_heading_zero(&tracker, 1350U));
    assert(tracker.cumulative_turn_x10 == 0);
    assert(robot_heading_update(&tracker, 1400U));
    assert(tracker.cumulative_turn_x10 == 50);
    robot_heading_clear(&tracker); /* Mode exit or sensor fault. */
    assert(!robot_heading_update(&tracker, 1450U));

    puts("PASS: heading zero, clockwise, counterclockwise, wrap, invalid, re-entry");
    return 0;
}
