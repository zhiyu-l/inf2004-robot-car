/* AUTO compass session guard: no hardware calls and no motor control.
 * A heading zero may be established ONLY after AUTO ownership is selected,
 * the robot has been stopped, and the onboard sensor is valid and level.
 * Samples must be accepted only after the zero is established.
 * Caller MUST stop the robot on heading invalidity during active AUTO.
 */
#ifndef ROBOT_AUTO_HEADING_H
#define ROBOT_AUTO_HEADING_H

#include <stdint.h>
#include "../control/robot_mode_sm.h"
#include "../navigation/robot_heading_tracker.h"

static inline void robot_auto_heading_reset(robot_heading_tracker_t *tracker)
{
    robot_heading_clear(tracker);
}

static inline int robot_auto_heading_is_owner(const ROBOT_MODE_SM *mode)
{
    return mode && mode->active == ROBOT_OWNER_AUTO &&
           !mode->switching && !mode->estop_latched;
}

/* Do NOT call on boot or at the first arbitrary compass reading. */
static inline int robot_auto_heading_begin(robot_heading_tracker_t *tracker,
                                           const ROBOT_MODE_SM *mode,
                                           int motors_stopped,
                                           int mag_valid,
                                           int level_valid,
                                           uint16_t heading_x10)
{
    if (!tracker) return 0;
    robot_heading_clear(tracker);
    if (!robot_auto_heading_is_owner(mode) || !motors_stopped ||
        !mag_valid || !level_valid) return 0;
    return robot_heading_zero(tracker, heading_x10);
}

/* A failed sample invalidates the reference; caller handles safe STOP. */
static inline int robot_auto_heading_sample(robot_heading_tracker_t *tracker,
                                            const ROBOT_MODE_SM *mode,
                                            int mag_valid,
                                            int level_valid,
                                            uint16_t heading_x10)
{
    if (!tracker) return 0;
    if (!robot_auto_heading_is_owner(mode) || !mag_valid ||
        !level_valid || !robot_heading_update(tracker, heading_x10)) {
        robot_heading_clear(tracker);
        return 0;
    }
    return 1;
}

#endif /* ROBOT_AUTO_HEADING_H */
