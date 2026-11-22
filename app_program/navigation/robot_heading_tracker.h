/* Portable relative-heading tracker for the robot AUTO controller.
 * No Pico, RTOS, Wi-Fi or math-library dependencies.
 * Input is a calibrated horizontal magnetic heading in 0.1-degree units.
 * Initialise only after AUTO owns stopped motors and heading is valid.
 */
#ifndef ROBOT_HEADING_TRACKER_H
#define ROBOT_HEADING_TRACKER_H

#include <stdint.h>

#define ROBOT_HEADING_FULL_TURN_X10   (3600U)
#define ROBOT_HEADING_HALF_TURN_X10   (1800)

/* Stored angles use deci-degrees. 0..3599 needs 12 bits on the wire.
 * C arithmetic/storage uses wider types to avoid overflow.
 * flags bit 0: zero reference established.
 */
typedef struct {
    uint16_t previous_heading_x10;
    int32_t cumulative_turn_x10;
    uint8_t flags;
} robot_heading_tracker_t;

static inline void robot_heading_clear(robot_heading_tracker_t *t)
{
    if (!t) return;
    t->previous_heading_x10 = 0U;
    t->cumulative_turn_x10 = 0;
    t->flags = 0U;
}

/* Set zero only when AUTO begins and the robot is stationary/level.
 * This is NOT called on every sensor read.
 * Returns 0 on invalid heading or null pointer.
 */
static inline int robot_heading_zero(robot_heading_tracker_t *t,
                                     uint16_t heading_x10)
{
    if (!t || heading_x10 >= ROBOT_HEADING_FULL_TURN_X10) return 0;
    t->previous_heading_x10 = heading_x10;
    t->cumulative_turn_x10 = 0;
    t->flags = 1U;
    return 1;
}

/* Returns 1 if accepted; 0 if not initialised or invalid.
 * Positive delta corresponds to increasing input heading (the direction
 * observed as clockwise on the current pins-up bench setup).
 * Consecutive valid samples must represent less than 180 degrees rotation.
 * Does not detect magnetic disturbance; caller must enforce sensor validity.
 */
static inline int robot_heading_update(robot_heading_tracker_t *t,
                                       uint16_t heading_x10)
{
    int32_t change;
    if (!t || !(t->flags & 1U) ||
        heading_x10 >= ROBOT_HEADING_FULL_TURN_X10) return 0;

    change = (int32_t)heading_x10 - (int32_t)t->previous_heading_x10;
    if (change > ROBOT_HEADING_HALF_TURN_X10)
        change -= (int32_t)ROBOT_HEADING_FULL_TURN_X10;
    else if (change < -ROBOT_HEADING_HALF_TURN_X10)
        change += (int32_t)ROBOT_HEADING_FULL_TURN_X10;

    t->cumulative_turn_x10 += change;
    t->previous_heading_x10 = heading_x10;
    return 1;
}

#endif /* ROBOT_HEADING_TRACKER_H */
