/*
 *	Buddy 5 public lifecycle contract and priority.
 *	The ultrasonic and servo driver details remain private to subsystem5.
 */

#ifndef SUBSYSTEM5_H
#define SUBSYSTEM5_H

#include "../app.h"
#include "obstacle_scan.h"

/*
 * Buddy 5 -> motor owner safety interface.
 * The motor task waits on this event flag and owns the actual stop command.
 * Stop requests are sticky: Buddy 5 only sets those bits. The motion owner
 * sets S5_STOP_ACKNOWLEDGED after zero motor output; Buddy 5 consumes only
 * that acknowledgement before measuring the sides. Stop bits remain latched
 * until an explicit restart policy clears them.
 */
#define S5_STOP_REQUEST_OBSTACLE       (1U << 0)
#define S5_STOP_REQUEST_SENSOR_FAULT   (1U << 1)
#define S5_STOP_ACKNOWLEDGED           (1U << 2)
#define S5_DIRECTION_RESULT_READY      (1U << 3)
#define S5_DIRECTION_PREFERRED_LEFT    (1U << 4)
#define S5_DIRECTION_PREFERRED_RIGHT   (1U << 5)
#define S5_DIRECTION_DEFAULTED_RIGHT   (1U << 6)
#define S5_CLEARANCE_SCAN_REQUEST      (1U << 7)
#define S5_CLEARANCE_SCAN_DONE         (1U << 8)
#define S5_CLEARANCE_SCAN_CLEAR        (1U << 9)
#define S5_CLEARANCE_SCAN_BLOCKED      (1U << 10)
#define S5_CLEARANCE_SCAN_FAULT        (1U << 11)
#define S5_CLEARANCE_SCAN_UNOBSERVED   (1U << 12)

typedef enum
{
	S5_CLEARANCE_RESULT_PRESENT = 0,
	S5_CLEARANCE_RESULT_CLEAR,
	S5_CLEARANCE_RESULT_FORWARD_BLOCKED,
	S5_CLEARANCE_RESULT_UNOBSERVED
} s5_clearance_scan_result_t;

ER s5_get_positioning_plan(s5_positioning_plan_t *plan);
ER s5_get_turn_candidate(
	s5_obstacle_direction_t *direction,
	uint16_t *turn_angle_deg_x10
);
ER s5_scan_obstacle_clearance(
	s5_obstacle_direction_t bypass_direction,
	s5_clearance_scan_result_t *result
);

#if APP_TEST
ER subsystem5_calibrate_servo_bearing(void);
#endif

IMPORT ID s5_stop_events;

#define S5_PRI_MAIN	20		/* priority band 20-21 (TEAM.md) */

#endif /* SUBSYSTEM5_H */
