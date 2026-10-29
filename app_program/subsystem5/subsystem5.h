/*
 *	Buddy 5 public lifecycle contract and priority.
 *	The ultrasonic and servo driver details remain private to subsystem5.
 */

#ifndef SUBSYSTEM5_H
#define SUBSYSTEM5_H

#include "../app.h"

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

IMPORT ID s5_stop_events;

#define S5_PRI_MAIN	20		/* priority band 20-21 (TEAM.md) */

#endif /* SUBSYSTEM5_H */
