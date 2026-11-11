/*
 *	Buddy 5 public lifecycle contract and priority.
 *	The ultrasonic and servo driver details remain private to subsystem5.
 */

#ifndef SUBSYSTEM5_H
#define SUBSYSTEM5_H

#include "../app.h"
#include <stdbool.h>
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
#define S5_DIRECTION_NO_SCAN_PREFERENCE (1U << 6)
#define S5_CLEARANCE_SCAN_REQUEST      (1U << 7)
#define S5_CLEARANCE_SCAN_DONE         (1U << 8)
#define S5_CLEARANCE_SCAN_CLEAR        (1U << 9)
#define S5_CLEARANCE_SCAN_BLOCKED      (1U << 10)
#define S5_CLEARANCE_SCAN_FAULT        (1U << 11)
#define S5_CLEARANCE_SCAN_UNOBSERVED   (1U << 12)
#define S5_CLEARANCE_SCAN_FORWARD_CLEAR (1U << 13)

typedef enum
{
	S5_CLEARANCE_RESULT_PRESENT = 0,
	S5_CLEARANCE_RESULT_CLEAR,
	S5_CLEARANCE_RESULT_FORWARD_BLOCKED,
	S5_CLEARANCE_RESULT_UNOBSERVED,
	S5_CLEARANCE_RESULT_FORWARD_CLEAR
} s5_clearance_scan_result_t;

/* Compact value sent through WIFI_TOPIC_OBSTACLE_STATUS. */
typedef enum
{
	S5_TELEMETRY_STATUS_IDLE = 0,
	S5_TELEMETRY_STATUS_STOPPED = 1,
	S5_TELEMETRY_STATUS_OFFSET = 2,
	S5_TELEMETRY_STATUS_SIDE_PRESENT = 3,
	S5_TELEMETRY_STATUS_SIDE_UNOBSERVED = 4,
	S5_TELEMETRY_STATUS_VERIFYING = 5,
	S5_TELEMETRY_STATUS_RETURNING = 6,
	S5_TELEMETRY_STATUS_CLEARANCE_CLEAR = 7
} s5_telemetry_status_t;

typedef struct
{
	uint8_t side_near_count;
	uint8_t side_max_near_run;
	uint8_t side_pulse_count;
	uint8_t obstacle_detected;
	uint8_t edge_found;
	uint16_t edge_pulse_us;
	/* 0=no side evidence, 1=weak/edge evidence, 2=strong evidence. */
	uint8_t edge_confidence;
} s5_clearance_edge_observation_t;

ER s5_get_positioning_plan(s5_positioning_plan_t *plan);
ER s5_get_turn_candidate(
	s5_obstacle_direction_t *direction,
	uint16_t *turn_angle_deg_x10
);
ER s5_scan_obstacle_clearance(
	s5_obstacle_direction_t bypass_direction,
	s5_clearance_scan_result_t *result
);
ER s5_scan_forward_clearance(s5_clearance_scan_result_t *result);
ER s5_get_clearance_edge_observation(
	s5_clearance_edge_observation_t *observation
);
ER s5_publish_telemetry_status(s5_telemetry_status_t status);

/* Return the most recent valid forward reading for approach-speed control. */
ER s5_get_latest_forward_distance(uint16_t *distance_cm_x10);

#if APP_TEST
ER subsystem5_calibrate_servo_bearing(void);
#endif

#if TM_REST_SERVER && APP_REMOTE_DRIVE_TEST
ER s5_auto_start(bool (*continue_motion)(void));
ER s5_auto_cancel(void);
#endif

IMPORT ID s5_stop_events;

#define S5_PRI_MAIN	20		/* priority band 20-21 (TEAM.md) */

#endif /* SUBSYSTEM5_H */
