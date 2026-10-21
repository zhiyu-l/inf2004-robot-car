/* Buddy 5 task: scan left, centre, and right, then publish a packed profile. */
#include "subsystem5.h"
#include "drv_servo.h"
#include "drv_ultrasonic.h"
#include "obstacle_scan.h"

static void print_distance(uint16_t distance_cm_x10)
{
	tm_printf((UB *)"%u.%u", (UINT)(distance_cm_x10 / 10U),
			  (UINT)(distance_cm_x10 % 10U));
}

static const char *status_name(s5_ultrasonic_status_t status)
{
	switch (status) {
	case S5_ULTRASONIC_OK:
		return "OK";
	case S5_ULTRASONIC_TIMEOUT:
		return "TIMEOUT";
	default:
		return "INVALID";
	}
}

static s5_ultrasonic_status_t scan_position(
	UINT pulse_us,
	s5_ultrasonic_reading_t *reading
)
{
	ER servo_error;

	servo_error = s5_servo_set_pulse_us(pulse_us);
	if (servo_error != E_OK) return S5_ULTRASONIC_INVALID;

	tk_dly_tsk(300);
	return s5_ultrasonic_read(reading);
}

static void print_profile(const s5_obstacle_profile_t *profile)
{
	const char *decision;

	if (profile == 0 || profile->valid == 0U) {
		tm_printf((UB *)"Obstacle profile invalid -> SAFE_STOP\n");
		return;
	}

	if (profile->obstacle_detected == 0U) {
		decision = "NO_OBSTACLE";
	} else if (profile->safe_to_bypass == 0U) {
		decision = "SAFE_STOP";
	} else if (profile->recommended_direction == S5_DIRECTION_LEFT) {
		decision = "BYPASS_LEFT";
	} else {
		decision = "BYPASS_RIGHT";
	}

	tm_printf((UB *)"[profile] L=");
	print_distance(profile->left_distance_cm_x10);
	tm_printf((UB *)" C=");
	print_distance(profile->centre_distance_cm_x10);
	tm_printf((UB *)" R=");
	print_distance(profile->right_distance_cm_x10);
	tm_printf((UB *)" cm | obstacle=%s | safe=%s | decision=%s\n",
			  profile->obstacle_detected != 0U ? "YES" : "NO",
			  profile->safe_to_bypass != 0U ? "YES" : "NO",
			  (UB *)decision);
}

static void subsystem5_task(INT stacd, void *exinf)
{
	s5_ultrasonic_reading_t left;
	s5_ultrasonic_reading_t centre;
	s5_ultrasonic_reading_t right;
	s5_obstacle_profile_t profile;
	s5_ultrasonic_status_t left_status;
	s5_ultrasonic_status_t centre_status;
	s5_ultrasonic_status_t right_status;

	(void)stacd;
	(void)exinf;

	tm_printf((UB *)"\n=== Buddy 5 obstacle scan ===\n");
	tm_printf((UB *)"pins: TRIG=GP6 ECHO=GP7 SERVO=GP15\n");

	while (1) {
		tm_printf((UB *)"\n[scan] starting left / centre / right\n");
		left_status = scan_position(1300U, &left);
		centre_status = scan_position(1500U, &centre);
		right_status = scan_position(1700U, &right);

		if (left_status != S5_ULTRASONIC_OK ||
			centre_status != S5_ULTRASONIC_OK ||
			right_status != S5_ULTRASONIC_OK)
		{
			tm_printf((UB *)"[sensor] L=%s C=%s R=%s\n",
					  (UB *)status_name(left_status),
					  (UB *)status_name(centre_status),
					  (UB *)status_name(right_status));
			tm_printf((UB *)"[decision] SAFE_STOP\n");
		} else if (s5_profile_from_readings(
					   left.distance_cm_x10,
					   centre.distance_cm_x10,
					   right.distance_cm_x10,
					   &profile) != S5_PROFILE_OK) {
			print_profile(0);
		} else {
			print_profile(&profile);
		}

		s5_servo_set_pulse_us(1500U);
		tm_printf((UB *)"[scan] complete; next scan in 5 seconds\n");
		tk_dly_tsk(5000);
	}
}

EXPORT ER subsystem5_init(void)
{
	ER error;

	error = s5_ultrasonic_init();
	if (error != E_OK) return error;

	return s5_servo_init();
}

EXPORT ER subsystem5_start(void)
{
	ID tid;

	tid = app_start_task(subsystem5_task, S5_PRI_MAIN, 0U, "s5_ultrasonic");
	return (tid < E_OK) ? tid : E_OK;
}
