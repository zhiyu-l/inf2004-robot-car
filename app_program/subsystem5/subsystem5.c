/* Buddy 5 task: scan left, centre, and right, then publish a packed profile. */
#include "subsystem5.h"
#include "drv_servo.h"
#include "drv_ultrasonic.h"
#include "obstacle_scan.h"

#define S5_SAMPLE_COUNT       (5U)
#define S5_MIN_VALID_SAMPLES  (3U)
#define S5_SAMPLE_GAP_MS      (70U)

typedef struct
{
	uint16_t distance_cm_x10 : 12;
} s5_sample_value_t;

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

static s5_ultrasonic_status_t scan_position_filtered(
	UINT pulse_us,
	s5_ultrasonic_reading_t *reading
)
{
	s5_sample_value_t samples[S5_SAMPLE_COUNT];
	s5_ultrasonic_reading_t sample;
	s5_ultrasonic_status_t status;
	s5_ultrasonic_status_t last_status;
	UINT sample_count;
	UINT i;
	UINT j;
	s5_sample_value_t temporary;
	ER servo_error;

	servo_error = s5_servo_set_pulse_us(pulse_us);
	if (servo_error != E_OK) return S5_ULTRASONIC_INVALID;

	tk_dly_tsk(300);
	sample_count = 0U;
	last_status = S5_ULTRASONIC_TIMEOUT;

	for (i = 0U; i < S5_SAMPLE_COUNT; i++) {
		status = s5_ultrasonic_read(&sample);
		last_status = status;
		if (status == S5_ULTRASONIC_OK && sample.valid != 0U) {
			samples[sample_count].distance_cm_x10 = sample.distance_cm_x10;
			sample_count++;
		}
		tk_dly_tsk(S5_SAMPLE_GAP_MS);
	}

	if (sample_count < S5_MIN_VALID_SAMPLES) return last_status;

	for (i = 0U; i < sample_count; i++) {
		for (j = i + 1U; j < sample_count; j++) {
			if (samples[j].distance_cm_x10 < samples[i].distance_cm_x10) {
				temporary = samples[i];
				samples[i] = samples[j];
				samples[j] = temporary;
			}
		}
	}

	reading->distance_cm_x10 = samples[sample_count / 2U].distance_cm_x10;
	reading->valid = 1U;
	return S5_ULTRASONIC_OK;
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
		left_status = scan_position_filtered(1300U, &left);
		centre_status = scan_position_filtered(1500U, &centre);
		right_status = scan_position_filtered(1700U, &right);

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
