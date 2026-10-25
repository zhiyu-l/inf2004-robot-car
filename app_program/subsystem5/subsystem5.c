/* Buddy 5 task: scan left, centre, and right, then publish a packed profile. */
#include "subsystem5.h"
#include "drv_servo.h"
#include "drv_ultrasonic.h"
#include "obstacle_scan.h"

#define S5_SAMPLE_COUNT       (5U)
#define S5_MIN_VALID_SAMPLES  (3U)
#define S5_SAMPLE_GAP_MS      (70U)
#define S5_PROFILE_SWEEP_COUNT (17U)
#define S5_PROFILE_SWEEP_STEP_US (25U)
#define S5_SERVO_MOVE_STEP_US (25U)
#define S5_SERVO_MOVE_DELAY_MS (20U)
#define S5_SERVO_SCAN_MIN_PULSE_US (1300U)
#define S5_SERVO_SCAN_MAX_PULSE_US (1700U)

static UINT g_s5_servo_current_pulse_us = 1500U;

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

static ER s5_servo_move_smooth(UINT target_pulse_us)
{
	UINT next_pulse_us;
	ER error;

	if (target_pulse_us < S5_SERVO_SCAN_MIN_PULSE_US ||
		target_pulse_us > S5_SERVO_SCAN_MAX_PULSE_US) {
		return E_PAR;
	}

	while (g_s5_servo_current_pulse_us != target_pulse_us) {
		if (g_s5_servo_current_pulse_us < target_pulse_us) {
			next_pulse_us = g_s5_servo_current_pulse_us +
				S5_SERVO_MOVE_STEP_US;
			if (next_pulse_us > target_pulse_us) {
				next_pulse_us = target_pulse_us;
			}
		} else {
			next_pulse_us = g_s5_servo_current_pulse_us -
				S5_SERVO_MOVE_STEP_US;
			if (next_pulse_us < target_pulse_us) {
				next_pulse_us = target_pulse_us;
			}
		}

		error = s5_servo_set_pulse_us(next_pulse_us);
		if (error != E_OK) return error;
		g_s5_servo_current_pulse_us = next_pulse_us;
		tk_dly_tsk(S5_SERVO_MOVE_DELAY_MS);
	}

	return E_OK;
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

	if (reading == 0) return S5_ULTRASONIC_INVALID;
	reading->distance_cm_x10 = 0U;
	reading->valid = 0U;

	servo_error = s5_servo_move_smooth(pulse_us);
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

	/* A final successful ping does not make an under-sampled position valid. */
	if (sample_count < S5_MIN_VALID_SAMPLES) {
		return (last_status == S5_ULTRASONIC_OK)
			? S5_ULTRASONIC_INVALID : last_status;
	}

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

static void print_profile(
	UINT scan_number,
	const s5_ultrasonic_reading_t *left,
	const s5_ultrasonic_reading_t *centre,
	const s5_ultrasonic_reading_t *right,
	const s5_obstacle_profile_t *profile
)
{
	const char *action;

	if (profile == 0 || profile->valid == 0U) {
		tm_printf((UB *)"[S5 %u] invalid profile; stop required "
			  "(not sent to motors)", scan_number);
		return;
	}

	if (profile->obstacle_detected == 0U) {
		action = "CLEAR";
	} else if (profile->safe_to_bypass == 0U) {
		if (profile->candidate_direction == S5_DIRECTION_LEFT) {
			action = "LEFT_CANDIDATE_UNVERIFIED";
		} else if (profile->candidate_direction == S5_DIRECTION_RIGHT) {
			action = "RIGHT_CANDIDATE_UNVERIFIED";
		} else {
			action = "STOP_REQUIRED_NOT_SENT";
		}
	} else if (profile->candidate_direction == S5_DIRECTION_LEFT) {
		action = "BYPASS_LEFT";
	} else {
		action = "BYPASS_RIGHT";
	}

	tm_printf((UB *)"[S5 %u] coarse p1300=", scan_number);
	print_distance(left->distance_cm_x10);
	tm_printf((UB *)" p1500=");
	print_distance(centre->distance_cm_x10);
	tm_printf((UB *)" p1700=");
	print_distance(right->distance_cm_x10);
	tm_printf((UB *)" cm; obstacle=%s; bypass_safe=%s; action=%s",
			  profile->obstacle_detected != 0U ? "YES" : "NO",
			  profile->safe_to_bypass != 0U ? "YES" : "NO",
			  (UB *)action);
}

#if S5_SERVO_PULSE_US_PER_DEGREE_X10 > 0U && S5_OBSTACLE_DENSE_SWEEP_ENABLE > 0U
static void print_geometry(
	const s5_obstacle_profile_t *profile
)
{
	if (profile->geometry_valid == 0U) {
		tm_printf((UB *)"; geometry unavailable");
		return;
	}

	tm_printf((UB *)"; geometry lateral=");
	print_distance((uint16_t)(profile->obstacle_lateral_cm_x10 < 0
		? -profile->obstacle_lateral_cm_x10
		: profile->obstacle_lateral_cm_x10));
	tm_printf((UB *)" cm %s; forward=",
		  profile->obstacle_lateral_cm_x10 < 0
			? (UB *)"left"
			: (profile->obstacle_lateral_cm_x10 > 0
				? (UB *)"right" : (UB *)"centre"));
	print_distance(profile->obstacle_forward_cm_x10);
	tm_printf((UB *)" cm; width=");
	if (profile->width_valid != 0U) {
		print_distance(profile->obstacle_width_sampled_cm_x10);
		tm_printf((UB *)" cm sampled span");
	} else {
		tm_printf((UB *)"unbounded");
	}
	tm_printf((UB *)"; clearance=unknown");
}

static s5_ultrasonic_status_t scan_profile_sweep(
	s5_scan_sample_t *samples
)
{
	UINT i;
	UINT pulse_us;
	INT angle_deg_x10;
	s5_ultrasonic_reading_t reading;
	s5_ultrasonic_status_t status;
	INT pulse_delta_us;

	if (samples == 0) {
		return S5_ULTRASONIC_INVALID;
	}

	for (i = 0U; i < S5_PROFILE_SWEEP_COUNT; i++) {
		pulse_us = S5_SERVO_SCAN_MIN_PULSE_US +
			i * S5_PROFILE_SWEEP_STEP_US;
		status = scan_position_filtered(pulse_us, &reading);
		if (status != S5_ULTRASONIC_OK) return status;

		pulse_delta_us = (INT)pulse_us - 1500;
		angle_deg_x10 = (S5_SERVO_PULSE_TO_ANGLE_SIGN * pulse_delta_us * 100) /
			(INT)S5_SERVO_PULSE_US_PER_DEGREE_X10;
		if (angle_deg_x10 < -600 || angle_deg_x10 > 600) {
			return S5_ULTRASONIC_INVALID;
		}
		samples[i].angle_deg_x10 = (int16_t)angle_deg_x10;
		samples[i].distance_cm_x10 = reading.distance_cm_x10;
		samples[i].valid = reading.valid;
	}
	return S5_ULTRASONIC_OK;
}
#endif /* calibrated servo angles */

static void subsystem5_task(INT stacd, void *exinf)
{
	s5_ultrasonic_reading_t left;
	s5_ultrasonic_reading_t centre;
	s5_ultrasonic_reading_t right;
#if S5_SERVO_PULSE_US_PER_DEGREE_X10 > 0U && S5_OBSTACLE_DENSE_SWEEP_ENABLE > 0U
	s5_scan_sample_t profile_samples[S5_PROFILE_SWEEP_COUNT];
#endif
	s5_obstacle_profile_t profile;
	s5_ultrasonic_status_t left_status;
	s5_ultrasonic_status_t centre_status;
	s5_ultrasonic_status_t right_status;
	UINT scan_number;
	const char *fault_reason;
#if S5_SERVO_PULSE_US_PER_DEGREE_X10 > 0U && S5_OBSTACLE_DENSE_SWEEP_ENABLE > 0U
	s5_ultrasonic_status_t sweep_status;
#endif

	(void)stacd;
	(void)exinf;
	scan_number = 0U;

	tm_printf((UB *)"[S5] scan task ready; TRIG=GP6 ECHO=GP7 SERVO=GP15\n");

	while (1) {
		scan_number++;
		if (scan_number == 0U) scan_number = 1U;
		left_status = S5_ULTRASONIC_INVALID;
		centre_status = S5_ULTRASONIC_INVALID;
		right_status = S5_ULTRASONIC_INVALID;
		fault_reason = "coarse scan/profile invalid";
		left_status = scan_position_filtered(1300U, &left);
		if (left_status != S5_ULTRASONIC_OK) goto scan_fault;
		centre_status = scan_position_filtered(1500U, &centre);
		if (centre_status != S5_ULTRASONIC_OK) goto scan_fault;
		right_status = scan_position_filtered(1700U, &right);
		if (right_status != S5_ULTRASONIC_OK) goto scan_fault;

		if (s5_profile_from_readings(
				left.distance_cm_x10,
				centre.distance_cm_x10,
				right.distance_cm_x10,
				&profile) != S5_PROFILE_OK) {
			goto scan_fault;
		}
		if (profile.obstacle_detected != 0U) {
#if S5_SERVO_PULSE_US_PER_DEGREE_X10 > 0U && S5_OBSTACLE_DENSE_SWEEP_ENABLE > 0U
			sweep_status = scan_profile_sweep(profile_samples);
			if (sweep_status != S5_ULTRASONIC_OK) {
				fault_reason = "dense sweep failed";
				goto scan_fault;
			}
			if (s5_profile_geometry_from_scan(profile_samples,
					S5_PROFILE_SWEEP_COUNT, &profile) != S5_PROFILE_OK) {
				fault_reason = "geometry calculation failed";
				goto scan_fault;
			}
#endif
		}
		print_profile(scan_number, &left, &centre, &right, &profile);
#if S5_SERVO_PULSE_US_PER_DEGREE_X10 > 0U && S5_OBSTACLE_DENSE_SWEEP_ENABLE > 0U
		if (profile.obstacle_detected != 0U) print_geometry(&profile);
#endif
		tm_printf((UB *)"\n");

		s5_servo_move_smooth(1500U);
		tk_dly_tsk(5000);
		continue;

scan_fault:
		/* Never continue scanning or publish a bypass from partial data. */
		s5_servo_move_smooth(1500U);
		tm_printf((UB *)"[S5 %u] FAULT %s; p1300=%s p1500=%s "
			  "p1700=%s; scanning stopped\n",
			  scan_number,
			  (UB *)fault_reason,
			  (UB *)status_name(left_status),
			  (UB *)status_name(centre_status),
			  (UB *)status_name(right_status));
		while (1) {
			tk_dly_tsk(1000);
		}
	}
}

EXPORT ER subsystem5_init(void)
{
	ER error;

	error = s5_ultrasonic_init();
	if (error != E_OK) return error;

	error = s5_servo_init();
	if (error == E_OK) g_s5_servo_current_pulse_us = 1500U;
	return error;
}

EXPORT ER subsystem5_start(void)
{
	ID tid;

	tid = app_start_task(subsystem5_task, S5_PRI_MAIN, 0U, "s5_ultrasonic");
	return (tid < E_OK) ? tid : E_OK;
}
