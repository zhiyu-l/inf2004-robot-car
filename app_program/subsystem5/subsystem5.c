/* Buddy 5 task: scan left, centre, and right, then publish a packed profile. */
#include "subsystem5.h"
#include "drv_servo.h"
#include "drv_ultrasonic.h"
#include "obstacle_scan.h"

#define S5_SAMPLE_COUNT       (5U)
#define S5_MIN_VALID_SAMPLES  (3U)
#define S5_SAMPLE_GAP_MS      (70U)
#define S5_FORWARD_SAMPLE_COUNT (3U)
#define S5_FORWARD_MIN_VALID_SAMPLES (2U)
#define S5_FORWARD_SAMPLE_GAP_MS (30U)
#define S5_PROFILE_SWEEP_COUNT (17U)
#define S5_PROFILE_SWEEP_STEP_US (25U)
#define S5_SERVO_MOVE_STEP_US (25U)
#define S5_SERVO_MOVE_DELAY_MS (20U)
#define S5_SCAN_PAUSE_MS       (250U)
#define S5_SERVO_SCAN_MIN_PULSE_US (1300U)
#define S5_SERVO_SCAN_MAX_PULSE_US (1700U)
/* Accumulate Buddy 5 fault causes in one five-bit mask for scan reporting. */
#define S5_FAULT_NO_ECHO       (1U << 0)
#define S5_FAULT_INVALID_RANGE (1U << 1)
#define S5_FAULT_SERVO         (1U << 2)
#define S5_FAULT_SWEEP         (1U << 3)
#define S5_FAULT_GEOMETRY      (1U << 4)

EXPORT ID s5_stop_events;

static struct
{
	uint16_t current_pulse_us : 11;
} g_s5_servo_state = {1500U};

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
	case S5_ULTRASONIC_SERVO_ERROR:
		return "SERVO";
	default:
		return "INVALID";
	}
}

static uint8_t fault_bit_for_status(s5_ultrasonic_status_t status)
{
	switch (status) {
	case S5_ULTRASONIC_TIMEOUT:
		return S5_FAULT_NO_ECHO;
	case S5_ULTRASONIC_SERVO_ERROR:
		return S5_FAULT_SERVO;
	case S5_ULTRASONIC_INVALID:
		return S5_FAULT_INVALID_RANGE;
	default:
		return 0U;
	}
}

/* Buddy 5 publishes stop requests; only the motor owner controls the motors. */
static ER s5_latch_stop_request(UINT request)
{
	if (s5_stop_events <= 0) return E_OBJ;
	return tk_set_flg(s5_stop_events, request);
}

static ER s5_request_obstacle_stop_and_wait(void)
{
	UINT acknowledged = 0U;
	ER error;

	error = s5_latch_stop_request(S5_STOP_REQUEST_OBSTACLE);
	if (error != E_OK) return error;

	tm_printf((UB *)"[S5] close-range obstacle; stop request latched; "
		  "waiting for motor stop\n");
	error = tk_wai_flg(s5_stop_events,
			   S5_STOP_ACKNOWLEDGED,
			   TWF_ORW | TWF_BITCLR,
			   &acknowledged,
			   TMO_FEVR);
	return error;
}

static ER s5_servo_move_smooth(uint16_t target_pulse_us)
{
	uint16_t next_pulse_us;
	ER error;

	if (target_pulse_us < S5_SERVO_SCAN_MIN_PULSE_US ||
		target_pulse_us > S5_SERVO_SCAN_MAX_PULSE_US) {
		return E_PAR;
	}

	while (g_s5_servo_state.current_pulse_us != target_pulse_us) {
		if (g_s5_servo_state.current_pulse_us < target_pulse_us) {
			next_pulse_us = (uint16_t)(g_s5_servo_state.current_pulse_us +
				S5_SERVO_MOVE_STEP_US);
			if (next_pulse_us > target_pulse_us) {
				next_pulse_us = target_pulse_us;
			}
		} else {
			next_pulse_us = (uint16_t)(g_s5_servo_state.current_pulse_us -
				S5_SERVO_MOVE_STEP_US);
			if (next_pulse_us < target_pulse_us) {
				next_pulse_us = target_pulse_us;
			}
		}

		error = s5_servo_set_pulse_us(next_pulse_us);
		if (error != E_OK) return error;
		g_s5_servo_state.current_pulse_us = next_pulse_us;
		tk_dly_tsk(S5_SERVO_MOVE_DELAY_MS);
	}

	return E_OK;
}

static s5_ultrasonic_status_t scan_position_filtered(
	uint16_t pulse_us,
	s5_ultrasonic_reading_t *reading,
	uint8_t required_samples,
	uint8_t min_valid_samples,
	uint16_t sample_gap_ms,
	uint16_t settle_delay_ms
)
{
	s5_sample_value_t samples[S5_SAMPLE_COUNT];
	s5_ultrasonic_reading_t sample;
	s5_ultrasonic_status_t status;
	s5_ultrasonic_status_t last_status;
	uint8_t sample_count;
	uint8_t i;
	uint8_t j;
	s5_sample_value_t temporary;
	ER servo_error;

	if (reading == 0) return S5_ULTRASONIC_INVALID;
	reading->distance_cm_x10 = 0U;
	reading->valid = 0U;
	if (required_samples == 0U ||
		required_samples > S5_SAMPLE_COUNT ||
		min_valid_samples == 0U ||
		min_valid_samples > required_samples) {
		return S5_ULTRASONIC_INVALID;
	}

	servo_error = s5_servo_move_smooth(pulse_us);
	if (servo_error != E_OK) return S5_ULTRASONIC_SERVO_ERROR;

	if (settle_delay_ms != 0U) tk_dly_tsk(settle_delay_ms);
	sample_count = 0U;
	last_status = S5_ULTRASONIC_TIMEOUT;

	for (i = 0U; i < required_samples; i++) {
		status = s5_ultrasonic_read(&sample);
		last_status = status;
		if (status == S5_ULTRASONIC_OK && sample.valid != 0U) {
			samples[sample_count].distance_cm_x10 = sample.distance_cm_x10;
			sample_count++;
		}
		if ((uint8_t)(i + 1U) < required_samples) {
			tk_dly_tsk(sample_gap_ms);
		}
	}

	/* A final successful ping does not make an under-sampled position valid. */
	if (sample_count < min_valid_samples) {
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
	uint16_t scan_number,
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
		action = "STOP_REQUESTED";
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
	uint8_t i;
	uint16_t pulse_us;
	int16_t angle_deg_x10;
	s5_ultrasonic_reading_t reading;
	s5_ultrasonic_status_t status;
	int16_t pulse_delta_us;

	if (samples == 0) {
		return S5_ULTRASONIC_INVALID;
	}

	for (i = 0U; i < S5_PROFILE_SWEEP_COUNT; i++) {
		pulse_us = S5_SERVO_SCAN_MIN_PULSE_US +
			i * S5_PROFILE_SWEEP_STEP_US;
		status = scan_position_filtered(
			pulse_us,
			&reading,
			S5_SAMPLE_COUNT,
			S5_MIN_VALID_SAMPLES,
			S5_SAMPLE_GAP_MS,
			300U);
		if (status != S5_ULTRASONIC_OK) return status;

		pulse_delta_us = (int16_t)((int32_t)pulse_us - 1500);
		angle_deg_x10 = (S5_SERVO_PULSE_TO_ANGLE_SIGN * pulse_delta_us * 100) /
			(int16_t)S5_SERVO_PULSE_US_PER_DEGREE_X10;
		if (angle_deg_x10 < -600 || angle_deg_x10 > 600) {
			return S5_ULTRASONIC_INVALID;
		}
		samples[i].angle_deg_x10 = angle_deg_x10;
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
	uint16_t scan_number;
	uint8_t fault_mask;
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
		fault_mask = 0U;
		/* Check straight ahead first so an obstacle can request a stop now. */
		centre_status = scan_position_filtered(
			1500U,
			&centre,
			S5_FORWARD_SAMPLE_COUNT,
			S5_FORWARD_MIN_VALID_SAMPLES,
			S5_FORWARD_SAMPLE_GAP_MS,
			0U);
		if (centre_status != S5_ULTRASONIC_OK) {
			fault_mask |= fault_bit_for_status(centre_status);
			goto scan_fault;
		}
		if (centre.distance_cm_x10 >= S5_DETECT_DISTANCE_X10) {
			tm_printf((UB *)"[S5 %u] forward p1500=", scan_number);
			print_distance(centre.distance_cm_x10);
			tm_printf((UB *)" cm; threshold=%u.%u cm; action=CLEAR\n",
				  (UINT)(S5_DETECT_DISTANCE_X10 / 10U),
				  (UINT)(S5_DETECT_DISTANCE_X10 % 10U));
			tk_dly_tsk(S5_SCAN_PAUSE_MS);
			continue;
		}

		{
			ER stop_error = s5_request_obstacle_stop_and_wait();
			if (stop_error != E_OK) {
				tm_printf((UB *)"[S5] CRITICAL: obstacle stop handshake failed: %d\n",
					  (INT)stop_error);
				goto scan_fault;
			}
		}

		/* Plan with side readings only after the motor owner confirms stop. */
		left_status = scan_position_filtered(
			1300U,
			&left,
			S5_SAMPLE_COUNT,
			S5_MIN_VALID_SAMPLES,
			S5_SAMPLE_GAP_MS,
			300U);
		if (left_status != S5_ULTRASONIC_OK) {
			fault_mask |= fault_bit_for_status(left_status);
			goto scan_fault;
		}
		right_status = scan_position_filtered(
			1700U,
			&right,
			S5_SAMPLE_COUNT,
			S5_MIN_VALID_SAMPLES,
			S5_SAMPLE_GAP_MS,
			300U);
		if (right_status != S5_ULTRASONIC_OK) {
			fault_mask |= fault_bit_for_status(right_status);
			goto scan_fault;
		}

		if (s5_profile_from_readings(
				left.distance_cm_x10,
				centre.distance_cm_x10,
				right.distance_cm_x10,
				&profile) != S5_PROFILE_OK) {
			fault_mask |= S5_FAULT_INVALID_RANGE;
			goto scan_fault;
		}
		if (profile.obstacle_detected != 0U) {
#if S5_SERVO_PULSE_US_PER_DEGREE_X10 > 0U && S5_OBSTACLE_DENSE_SWEEP_ENABLE > 0U
			sweep_status = scan_profile_sweep(profile_samples);
			if (sweep_status != S5_ULTRASONIC_OK) {
				fault_mask |= (uint8_t)(S5_FAULT_SWEEP |
					fault_bit_for_status(sweep_status));
				goto scan_fault;
			}
			if (s5_profile_geometry_from_scan(profile_samples,
					S5_PROFILE_SWEEP_COUNT, &profile) != S5_PROFILE_OK) {
				fault_mask |= S5_FAULT_GEOMETRY;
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
		if (profile.obstacle_detected != 0U) {
			tm_printf((UB *)"[S5] stopped profile captured; scan latched\n");
			while (1) tk_dly_tsk(1000);
		}
		tk_dly_tsk(S5_SCAN_PAUSE_MS);
		continue;

scan_fault:
		/* Never continue scanning or publish a bypass from partial data. */
		{
			ER stop_error = s5_latch_stop_request(
				S5_STOP_REQUEST_SENSOR_FAULT);
			if (stop_error != E_OK) {
				tm_printf((UB *)"[S5] CRITICAL: sensor-fault stop request failed: %d\n",
					  (INT)stop_error);
			}
		}
		s5_servo_move_smooth(1500U);
		tm_printf((UB *)"[S5 %u] FAULT mask=0x%02x; p1300=%s "
			  "p1500=%s p1700=%s; scanning stopped\n",
			  scan_number,
			  (UINT)fault_mask,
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
	T_CFLG cflg = {0};

	/* Sticky safety requests; no scanning task can clear a motor stop. */
	cflg.flgatr = TA_TFIFO | TA_WMUL;
	cflg.iflgptn = 0U;
	s5_stop_events = tk_cre_flg(&cflg);
	if (s5_stop_events < E_OK) return s5_stop_events;

	error = s5_ultrasonic_init();
	if (error != E_OK) return error;

	error = s5_servo_init();
	if (error == E_OK) g_s5_servo_state.current_pulse_us = 1500U;
	return error;
}

EXPORT ER subsystem5_start(void)
{
	ID tid;

	tid = app_start_task(subsystem5_task, S5_PRI_MAIN, 0U, "s5_ultrasonic");
	return (tid < E_OK) ? tid : E_OK;
}
