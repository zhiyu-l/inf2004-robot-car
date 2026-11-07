/* Buddy 5 task: scan left, centre, and right, then publish a packed profile. */
#include "subsystem5.h"
#include "drv_servo.h"
#include "drv_ultrasonic.h"
#include "obstacle_scan.h"
#include "../subsystem1/subsystem1.h"

#define S5_SAMPLE_COUNT       (5U)
#define S5_MIN_VALID_SAMPLES  (3U)
#define S5_SAMPLE_GAP_MS      (70U)
#define S5_SIDE_SAMPLE_COUNT  (3U)
#define S5_SIDE_MIN_VALID_SAMPLES (2U)
#define S5_SIDE_SETTLE_DELAY_MS (200U)
#define S5_FORWARD_SAMPLE_COUNT (3U)
#define S5_FORWARD_MIN_VALID_SAMPLES (2U)
#define S5_FORWARD_SAMPLE_GAP_MS (30U)
#define S5_PROFILE_SWEEP_COUNT (53U)
#define S5_RANGE_CLASS_CUTOFF_CM_X10 (350U)
#define S5_CONSOLE_DRAIN_DELAY_MS (10U)
#define S5_SERVO_MOVE_STEP_US (25U)
#define S5_SERVO_MOVE_DELAY_MS (20U)
#define S5_PROFILE_SETTLE_DELAY_MS (300U)
#define S5_SCAN_PAUSE_MS       (250U)
#define S5_SERVO_SCAN_MIN_PULSE_US (1000U)
#define S5_SERVO_SCAN_MAX_PULSE_US (2000U)
#define S5_SERVO_CALIBRATION_DWELL_MS (3000U)
#define S5_SERVO_CALIBRATION_COUNTDOWN_MS (5000U)
#define S5_POSITIONING_ROBOT_WIDTH_CM_X10 (125U)
#define S5_POSITIONING_ROBOT_LENGTH_CM_X10 (175U)
#define S5_POSITIONING_CLEARANCE_MARGIN_CM_X10 (50U)
#define S5_POSITIONING_DESIRED_FRONT_GAP_CM_X10 (300U)
#define S5_POSITIONING_STAGING_FRONT_GAP_CM_X10 (450U)
#define S5_TURN_SENSOR_FORWARD_OFFSET_CM_X10 (38U)
#define S5_TURN_MAX_ANGLE_DEG_X10 (3600U)
#define S5_CLEARANCE_MIN_SIDE_NEAR_RUN (2U)
/* Accumulate Buddy 5 fault causes in one five-bit mask for scan reporting. */
#define S5_FAULT_NO_ECHO       (1U << 0)
#define S5_FAULT_INVALID_RANGE (1U << 1)
#define S5_FAULT_SERVO         (1U << 2)
#define S5_FAULT_SWEEP         (1U << 3)

EXPORT ID s5_stop_events;

static s5_positioning_plan_t g_s5_positioning_plan;
static s5_obstacle_direction_t g_s5_turn_direction;
static uint16_t g_s5_turn_angle_deg_x10;
static uint8_t g_s5_turn_candidate_valid;
static volatile s5_obstacle_direction_t g_s5_clearance_bypass_direction;
static uint8_t g_s5_clearance_obstacle_seen;

static struct
{
	uint16_t current_pulse_us : 11;
} g_s5_servo_state = {1500U};

EXPORT ER s5_get_positioning_plan(s5_positioning_plan_t *plan)
{
	if (plan == 0) return E_PAR;
	*plan = g_s5_positioning_plan;
	return plan->valid != 0U ? E_OK : E_OBJ;
}

EXPORT ER s5_get_turn_candidate(
	s5_obstacle_direction_t *direction,
	uint16_t *turn_angle_deg_x10
)
{
	if (direction == 0 || turn_angle_deg_x10 == 0) return E_PAR;
	*direction = S5_DIRECTION_NONE;
	*turn_angle_deg_x10 = 0U;
	if (g_s5_turn_candidate_valid == 0U) return E_OBJ;
	*direction = g_s5_turn_direction;
	*turn_angle_deg_x10 = g_s5_turn_angle_deg_x10;
	return E_OK;
}

typedef struct
{
	uint16_t distance_cm_x10 : 12;
} s5_sample_value_t;

static const char *range_class_name(
	uint8_t near_count,
	uint8_t valid_count
);

static void print_distance(uint16_t distance_cm_x10)
{
	tm_printf((UB *)"%u.%u", (UINT)(distance_cm_x10 / 10U),
			  (UINT)(distance_cm_x10 % 10U));
}

static const char *clearance_rejection_name(uint8_t reason)
{
	switch ((s5_clearance_rejection_reason_t)reason) {
	case S5_CLEARANCE_REJECTION_NONE:
		return "none";
	case S5_CLEARANCE_REJECTION_INVALID_INPUT:
		return "invalid-input";
	case S5_CLEARANCE_REJECTION_INCOMPLETE_SCAN:
		return "incomplete-scan";
	case S5_CLEARANCE_REJECTION_INVALID_NEAR_SAMPLE:
		return "invalid-near-sample";
	case S5_CLEARANCE_REJECTION_UNCALIBRATED_NEAR_ANGLE:
		return "uncalibrated-near-angle";
	case S5_CLEARANCE_REJECTION_TOO_FEW_CALIBRATED_NEAR_SAMPLES:
		return "too-few-calibrated-near-samples";
	case S5_CLEARANCE_REJECTION_NEAR_POINT_WITHIN_SWEEP_RADIUS:
		return "near-point-within-sweep-radius";
	case S5_CLEARANCE_REJECTION_NO_TURN_CLEARANCE:
		return "no-turn-clearance-within-angle-limit";
	default:
		return "unknown";
	}
}

static const char *plan_rejection_name(uint8_t reason)
{
	switch ((s5_plan_rejection_reason_t)reason) {
	case S5_PLAN_REJECTION_NONE:
		return "none";
	case S5_PLAN_REJECTION_INVALID_INPUT:
		return "invalid-input-or-no-direction";
	case S5_PLAN_REJECTION_CLEARANCE:
		return "turn-clearance-unavailable";
	case S5_PLAN_REJECTION_INCOMPLETE_SCAN:
		return "incomplete-scan";
	case S5_PLAN_REJECTION_INVALID_SCAN_SAMPLE:
		return "invalid-scan-sample";
	case S5_PLAN_REJECTION_UNCALIBRATED_NEAR_ANGLE:
		return "uncalibrated-near-angle";
	case S5_PLAN_REJECTION_CENTRE_SAMPLE_MISSING:
		return "centre-sample-missing";
	case S5_PLAN_REJECTION_TOO_FEW_NEAR_SAMPLES:
		return "too-few-near-samples";
	case S5_PLAN_REJECTION_LATERAL_OFFSET_EXCEEDED:
		return "lateral-offset-exceeds-limit";
	case S5_PLAN_REJECTION_TARGET_DIRECTION_INVALID:
		return "target-is-not-on-selected-side";
	case S5_PLAN_REJECTION_TURN_ANGLE_EXCEEDED:
		return "turn-angle-exceeds-positioning-limit";
	case S5_PLAN_REJECTION_ADVANCE_DISTANCE_EXCEEDED:
		return "advance-distance-exceeds-limit";
	default:
		return "unknown";
	}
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

static int16_t scan_angle_for_pulse(uint16_t pulse_us)
{
	return s5_profile_angle_for_servo_pulse(pulse_us);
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
	uint16_t settle_delay_ms,
	uint8_t *valid_sample_count,
	uint8_t *near_sample_count
)
{
	s5_sample_value_t samples[S5_SAMPLE_COUNT];
	s5_ultrasonic_reading_t sample;
	s5_ultrasonic_status_t status;
	s5_ultrasonic_status_t last_status;
	uint8_t sample_count;
	uint8_t near_count;
	uint8_t i;
	uint8_t j;
	s5_sample_value_t temporary;
	ER servo_error;

	if (reading == 0) return S5_ULTRASONIC_INVALID;
	reading->distance_cm_x10 = 0U;
	reading->valid = 0U;
	if (valid_sample_count != 0) *valid_sample_count = 0U;
	if (near_sample_count != 0) *near_sample_count = 0U;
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
	near_count = 0U;
	last_status = S5_ULTRASONIC_TIMEOUT;

	for (i = 0U; i < required_samples; i++) {
		status = s5_ultrasonic_read(&sample);
		last_status = status;
		if (status == S5_ULTRASONIC_OK && sample.valid != 0U) {
			samples[sample_count].distance_cm_x10 = sample.distance_cm_x10;
			if (sample.distance_cm_x10 < S5_RANGE_CLASS_CUTOFF_CM_X10) {
				near_count++;
			}
			sample_count++;
		}
		if ((uint8_t)(i + 1U) < required_samples) {
			tk_dly_tsk(sample_gap_ms);
		}
	}
	if (valid_sample_count != 0) *valid_sample_count = sample_count;
	if (near_sample_count != 0) *near_sample_count = near_count;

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

static s5_ultrasonic_status_t scan_obstacle_clearance(
	s5_obstacle_direction_t bypass_direction,
	s5_clearance_scan_result_t *result
)
{
	static const uint16_t right_side_pulses[] = {
		1000U, 1050U, 1100U, 1150U, 1200U, 1250U, 1300U, 1350U,
		1400U, 1450U
	};
	static const uint16_t left_side_pulses[] = {
		1550U, 1600U, 1650U, 1700U, 1750U, 1800U, 1850U,
		1900U, 1950U, 2000U
	};
	const uint16_t *side_pulses;
	s5_ultrasonic_reading_t reading;
	s5_ultrasonic_status_t status;
	ER servo_error;
	uint8_t pulse_count;
	uint8_t i;
	uint8_t side_obstacle_detected;
	uint8_t side_near_count;
	uint8_t side_near_run;
	uint8_t side_max_near_run;

	if (result == 0 ||
		(bypass_direction != S5_DIRECTION_LEFT &&
		 bypass_direction != S5_DIRECTION_RIGHT)) {
		return S5_ULTRASONIC_INVALID;
	}
	*result = S5_CLEARANCE_RESULT_PRESENT;

	status = scan_position_filtered(
		1500U,
		&reading,
		S5_FORWARD_SAMPLE_COUNT,
		S5_FORWARD_MIN_VALID_SAMPLES,
		S5_FORWARD_SAMPLE_GAP_MS,
		0U,
		0,
		0);
	if (status != S5_ULTRASONIC_OK) return status;
	tm_printf((UB *)"[S5 CLEAR SCAN] pulse=1500 distance=");
	print_distance(reading.distance_cm_x10);
	tm_printf((UB *)" cm path=forward\n");
	if (reading.distance_cm_x10 < S5_DETECT_DISTANCE_X10) {
		*result = S5_CLEARANCE_RESULT_FORWARD_BLOCKED;
		return S5_ULTRASONIC_OK;
	}

	side_obstacle_detected = 0U;
	side_near_count = 0U;
	side_max_near_run = 0U;
	/* Scan only the obstacle side: it is opposite the bypass direction. */
	if (bypass_direction == S5_DIRECTION_LEFT) {
		side_pulses = right_side_pulses;
		pulse_count = (uint8_t)(sizeof(right_side_pulses) /
			sizeof(right_side_pulses[0]));
	} else {
		side_pulses = left_side_pulses;
		pulse_count = (uint8_t)(sizeof(left_side_pulses) /
			sizeof(left_side_pulses[0]));
	}
	side_near_run = 0U;
	for (i = 0U; i < pulse_count; i++) {
		status = scan_position_filtered(
			side_pulses[i],
			&reading,
			S5_SIDE_SAMPLE_COUNT,
			S5_SIDE_MIN_VALID_SAMPLES,
			S5_SAMPLE_GAP_MS,
			S5_SIDE_SETTLE_DELAY_MS,
			0,
			0);
		if (status != S5_ULTRASONIC_OK) return status;
		tm_printf((UB *)"[S5 CLEAR SCAN] pulse=%u distance=",
			(UINT)side_pulses[i]);
		print_distance(reading.distance_cm_x10);
		tm_printf((UB *)" cm path=obstacle-side\n");
		if (reading.distance_cm_x10 < S5_DETECT_DISTANCE_X10) {
			side_near_count++;
			side_near_run++;
			if (side_near_run > side_max_near_run) {
				side_max_near_run = side_near_run;
			}
		} else {
			side_near_run = 0U;
		}
	}
	side_obstacle_detected = side_max_near_run >=
		S5_CLEARANCE_MIN_SIDE_NEAR_RUN;
	tm_printf((UB *)"[S5 CLEAR SCAN] side near=%u max-run=%u/%u "
		"classified=%s (requires %u adjacent)\n",
		(UINT)side_near_count,
		(UINT)side_max_near_run,
		(UINT)pulse_count,
		side_obstacle_detected != 0U ? (UB *)"PRESENT" : (UB *)"CLEAR",
		(UINT)S5_CLEARANCE_MIN_SIDE_NEAR_RUN);

	servo_error = s5_servo_move_smooth(1500U);
	if (servo_error != E_OK) return S5_ULTRASONIC_SERVO_ERROR;
	if (side_obstacle_detected != 0U) {
		g_s5_clearance_obstacle_seen = 1U;
	} else if (g_s5_clearance_obstacle_seen != 0U) {
		*result = S5_CLEARANCE_RESULT_CLEAR;
	} else {
		*result = S5_CLEARANCE_RESULT_UNOBSERVED;
	}
	return S5_ULTRASONIC_OK;
}

EXPORT ER s5_scan_obstacle_clearance(
	s5_obstacle_direction_t bypass_direction,
	s5_clearance_scan_result_t *result
)
{
	UINT response_flags = 0U;
	ER error;

	if (result == 0 ||
		(bypass_direction != S5_DIRECTION_LEFT &&
		 bypass_direction != S5_DIRECTION_RIGHT)) {
		return E_PAR;
	}
	if (s5_stop_events <= 0) return E_OBJ;
	*result = S5_CLEARANCE_RESULT_PRESENT;
	g_s5_clearance_bypass_direction = bypass_direction;

	error = tk_set_flg(s5_stop_events, S5_CLEARANCE_SCAN_REQUEST);
	if (error != E_OK) return error;
	error = tk_wai_flg(s5_stop_events,
		S5_CLEARANCE_SCAN_DONE |
		S5_CLEARANCE_SCAN_CLEAR |
		S5_CLEARANCE_SCAN_BLOCKED |
		S5_CLEARANCE_SCAN_FAULT |
		S5_CLEARANCE_SCAN_UNOBSERVED,
		TWF_ORW | TWF_BITCLR,
		&response_flags,
		TMO_FEVR);
	if (error != E_OK) return error;
	if ((response_flags & S5_CLEARANCE_SCAN_FAULT) != 0U) return E_SYS;
	if ((response_flags & S5_CLEARANCE_SCAN_BLOCKED) != 0U) {
		*result = S5_CLEARANCE_RESULT_FORWARD_BLOCKED;
	} else if ((response_flags & S5_CLEARANCE_SCAN_CLEAR) != 0U) {
		*result = S5_CLEARANCE_RESULT_CLEAR;
	} else if ((response_flags & S5_CLEARANCE_SCAN_UNOBSERVED) != 0U) {
		*result = S5_CLEARANCE_RESULT_UNOBSERVED;
	}
	return E_OK;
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

	tm_printf((UB *)"[S5 %u] pre-stop forward p1500 (held at same pulse)=",
		scan_number);
	print_distance(centre->distance_cm_x10);
	tm_printf((UB *)" cm; post-stop coarse p1300=");
	print_distance(right->distance_cm_x10);
	tm_printf((UB *)" (physical right; approach from higher pulse) "
		"p1700=");
	print_distance(left->distance_cm_x10);
	tm_printf((UB *)" (physical left; approach from lower pulse) cm; "
		"obstacle=%s; bypass_safe=%s; action=%s",
			  profile->obstacle_detected != 0U ? "YES" : "NO",
			  profile->safe_to_bypass != 0U ? "YES" : "NO",
			  (UB *)action);
}

#if S5_OBSTACLE_DENSE_SWEEP_ENABLE > 0U
static s5_ultrasonic_status_t scan_profile_sweep(
	s5_scan_sample_t *samples,
	uint8_t *near_counts,
	uint8_t *valid_counts
)
{
	uint8_t i;
	uint8_t incomplete_positions;
	uint16_t pulse_us;
	s5_ultrasonic_reading_t reading;
	s5_ultrasonic_status_t status;

	if (samples == 0 || near_counts == 0 || valid_counts == 0) {
		return S5_ULTRASONIC_INVALID;
	}

	incomplete_positions = 0U;
	tm_printf((UB *)"[S5 SCAN] pulse-to-range; low pulse=RIGHT, "
		"high pulse=LEFT\n");
	for (i = 0U; i < S5_PROFILE_SWEEP_COUNT; i++) {
		pulse_us = (uint16_t)(S5_SERVO_SCAN_MIN_PULSE_US +
			((uint32_t)i *
			 (S5_SERVO_SCAN_MAX_PULSE_US -
			  S5_SERVO_SCAN_MIN_PULSE_US)) /
			 (S5_PROFILE_SWEEP_COUNT - 1U));
		status = scan_position_filtered(
			pulse_us,
			&reading,
			S5_SAMPLE_COUNT,
			S5_MIN_VALID_SAMPLES,
			S5_SAMPLE_GAP_MS,
			S5_PROFILE_SETTLE_DELAY_MS,
			&valid_counts[i],
			&near_counts[i]);

		samples[i].angle_deg_x10 = scan_angle_for_pulse(pulse_us);
		samples[i].distance_cm_x10 = reading.distance_cm_x10;
		samples[i].valid = reading.valid;
		tm_printf((UB *)"[S5 SCAN] pulse=%u distance=",
			(UINT)pulse_us);
		if (reading.valid != 0U) {
			print_distance(reading.distance_cm_x10);
			tm_printf((UB *)" cm");
		} else {
			tm_printf((UB *)"NO_DATA");
		}
		tm_printf((UB *)" class=%s near=%u/%u valid=%u/%u\n",
			(UB *)range_class_name(near_counts[i], valid_counts[i]),
			(UINT)near_counts[i],
			(UINT)valid_counts[i],
			(UINT)valid_counts[i],
			(UINT)S5_SAMPLE_COUNT);
		tk_dly_tsk(S5_CONSOLE_DRAIN_DELAY_MS);

		if (status == S5_ULTRASONIC_SERVO_ERROR) return status;
		if (status != S5_ULTRASONIC_OK) {
			incomplete_positions++;
			continue;
		}
	}
	if (incomplete_positions != 0U) {
		tm_printf((UB *)"[S5 SCAN] %u pulse positions lacked enough "
			"valid echoes; turn clearance may be unavailable\n",
			(UINT)incomplete_positions);
	}
	return S5_ULTRASONIC_OK;
}

static void publish_nearest_scan_obstacle(
	const s5_scan_sample_t *samples
)
{
	uint16_t nearest_distance_cm_x10 = 0U;
	uint8_t found = 0U;
	uint8_t i;
	ER error;

	if (samples == 0) {
		tm_printf((UB *)"[S5 TEL] cannot publish obstacle range: "
			"scan data unavailable\n");
		return;
	}

	for (i = 0U; i < S5_PROFILE_SWEEP_COUNT; i++) {
		if (samples[i].valid != 0U &&
			(found == 0U ||
			 samples[i].distance_cm_x10 < nearest_distance_cm_x10)) {
			nearest_distance_cm_x10 = samples[i].distance_cm_x10;
			found = 1U;
		}
	}

	if (found == 0U) {
		tm_printf((UB *)"[S5 TEL] cannot publish obstacle range: "
			"no valid scan readings\n");
		return;
	}

	error = wifi_telemetry_publish(
		WIFI_TOPIC_OBSTACLE_CM_X10,
		(INT)nearest_distance_cm_x10);
	if (error != E_OK) {
		tm_printf((UB *)"[S5 TEL] obstacle range publish failed: %d\n",
			(INT)error);
	}
}

static const char *range_class_name(
	uint8_t near_count,
	uint8_t valid_count
)
{
	if (valid_count == 0U) return "NO_DATA";
	if (valid_count < S5_MIN_VALID_SAMPLES) return "INSUFFICIENT";
	if ((uint16_t)near_count * 5U >= (uint16_t)valid_count * 4U) {
		return "NEAR";
	}
	if ((uint16_t)near_count * 5U <= valid_count) {
		return "FAR";
	}
	return "MIXED";
}

static uint8_t dense_scan_obstacle_side_seen(
	const uint8_t *near_counts,
    const uint8_t *valid_counts,
	s5_obstacle_direction_t bypass_direction
)
{
	uint8_t i;
	uint8_t first_index;

	if (near_counts == 0 || valid_counts == 0) return 0U;
	first_index = bypass_direction == S5_DIRECTION_RIGHT
		? (uint8_t)(S5_PROFILE_SWEEP_COUNT / 2U + 1U)
		: 0U;
	for (i = first_index; i < S5_PROFILE_SWEEP_COUNT; i++) {
		if (bypass_direction == S5_DIRECTION_LEFT &&
			i >= (uint8_t)(S5_PROFILE_SWEEP_COUNT / 2U)) {
			break;
		}
		if (valid_counts[i] >= S5_MIN_VALID_SAMPLES &&
			near_counts[i] >= S5_MIN_VALID_SAMPLES) {
			return 1U;
		}
	}
	return 0U;
}

static s5_obstacle_direction_t print_scan_direction_preference(
	const uint8_t *near_counts,
	const uint8_t *valid_counts,
	uint16_t left_distance_cm_x10,
	uint16_t right_distance_cm_x10,
	uint8_t *preference_valid
)
{
	s5_scan_direction_diagnostic_t diagnostic;
	s5_profile_status_t status;
	s5_obstacle_direction_t coarse_direction;
	const char *preference;

	*preference_valid = 0U;
	status = s5_profile_prefer_scan_direction(
		near_counts,
		valid_counts,
		S5_PROFILE_SWEEP_COUNT,
		&diagnostic);
	if (status != S5_PROFILE_OK) {
		tm_printf((UB *)"[S5 PREFERENCE] unavailable: invalid scan\n");
		return S5_DIRECTION_NONE;
	}

	if (diagnostic.complete == 0U) {
		status = s5_profile_prefer_coarse_direction(
			left_distance_cm_x10,
			right_distance_cm_x10,
			&coarse_direction);
		if (status != S5_PROFILE_OK) {
			tm_printf((UB *)"[S5 PREFERENCE] dense scan incomplete; "
				"coarse fallback invalid (error=%u); "
				"car remains stopped\n", (UINT)status);
			return S5_DIRECTION_NONE;
		}
		*preference_valid = 1U;
		switch (coarse_direction) {
		case S5_DIRECTION_LEFT:
			preference = "LEFT";
			break;
		case S5_DIRECTION_RIGHT:
			preference = "RIGHT";
			break;
		default:
			preference = "NONE";
			break;
		}
		tm_printf((UB *)"[S5 PREFERENCE] incomplete scan; coarse=%s "
			"left=",
			(UB *)preference);
		print_distance(left_distance_cm_x10);
		tm_printf((UB *)" cm right=");
		print_distance(right_distance_cm_x10);
		tm_printf((UB *)" cm (direction hint only)\n");
		return coarse_direction;
	}

	switch (diagnostic.preferred_direction) {
	case S5_DIRECTION_LEFT:
		preference = "LEFT";
		break;
	case S5_DIRECTION_RIGHT:
		preference = "RIGHT";
		break;
	default:
		preference = "NONE (no clear preference)";
		break;
	}

	tm_printf((UB *)"[S5 PREFERENCE] FAR runs LEFT=%u/%u RIGHT=%u/%u "
		"preferred=%s (hint only)\n",
		(UINT)diagnostic.left_far_run_length,
		(UINT)diagnostic.positions_per_side,
		(UINT)diagnostic.right_far_run_length,
		(UINT)diagnostic.positions_per_side,
		(UB *)preference);
	*preference_valid = 1U;
	return diagnostic.preferred_direction;
}

static void print_positioning_plan(
	const s5_scan_sample_t *samples,
	const uint8_t *near_counts,
	const uint8_t *valid_counts,
	s5_obstacle_direction_t direction
)
{
	s5_profile_status_t status;
	uint16_t turn_angle_deg_x10;
	s5_clearance_rejection_reason_t clearance_reason;
	s5_turn_clearance_diagnostic_t clearance_diagnostic;
	s5_clearance_rejection_reason_t positioning_clearance_reason;

	if (direction != S5_DIRECTION_LEFT &&
		direction != S5_DIRECTION_RIGHT) {
		g_s5_turn_candidate_valid = 0U;
		g_s5_positioning_plan.valid = 0U;
		g_s5_positioning_plan.rejection_reason =
			S5_PLAN_REJECTION_INVALID_INPUT;
		tm_printf((UB *)"[S5 TURN] unavailable: no direction selected; "
			"robot remains stopped\n");
		return;
	}

	status = s5_profile_turn_angle_for_clearance(
		samples,
		near_counts,
		valid_counts,
		S5_PROFILE_SWEEP_COUNT,
		direction,
		S5_POSITIONING_ROBOT_WIDTH_CM_X10,
		S5_POSITIONING_ROBOT_LENGTH_CM_X10,
		S5_POSITIONING_CLEARANCE_MARGIN_CM_X10,
		S5_TURN_SENSOR_FORWARD_OFFSET_CM_X10,
		S5_TURN_MAX_ANGLE_DEG_X10,
		&turn_angle_deg_x10,
		&clearance_reason,
		&clearance_diagnostic);
	if (status != S5_PROFILE_OK || turn_angle_deg_x10 == 0U) {
		g_s5_turn_candidate_valid = 0U;
		tm_printf((UB *)"[S5 TURN] unavailable: reason=%s\n",
			(UB *)clearance_rejection_name(
				(uint8_t)clearance_reason));
	} else {
		g_s5_turn_direction = direction;
		g_s5_turn_angle_deg_x10 = turn_angle_deg_x10;
		g_s5_turn_candidate_valid = 1U;
		tm_printf((UB *)"[S5 TURN] candidate=%s angle=",
			direction == S5_DIRECTION_LEFT
				? (UB *)"LEFT" : (UB *)"RIGHT");
		print_distance(turn_angle_deg_x10);
		tm_printf((UB *)" deg (scan clearance)\n");
		if (turn_angle_deg_x10 > 600U) {
			s5_turn_clearance_diagnostic_t limit_diagnostic;
			uint16_t limit_turn_angle_deg_x10 = 0U;

			(void)s5_profile_turn_angle_for_clearance(
				samples,
				near_counts,
				valid_counts,
				S5_PROFILE_SWEEP_COUNT,
				direction,
				S5_POSITIONING_ROBOT_WIDTH_CM_X10,
				S5_POSITIONING_ROBOT_LENGTH_CM_X10,
				S5_POSITIONING_CLEARANCE_MARGIN_CM_X10,
				S5_TURN_SENSOR_FORWARD_OFFSET_CM_X10,
				600U,
				&limit_turn_angle_deg_x10,
				&positioning_clearance_reason,
				&limit_diagnostic);
			if (limit_diagnostic.valid != 0U) {
				tm_printf((UB *)"[S5 CLEARANCE] %s at 60.0 deg: "
					"minimum cross-track=",
					direction == S5_DIRECTION_LEFT
						? (UB *)"LEFT" : (UB *)"RIGHT");
				print_distance(
					limit_diagnostic.minimum_cross_track_cm_x10);
				tm_printf((UB *)" cm; required=");
				print_distance(
					limit_diagnostic.required_clearance_cm_x10);
				tm_printf((UB *)" cm; limiting sample=%u "
					"bearing=%d degx10; plan limit=60.0 deg\n",
					(UINT)limit_diagnostic.limiting_sample_index,
					(INT)samples[limit_diagnostic.
						limiting_sample_index].
						angle_deg_x10);
			}
		}
	}

	status = s5_profile_plan_positioning(
		samples,
		near_counts,
		valid_counts,
		S5_PROFILE_SWEEP_COUNT,
		direction,
		S5_POSITIONING_ROBOT_WIDTH_CM_X10,
		S5_POSITIONING_ROBOT_LENGTH_CM_X10,
		S5_POSITIONING_CLEARANCE_MARGIN_CM_X10,
		S5_TURN_SENSOR_FORWARD_OFFSET_CM_X10,
		S5_TURN_MAX_ANGLE_DEG_X10,
		S5_POSITIONING_DESIRED_FRONT_GAP_CM_X10,
		S5_POSITIONING_STAGING_FRONT_GAP_CM_X10,
		&g_s5_positioning_plan);
	if (status != S5_PROFILE_OK || g_s5_positioning_plan.valid == 0U) {
		tm_printf((UB *)"[S5 PLAN] unavailable: reason=%s",
			(UB *)plan_rejection_name(
				g_s5_positioning_plan.rejection_reason));
		if (g_s5_positioning_plan.rejection_reason ==
			S5_PLAN_REJECTION_CLEARANCE) {
			tm_printf((UB *)" clearance=%s",
				(UB *)clearance_rejection_name(
					g_s5_positioning_plan.
						clearance_rejection_reason));
		}
		tm_printf((UB *)"; no bypass motion\n");
		return;
	}

	g_s5_clearance_obstacle_seen = dense_scan_obstacle_side_seen(
		near_counts, valid_counts, direction);
	tm_printf((UB *)"[S5 CLEARANCE] initial obstacle-side evidence=%s\n",
		g_s5_clearance_obstacle_seen != 0U
			? (UB *)"YES" : (UB *)"NO");

	tm_printf((UB *)"[S5 PLAN] ready: turn=%u.%u deg forward=%u.%u cm "
		"lateral-offset=%u.%u cm\n",
		(UINT)(g_s5_positioning_plan.turn_angle_deg_x10 / 10U),
		(UINT)(g_s5_positioning_plan.turn_angle_deg_x10 % 10U),
		(UINT)(g_s5_positioning_plan.advance_distance_cm_x10 / 10U),
		(UINT)(g_s5_positioning_plan.advance_distance_cm_x10 % 10U),
		(UINT)(g_s5_positioning_plan.lateral_offset_cm_x10 / 10U),
		(UINT)(g_s5_positioning_plan.lateral_offset_cm_x10 % 10U));
}

#endif /* calibrated servo angles */

static void subsystem5_task(INT stacd, void *exinf)
{
	s5_ultrasonic_reading_t left;
	s5_ultrasonic_reading_t centre;
	s5_ultrasonic_reading_t right;
#if S5_OBSTACLE_DENSE_SWEEP_ENABLE > 0U
	s5_scan_sample_t profile_samples[S5_PROFILE_SWEEP_COUNT];
	uint8_t profile_near_counts[S5_PROFILE_SWEEP_COUNT];
	uint8_t profile_valid_counts[S5_PROFILE_SWEEP_COUNT];
#endif
	s5_obstacle_profile_t profile;
	s5_ultrasonic_status_t left_status;
	s5_ultrasonic_status_t centre_status;
	s5_ultrasonic_status_t right_status;
	uint16_t scan_number;
	uint8_t fault_mask;
	UINT clearance_request;
	UINT clearance_response;
	s5_clearance_scan_result_t clearance_result;
	s5_ultrasonic_status_t clearance_status;
	ER clearance_error;
#if S5_OBSTACLE_DENSE_SWEEP_ENABLE > 0U
	s5_ultrasonic_status_t sweep_status;
	s5_obstacle_direction_t preferred_direction;
	s5_obstacle_direction_t turn_direction;
	uint8_t preference_valid;
	uint8_t turn_direction_defaulted;
	s5_profile_status_t direction_status;
	UINT direction_result_flags;
	ER direction_result_error;
#endif

	(void)stacd;
	(void)exinf;
	scan_number = 0U;

	tm_printf((UB *)"[S5] scan task ready; TRIG=GP6 ECHO=GP7 SERVO=GP15\n");

	while (1) {
		scan_number++;
		if (scan_number == 0U) scan_number = 1U;
		g_s5_positioning_plan.valid = 0U;
		g_s5_turn_candidate_valid = 0U;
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
			0U,
			0,
			0);
		if (centre_status != S5_ULTRASONIC_OK) {
			fault_mask |= fault_bit_for_status(centre_status);
			goto scan_fault;
		}
		if (centre.distance_cm_x10 >= S5_DETECT_DISTANCE_X10) {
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
		right_status = scan_position_filtered(
			1300U,
			&right,
			S5_SAMPLE_COUNT,
			S5_MIN_VALID_SAMPLES,
			S5_SAMPLE_GAP_MS,
			300U,
			0,
			0);
		if (right_status != S5_ULTRASONIC_OK) {
			fault_mask |= fault_bit_for_status(right_status);
			goto scan_fault;
		}
		left_status = scan_position_filtered(
			1700U,
			&left,
			S5_SAMPLE_COUNT,
			S5_MIN_VALID_SAMPLES,
			S5_SAMPLE_GAP_MS,
			300U,
			0,
			0);
		if (left_status != S5_ULTRASONIC_OK) {
			fault_mask |= fault_bit_for_status(left_status);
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
#if S5_OBSTACLE_DENSE_SWEEP_ENABLE > 0U
			sweep_status = scan_profile_sweep(
				profile_samples,
				profile_near_counts,
				profile_valid_counts);
			if (sweep_status != S5_ULTRASONIC_OK) {
				fault_mask |= (uint8_t)(S5_FAULT_SWEEP |
					fault_bit_for_status(sweep_status));
				goto scan_fault;
			}
			publish_nearest_scan_obstacle(profile_samples);
			preferred_direction = print_scan_direction_preference(
				profile_near_counts,
				profile_valid_counts,
				left.distance_cm_x10,
				right.distance_cm_x10,
				&preference_valid);
			turn_direction = S5_DIRECTION_NONE;
			turn_direction_defaulted = 0U;
			if (preference_valid != 0U) {
				direction_status = s5_profile_select_turn_direction(
					preferred_direction,
					&turn_direction,
					&turn_direction_defaulted);
				if (direction_status != S5_PROFILE_OK) {
					tm_printf((UB *)"[S5 TURN] direction selection "
						"failed (error=%u); turn prohibited\n",
						(UINT)direction_status);
				} else if (turn_direction_defaulted != 0U) {
					tm_printf((UB *)"[S5 TURN] no clear preference; "
						"defaulting to RIGHT; turn requires "
						"verified clearance\n");
				}
			}
			g_s5_clearance_obstacle_seen = 0U;
			print_positioning_plan(
				profile_samples,
				profile_near_counts,
				profile_valid_counts,
				turn_direction);
#endif
		}
		print_profile(scan_number, &left, &centre, &right, &profile);
		tm_printf((UB *)"\n");

		{
			ER centre_error = s5_servo_move_smooth(1500U);
			if (centre_error != E_OK) {
				tm_printf((UB *)"[S5] CRITICAL: cannot centre servo: "
					"%d; turn prohibited\n", (INT)centre_error);
				(void)s5_latch_stop_request(
					S5_STOP_REQUEST_SENSOR_FAULT);
				while (1) tk_dly_tsk(1000);
			}
		}
		if (profile.obstacle_detected != 0U) {
#if S5_OBSTACLE_DENSE_SWEEP_ENABLE > 0U
			direction_result_flags = S5_DIRECTION_RESULT_READY;
			if (preferred_direction == S5_DIRECTION_LEFT) {
				direction_result_flags |=
					S5_DIRECTION_PREFERRED_LEFT;
			} else if (preferred_direction == S5_DIRECTION_RIGHT) {
				direction_result_flags |=
					S5_DIRECTION_PREFERRED_RIGHT;
			}
			if (turn_direction_defaulted != 0U) {
				direction_result_flags |=
					S5_DIRECTION_DEFAULTED_RIGHT;
			}
			direction_result_error = tk_set_flg(
				s5_stop_events, direction_result_flags);
			if (direction_result_error != E_OK) {
				tm_printf((UB *)"[S5] CRITICAL: direction result "
					"publish failed: %d; turn prohibited\n",
					(INT)direction_result_error);
				(void)s5_latch_stop_request(
					S5_STOP_REQUEST_SENSOR_FAULT);
				while (1) tk_dly_tsk(1000);
			}
#endif
			tm_printf((UB *)"[S5] stopped profile captured; awaiting "
				"bounded clearance-scan requests\n");
			while (1) {
				clearance_request = 0U;
				clearance_error = tk_wai_flg(
					s5_stop_events,
					S5_CLEARANCE_SCAN_REQUEST,
					TWF_ORW | TWF_BITCLR,
					&clearance_request,
					TMO_FEVR);
				if (clearance_error != E_OK) {
					tm_printf((UB *)"[S5] clearance request wait "
						"failed: %d; scans stopped\n",
						(INT)clearance_error);
					(void)s5_latch_stop_request(
						S5_STOP_REQUEST_SENSOR_FAULT);
					while (1) tk_dly_tsk(1000);
				}

				clearance_result = S5_CLEARANCE_RESULT_PRESENT;
				clearance_status = scan_obstacle_clearance(
					g_s5_clearance_bypass_direction,
					&clearance_result);
				clearance_response = S5_CLEARANCE_SCAN_DONE;
				if (clearance_status != S5_ULTRASONIC_OK) {
					fault_mask = fault_bit_for_status(
						clearance_status);
					(void)s5_latch_stop_request(
						S5_STOP_REQUEST_SENSOR_FAULT);
					clearance_response |=
						S5_CLEARANCE_SCAN_FAULT;
					tm_printf((UB *)"[S5 CLEARANCE] scan fault "
						"mask=0x%02x\n", (UINT)fault_mask);
				} else if (clearance_result ==
					S5_CLEARANCE_RESULT_CLEAR) {
					clearance_response |=
						S5_CLEARANCE_SCAN_CLEAR;
					tm_printf((UB *)"[S5 CLEARANCE] obstacle side "
						"and forward path clear\n");
				} else if (clearance_result ==
					S5_CLEARANCE_RESULT_FORWARD_BLOCKED) {
					clearance_response |=
						S5_CLEARANCE_SCAN_BLOCKED;
					tm_printf((UB *)"[S5 CLEARANCE] forward path "
						"blocked; remain stopped\n");
				} else if (clearance_result ==
					S5_CLEARANCE_RESULT_UNOBSERVED) {
					clearance_response |=
						S5_CLEARANCE_SCAN_UNOBSERVED;
					tm_printf((UB *)"[S5 CLEARANCE] obstacle side "
						"not positively observed; remain stopped\n");
				} else {
					tm_printf((UB *)"[S5 CLEARANCE] obstacle "
						"still detected beside car\n");
				}
				clearance_error = tk_set_flg(
					s5_stop_events, clearance_response);
				if (clearance_error != E_OK) {
					tm_printf((UB *)"[S5] clearance result "
						"publish failed: %d\n",
						(INT)clearance_error);
					(void)s5_latch_stop_request(
						S5_STOP_REQUEST_SENSOR_FAULT);
					while (1) tk_dly_tsk(1000);
				}
			}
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
			  (UB *)status_name(right_status),
			  (UB *)status_name(centre_status),
			  (UB *)status_name(left_status));
		while (1) {
			tk_dly_tsk(1000);
		}
	}
}

#if APP_TEST
static ER s5_servo_calibration_visit(
	uint16_t pulse_us,
	const char *approach
)
{
	ER error = s5_servo_move_smooth(pulse_us);
	if (error != E_OK) {
		tm_printf((UB *)"[SERVO CAL] move to %u us failed: %d\n",
			(UINT)pulse_us, (INT)error);
		return error;
	}

	tm_printf((UB *)"[SERVO CAL] approach=%s pulse=%u us; measure "
		"transducer bearing relative to chassis forward during next %u s\n",
		(UB *)approach,
		(UINT)pulse_us,
		(UINT)(S5_SERVO_CALIBRATION_DWELL_MS / 1000U));
	error = tk_dly_tsk(S5_SERVO_CALIBRATION_DWELL_MS);
	if (error != E_OK) {
		tm_printf((UB *)"[SERVO CAL] measurement dwell failed: %d\n",
			(INT)error);
	}
	return error;
}

EXPORT ER subsystem5_calibrate_servo_bearing(void)
{
	uint32_t elapsed_ms;
	uint16_t pulse_us;
	ER error;

	tm_printf((UB *)"\n[SERVO CAL] motors remain stopped; no drive commands "
		"will be issued\n"
		"[SERVO CAL] Set chassis forward to 0 degrees; measure the "
		"ultrasonic transducer axis relative to that line.\n"
		"[SERVO CAL] Sweep begins in %u seconds; record each pulse and "
		"bearing from the serial output.\n",
		(UINT)(S5_SERVO_CALIBRATION_COUNTDOWN_MS / 1000U));
	for (elapsed_ms = 0U;
	     elapsed_ms < S5_SERVO_CALIBRATION_COUNTDOWN_MS;
	     elapsed_ms += 1000U) {
		error = tk_dly_tsk(1000U);
		if (error != E_OK) {
			tm_printf((UB *)"[SERVO CAL] countdown delay failed: %d\n",
				(INT)error);
			return error;
		}
		tm_printf((UB *)"[SERVO CAL] starting in %u seconds\n",
			(UINT)((S5_SERVO_CALIBRATION_COUNTDOWN_MS -
				elapsed_ms - 1000U) / 1000U));
	}

	for (pulse_us = S5_SERVO_SCAN_MIN_PULSE_US;
	     pulse_us <= S5_SERVO_SCAN_MAX_PULSE_US;
	     pulse_us = (uint16_t)(pulse_us + 100U)) {
		error = s5_servo_calibration_visit(
			pulse_us,
			pulse_us == S5_SERVO_SCAN_MIN_PULSE_US
				? "decreasing" : "increasing");
		if (error != E_OK) return error;
	}
	for (pulse_us = (uint16_t)(S5_SERVO_SCAN_MAX_PULSE_US - 100U);
	     pulse_us >= S5_SERVO_SCAN_MIN_PULSE_US;
	     pulse_us = (uint16_t)(pulse_us - 100U)) {
		error = s5_servo_calibration_visit(pulse_us, "decreasing");
		if (error != E_OK) return error;
		if (pulse_us == S5_SERVO_SCAN_MIN_PULSE_US) break;
	}

	error = s5_servo_move_smooth(1500U);
	if (error != E_OK) {
		tm_printf((UB *)"[SERVO CAL] failed to return to centre: %d\n",
			(INT)error);
		return error;
	}
	tm_printf((UB *)"[SERVO CAL] sweep complete; servo returned to 1500 us\n");
	return E_OK;
}
#endif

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
