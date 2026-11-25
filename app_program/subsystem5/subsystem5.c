/* Buddy 5 task: scan left, centre, and right, then publish a packed profile. */
#include "subsystem5.h"
#include "drv_servo.h"
#include "drv_ultrasonic.h"
#include "obstacle_scan.h"
#include "../subsystem1/subsystem1.h"
#include "../bench_config.h"

#define S5_SAMPLE_COUNT       (5U)
#define S5_MIN_VALID_SAMPLES  (3U)
#define S5_SAMPLE_GAP_MS      (70U)
#define S5_ULTRASONIC_RETRIGGER_GAP_MS (60U)
#define S5_SIDE_SAMPLE_COUNT  (3U)
#define S5_SIDE_MIN_VALID_SAMPLES (2U)
#define S5_SIDE_SETTLE_DELAY_MS (150U)
#define S5_SIDE_ADAPTIVE_AGREEMENT_CM_X10 (20U)
#define S5_SIDE_EDGE_CONFIRM_SAMPLE_COUNT (5U)
#define S5_SIDE_EDGE_CONFIRM_MIN_VALID_SAMPLES (3U)
#define S5_SIDE_EDGE_CONFIRM_SETTLE_DELAY_MS (200U)
#define S5_FORWARD_SAMPLE_COUNT (3U)
#define S5_FORWARD_MIN_VALID_SAMPLES (2U)
#define S5_FORWARD_SAMPLE_GAP_MS (S5_ULTRASONIC_RETRIGGER_GAP_MS)
#define S5_FORWARD_SETTLE_DELAY_MS (200U)
#define S5_APPROACH_SIDE_TRIGGER_DISTANCE_CM_X10 \
	(S5_PROFILE_NEAR_DISTANCE_X10)
#define S5_APPROACH_SIDE_MIN_NEAR_SAMPLES (2U)
#define S5_APPROACH_SIDE_PROBE_COUNT (6U)
#define S5_PROFILE_SWEEP_COUNT (53U)
#define S5_PROFILE_COARSE_SAMPLE_COUNT (3U)
#define S5_PROFILE_COARSE_MIN_VALID_SAMPLES (2U)
#define S5_PROFILE_COARSE_SAMPLE_GAP_MS (S5_ULTRASONIC_RETRIGGER_GAP_MS)
#define S5_PROFILE_COARSE_SETTLE_DELAY_MS (105U)
#define S5_PROFILE_COARSE_ADAPTIVE_AGREEMENT_CM_X10 (20U)
#define S5_RANGE_CLASS_CUTOFF_CM_X10 \
	(S5_APPROACH_SIDE_TRIGGER_DISTANCE_CM_X10)
#define S5_CONSOLE_DRAIN_DELAY_MS (10U)
#define S5_SERVO_MOVE_STEP_US (25U)
#define S5_SERVO_MOVE_DELAY_MS (20U)
#define S5_PROFILE_SETTLE_DELAY_MS (225U)
#define S5_SCAN_PAUSE_MS       (50U)
#define S5_SERVO_SCAN_MIN_PULSE_US (900U)
#define S5_SERVO_SCAN_MAX_PULSE_US (2200U)
#define S5_SERVO_CALIBRATION_MIN_PULSE_US (900U)
#define S5_SERVO_CALIBRATION_MAX_PULSE_US (2200U)
#define S5_SERVO_CALIBRATION_DWELL_MS (3000U)
#define S5_SERVO_CALIBRATION_COUNTDOWN_MS (5000U)
#define S5_POSITIONING_ROBOT_WIDTH_CM_X10 (125U)
#define S5_POSITIONING_ROBOT_LENGTH_CM_X10 (175U)
#define S5_POSITIONING_CLEARANCE_MARGIN_CM_X10 (50U)
#define S5_POSITIONING_SIDE_CLEARANCE_MARGIN_CM_X10 (70U)
#define S5_POSITIONING_DESIRED_FRONT_GAP_CM_X10 (300U)
#define S5_POSITIONING_STAGING_FRONT_GAP_CM_X10 (450U)
#define S5_TURN_SENSOR_FORWARD_OFFSET_CM_X10 (100U)
#define S5_TURN_MAX_ANGLE_DEG_X10 (650U)
#define S5_TURN_RESCAN_LIMIT_DEG_X10 (600U)
#define S5_TURN_RESCAN_SAMPLE_COUNT (5U)
#define S5_TURN_RESCAN_MIN_VALID_SAMPLES (3U)
#define S5_TURN_RESCAN_SETTLE_DELAY_MS (300U)
#define S5_CLEARANCE_MIN_SIDE_NEAR_RUN (1U)
#define S5_FORWARD_SCAN_RETRIES (2U)
#define S5_SIDE_SCAN_RETRIES (2U)
#define S5_SIDE_MAX_FAILED_PULSES (2U)
#define S5_SIDE_MIN_VALID_PULSES (6U)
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
/* Dense-scan evidence is historical only; it cannot prove a clearance-side
 * transition without a positive observation from the stopped side sweep. */
static uint8_t g_s5_clearance_dense_obstacle_seen;
static uint8_t g_s5_clearance_side_confirmed;
static volatile uint8_t g_s5_forward_only_clearance_request;
static s5_clearance_edge_observation_t g_s5_clearance_edge_observation;
static volatile uint16_t g_s5_latest_forward_distance_cm_x10;
static volatile uint8_t g_s5_latest_forward_distance_valid;

#if TM_REST_SERVER && APP_REMOTE_DRIVE_TEST
#define S5_AUTO_CANCEL (1U << 14)
static ID s5_auto_tid;
static volatile bool s5_auto_cancelled;
static volatile uint32_t s5_auto_forward_timestamp;
#define S5_AUTO_FORWARD_MAX_AGE_MS 3000U
static bool (*s5_auto_continue)(void);
#else
#define S5_AUTO_CANCEL 0U
#define s5_auto_cancelled false
#endif

static ER s5_publish_obstacle_range(uint16_t distance_cm_x10);

static uint8_t s5_capture_uptime_ms(uint32_t *uptime_ms)
{
	SYSTIM now;
	ER error;

	error = tk_get_otm(&now);
	if (error != E_OK) {
		tm_printf((UB *)"[S5 TIMING] clock read failed: %d; "
			"timing unavailable\n", (INT)error);
		return 0U;
	}
	*uptime_ms = (uint32_t)now.lo;
	return 1U;
}

static uint32_t s5_elapsed_ms(uint32_t start_ms, uint32_t end_ms)
{
	return (uint32_t)(end_ms - start_ms);
}

static struct
{
    /* 2050 us does not fit in the old 11-bit field (maximum 2047). */
    uint16_t current_pulse_us;
} g_s5_servo_state = {S5_SERVO_FORWARD_PULSE_US};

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

EXPORT ER s5_get_latest_forward_distance(uint16_t *distance_cm_x10)
{
	if (distance_cm_x10 == 0) return E_PAR;
	if (g_s5_latest_forward_distance_valid == 0U) return E_OBJ;
#if TM_REST_SERVER && APP_REMOTE_DRIVE_TEST
	uint32_t sample_time = s5_auto_forward_timestamp;
	uint32_t now;
	if (!s5_capture_uptime_ms(&now) ||
	    s5_elapsed_ms(sample_time, now) > S5_AUTO_FORWARD_MAX_AGE_MS)
		return E_OBJ;
#endif
	*distance_cm_x10 = g_s5_latest_forward_distance_cm_x10;
	return E_OK;
}

EXPORT ER s5_get_clearance_edge_observation(
	s5_clearance_edge_observation_t *observation
)
{
	if (observation == 0) return E_PAR;
	*observation = g_s5_clearance_edge_observation;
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

static ER s5_request_obstacle_stop_and_wait(const char *detection_source)
{
	UINT acknowledged = 0U;
	ER error;

	error = s5_latch_stop_request(S5_STOP_REQUEST_OBSTACLE);
	if (error != E_OK) return error;

	tm_printf((UB *)"[S5] %s obstacle; stop request latched; "
		"waiting for motor stop\n",
		(UB *)detection_source);
	error = tk_wai_flg(s5_stop_events,
			   S5_STOP_ACKNOWLEDGED | S5_AUTO_CANCEL,
			   TWF_ORW | TWF_BITCLR,
			   &acknowledged,
			   TMO_FEVR);
	return (acknowledged & S5_AUTO_CANCEL) ? E_RLWAI : error;
}

static ER s5_servo_move_smooth(uint16_t target_pulse_us)
{
	uint16_t next_pulse_us;
	ER error;

	if (target_pulse_us < S5_SERVO_CALIBRATION_MIN_PULSE_US ||
		target_pulse_us > S5_SERVO_CALIBRATION_MAX_PULSE_US) {
		return E_PAR;
	}

	while (g_s5_servo_state.current_pulse_us != target_pulse_us) {
		if (s5_auto_cancelled) return E_RLWAI;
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
	uint16_t adaptive_agreement_cm_x10,
	uint8_t *valid_sample_count,
	uint8_t *near_sample_count,
	uint8_t *sample_saved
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
	if (sample_saved != 0) *sample_saved = 0U;
	if (required_samples == 0U ||
		required_samples > S5_SAMPLE_COUNT ||
		min_valid_samples == 0U ||
		min_valid_samples > required_samples ||
		(adaptive_agreement_cm_x10 != 0U &&
		 required_samples < 3U)) {
		return S5_ULTRASONIC_INVALID;
	}
	servo_error = s5_servo_move_smooth(pulse_us);
	if (servo_error != E_OK) return S5_ULTRASONIC_SERVO_ERROR;

	if (settle_delay_ms != 0U) tk_dly_tsk(settle_delay_ms);
	sample_count = 0U;
	near_count = 0U;
	last_status = S5_ULTRASONIC_TIMEOUT;

	for (i = 0U; i < required_samples; i++) {
		if (s5_auto_cancelled) return S5_ULTRASONIC_SERVO_ERROR;
		status = s5_ultrasonic_read(&sample);
		last_status = status;
		if (status == S5_ULTRASONIC_OK && sample.valid != 0U) {
			samples[sample_count].distance_cm_x10 = sample.distance_cm_x10;
			if (sample.distance_cm_x10 < S5_RANGE_CLASS_CUTOFF_CM_X10) {
				near_count++;
			}
			sample_count++;
		}
		if (adaptive_agreement_cm_x10 != 0U && i == 1U &&
			sample_count == 2U) {
			uint16_t first = samples[0].distance_cm_x10;
			uint16_t second = samples[1].distance_cm_x10;
			uint16_t difference = first > second
				? (uint16_t)(first - second)
				: (uint16_t)(second - first);
			uint8_t same_stop_class = (uint8_t)(
				(first < S5_DETECT_DISTANCE_X10) ==
				(second < S5_DETECT_DISTANCE_X10));
			uint8_t same_profile_class = (uint8_t)(
				(first < S5_RANGE_CLASS_CUTOFF_CM_X10) ==
				(second < S5_RANGE_CLASS_CUTOFF_CM_X10));

			if (same_stop_class != 0U &&
				same_profile_class != 0U &&
				difference <= adaptive_agreement_cm_x10) {
				if (sample_saved != 0) *sample_saved = 1U;
				break;
			}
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

	/* For an even sample count, use the lower middle (nearer) reading so a
	 * single near echo cannot be outvoted as clear by a farther echo. */
	reading->distance_cm_x10 =
		samples[(sample_count - 1U) / 2U].distance_cm_x10;
	reading->valid = 1U;
	return S5_ULTRASONIC_OK;
}

static s5_ultrasonic_status_t scan_obstacle_clearance(
	s5_obstacle_direction_t bypass_direction,
	s5_clearance_scan_result_t *result,
	uint8_t forward_only
)
{
	static const uint16_t right_side_pulses[] = {
		900U, 950U, 1050U, 1200U, 1300U, 1400U, 1500U,
		S5_SERVO_FORWARD_PULSE_US
	};
	static const uint16_t left_side_pulses[] = {
		2200U, 2150U, 2100U, 2050U, 2000U, 1950U, 1900U,
		1800U, 1700U, S5_SERVO_FORWARD_PULSE_US
	};
	const uint16_t *side_pulses;
	s5_ultrasonic_reading_t reading;
	s5_ultrasonic_status_t status;
	ER servo_error;
	uint16_t nearest_distance_cm_x10;
	uint8_t pulse_count;
	uint8_t i;
	uint8_t side_obstacle_detected;
	uint8_t side_near_count;
	uint8_t side_near_run;
	uint8_t side_max_near_run;
	uint8_t side_failed_count;
	uint8_t side_valid_count;
	uint8_t previous_near;
	uint8_t edge_found;
	uint16_t edge_pulse_us;
	uint16_t edge_near_pulse_us;
	uint8_t edge_confirmed;
	uint8_t timeout_retry;
	uint8_t timing_valid;
	uint8_t forward_timing_valid;
	uint8_t side_timing_valid;
	uint8_t forward_retry_count;
	uint8_t side_retry_count;
	uint8_t forward_valid_samples;
	uint8_t forward_near_samples;
	uint8_t side_saved_samples;
	uint8_t side_samples_saved;
	uint32_t clearance_start_ms;
	uint32_t forward_start_ms;
	uint32_t forward_end_ms;
	uint32_t side_start_ms;
	uint32_t side_end_ms;
	uint32_t clearance_end_ms;

	if (result == 0 || (forward_only == 0U &&
		(bypass_direction != S5_DIRECTION_LEFT &&
		 bypass_direction != S5_DIRECTION_RIGHT))) {
		return S5_ULTRASONIC_INVALID;
	}
	*result = S5_CLEARANCE_RESULT_PRESENT;
	timing_valid = s5_capture_uptime_ms(&clearance_start_ms);
	forward_timing_valid = s5_capture_uptime_ms(&forward_start_ms);
	forward_retry_count = 0U;
	side_retry_count = 0U;
	forward_valid_samples = 0U;
	forward_near_samples = 0U;
	g_s5_clearance_edge_observation.side_near_count = 0U;
	g_s5_clearance_edge_observation.side_max_near_run = 0U;
	g_s5_clearance_edge_observation.side_pulse_count = 0U;
	g_s5_clearance_edge_observation.obstacle_detected = 0U;
	g_s5_clearance_edge_observation.edge_found = 0U;
	g_s5_clearance_edge_observation.edge_pulse_us = 0U;
	g_s5_clearance_edge_observation.edge_confidence = 0U;

	status = S5_ULTRASONIC_TIMEOUT;
	for (timeout_retry = 0U;
		timeout_retry <= S5_FORWARD_SCAN_RETRIES;
		timeout_retry++) {
		status = scan_position_filtered(
			S5_SERVO_FORWARD_PULSE_US,
			&reading,
			S5_FORWARD_SAMPLE_COUNT,
			S5_FORWARD_MIN_VALID_SAMPLES,
			S5_FORWARD_SAMPLE_GAP_MS,
			S5_FORWARD_SETTLE_DELAY_MS,
			0U,
			&forward_valid_samples,
			&forward_near_samples,
			0);
		if (status == S5_ULTRASONIC_OK) break;
		if ((status != S5_ULTRASONIC_TIMEOUT &&
			status != S5_ULTRASONIC_INVALID) ||
			timeout_retry == S5_FORWARD_SCAN_RETRIES) {
			break;
		}
		forward_retry_count++;
		tm_printf((UB *)"[S5 CLEAR SCAN] pulse=%u status=%s; "
			"retry=%u/%u\n",
			(UINT)S5_SERVO_FORWARD_PULSE_US,
			(UB *)status_name(status),
			(UINT)(timeout_retry + 1U),
			(UINT)S5_FORWARD_SCAN_RETRIES);
		tk_dly_tsk(S5_SAMPLE_GAP_MS);
	}
	if (status != S5_ULTRASONIC_OK) {
		forward_timing_valid = (uint8_t)(
			forward_timing_valid != 0U &&
			s5_capture_uptime_ms(&forward_end_ms));
		timing_valid = (uint8_t)(
			timing_valid != 0U &&
			s5_capture_uptime_ms(&clearance_end_ms));
		tm_printf((UB *)"[S5 CLEAR SCAN] pulse=%u failed: status=%s "
			"valid=%u/%u attempts=%u retries=%u\n",
			(UINT)S5_SERVO_FORWARD_PULSE_US,
			(UB *)status_name(status),
			(UINT)forward_valid_samples,
			(UINT)S5_FORWARD_SAMPLE_COUNT,
			(UINT)(timeout_retry + 1U),
			(UINT)timeout_retry);
		if (timing_valid != 0U && forward_timing_valid != 0U) {
			tm_printf((UB *)"[S5 TIMING] clearance forward=%u ms "
				"total=%u ms; result=sensor-error; forward-retries=%u\n",
				(UINT)s5_elapsed_ms(forward_start_ms, forward_end_ms),
				(UINT)s5_elapsed_ms(clearance_start_ms,
					clearance_end_ms),
				(UINT)forward_retry_count);
		}
		return status;
	}
	forward_timing_valid = (uint8_t)(
		forward_timing_valid != 0U &&
		s5_capture_uptime_ms(&forward_end_ms));
	nearest_distance_cm_x10 = reading.distance_cm_x10;
	tm_printf((UB *)"[S5 CLEAR SCAN] pulse=%u distance=",
		(UINT)S5_SERVO_FORWARD_PULSE_US);
	print_distance(reading.distance_cm_x10);
	tm_printf((UB *)" cm path=forward\n");
	if (reading.distance_cm_x10 < S5_DETECT_DISTANCE_X10) {
		servo_error = s5_publish_obstacle_range(
			nearest_distance_cm_x10);
		if (servo_error != E_OK) {
			tm_printf((UB *)"[S5 TEL] clearance range publish "
				"failed: %d\n", (INT)servo_error);
		}
		*result = S5_CLEARANCE_RESULT_FORWARD_BLOCKED;
		timing_valid = (uint8_t)(
			timing_valid != 0U &&
			s5_capture_uptime_ms(&clearance_end_ms));
		if (timing_valid != 0U && forward_timing_valid != 0U) {
			tm_printf((UB *)"[S5 TIMING] clearance forward=%u ms "
				"total=%u ms; result=forward-blocked; forward-retries=%u\n",
				(UINT)s5_elapsed_ms(forward_start_ms, forward_end_ms),
				(UINT)s5_elapsed_ms(clearance_start_ms,
					clearance_end_ms),
				(UINT)forward_retry_count);
		}
		return S5_ULTRASONIC_OK;
	}
	if (forward_only != 0U) {
		*result = S5_CLEARANCE_RESULT_FORWARD_CLEAR;
		timing_valid = (uint8_t)(
			timing_valid != 0U &&
			s5_capture_uptime_ms(&clearance_end_ms));
		if (timing_valid != 0U && forward_timing_valid != 0U) {
			tm_printf((UB *)"[S5 TIMING] clearance forward=%u ms "
				"total=%u ms; result=forward-clear\n",
				(UINT)s5_elapsed_ms(forward_start_ms, forward_end_ms),
				(UINT)s5_elapsed_ms(clearance_start_ms,
					clearance_end_ms));
		}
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
	side_failed_count = 0U;
	side_valid_count = 0U;
	side_samples_saved = 0U;
	previous_near = 0U;
	edge_found = 0U;
	edge_pulse_us = 0U;
	edge_near_pulse_us = 0U;
	edge_confirmed = 0U;
	side_timing_valid = s5_capture_uptime_ms(&side_start_ms);
	tm_printf((UB *)"[S5 CLEAR SCAN] obstacle-side sweep endpoint-first: %s "
		"pulse=%u..%u us positions=%u samples=%u (min-valid=%u, "
		"adaptive if first two agree within ",
		bypass_direction == S5_DIRECTION_LEFT
			? (UB *)"RIGHT" : (UB *)"LEFT",
		(UINT)side_pulses[0],
		(UINT)side_pulses[pulse_count - 1U],
		(UINT)pulse_count,
		(UINT)S5_SIDE_SAMPLE_COUNT,
		(UINT)S5_SIDE_MIN_VALID_SAMPLES,
		(UINT)S5_SIDE_ADAPTIVE_AGREEMENT_CM_X10);
	print_distance(S5_SIDE_ADAPTIVE_AGREEMENT_CM_X10);
	tm_printf((UB *)" cm near-threshold<");
	print_distance(S5_DETECT_DISTANCE_X10);
	tm_printf((UB *)" cm; forward center measured separately)\n");
	for (i = 0U; i < pulse_count; i++) {
		status = S5_ULTRASONIC_TIMEOUT;
		for (timeout_retry = 0U;
			timeout_retry <= S5_SIDE_SCAN_RETRIES;
			timeout_retry++) {
			status = scan_position_filtered(
				side_pulses[i],
				&reading,
				S5_SIDE_SAMPLE_COUNT,
				S5_SIDE_MIN_VALID_SAMPLES,
				S5_SAMPLE_GAP_MS,
				S5_SIDE_SETTLE_DELAY_MS,
				S5_SIDE_ADAPTIVE_AGREEMENT_CM_X10,
				0,
				0,
				&side_saved_samples);
			if (status == S5_ULTRASONIC_OK) break;
			if ((status != S5_ULTRASONIC_TIMEOUT &&
				status != S5_ULTRASONIC_INVALID) ||
				timeout_retry == S5_SIDE_SCAN_RETRIES) {
				break;
			}
			side_retry_count++;
			tm_printf((UB *)"[S5 CLEAR SCAN] pulse=%u status=%s; "
				"retry=%u/%u\n",
				(UINT)side_pulses[i],
				(UB *)status_name(status),
				(UINT)(timeout_retry + 1U),
				(UINT)S5_SIDE_SCAN_RETRIES);
			tk_dly_tsk(S5_SAMPLE_GAP_MS);
		}
		if (status != S5_ULTRASONIC_OK) {
			tm_printf((UB *)"[S5 CLEAR SCAN] pulse=%u failed: "
				"status=%s attempts=%u retries=%u\n",
				(UINT)side_pulses[i],
				(UB *)status_name(status),
				(UINT)(timeout_retry + 1U),
				(UINT)timeout_retry);
			if (status != S5_ULTRASONIC_TIMEOUT &&
				status != S5_ULTRASONIC_INVALID) {
				side_timing_valid = (uint8_t)(
					side_timing_valid != 0U &&
					s5_capture_uptime_ms(&side_end_ms));
				timing_valid = (uint8_t)(
					timing_valid != 0U &&
					s5_capture_uptime_ms(&clearance_end_ms));
				if (timing_valid != 0U &&
					forward_timing_valid != 0U &&
					side_timing_valid != 0U) {
					tm_printf((UB *)"[S5 TIMING] clearance "
						"forward=%u ms side=%u ms total=%u ms; "
						"result=sensor-error; retries=%u failed=%u/%u\n",
						(UINT)s5_elapsed_ms(forward_start_ms,
							forward_end_ms),
						(UINT)s5_elapsed_ms(side_start_ms,
							side_end_ms),
						(UINT)s5_elapsed_ms(clearance_start_ms,
							clearance_end_ms),
						(UINT)side_retry_count,
						(UINT)side_failed_count,
						(UINT)pulse_count);
				}
				return status;
			}
			side_failed_count++;
			side_near_run = 0U;
			previous_near = 0U;
			continue;
		}
		side_valid_count++;
		if (side_saved_samples != 0U) side_samples_saved++;
		tm_printf((UB *)"[S5 CLEAR SCAN] pulse=%u distance=",
			(UINT)side_pulses[i]);
		print_distance(reading.distance_cm_x10);
		tm_printf((UB *)" cm path=obstacle-side\n");
		if (reading.distance_cm_x10 < nearest_distance_cm_x10) {
			nearest_distance_cm_x10 = reading.distance_cm_x10;
		}
		if (reading.distance_cm_x10 < S5_DETECT_DISTANCE_X10) {
			side_near_count++;
			side_near_run++;
			previous_near = 1U;
			edge_near_pulse_us = side_pulses[i];
			if (side_near_run > side_max_near_run) {
				side_max_near_run = side_near_run;
			}
		} else {
			if (previous_near != 0U && edge_found == 0U) {
				edge_found = 1U;
				edge_pulse_us = side_pulses[i];
			}
			side_near_run = 0U;
		}
	}
	if (side_failed_count > S5_SIDE_MAX_FAILED_PULSES ||
		side_valid_count < S5_SIDE_MIN_VALID_PULSES) {
		tm_printf((UB *)"[S5 CLEAR SCAN] side samples unusable: "
			"failed=%u valid=%u/%u\n",
			(UINT)side_failed_count,
			(UINT)side_valid_count,
			(UINT)pulse_count);
		side_timing_valid = (uint8_t)(
			side_timing_valid != 0U &&
			s5_capture_uptime_ms(&side_end_ms));
		timing_valid = (uint8_t)(
			timing_valid != 0U &&
			s5_capture_uptime_ms(&clearance_end_ms));
		if (timing_valid != 0U && forward_timing_valid != 0U &&
			side_timing_valid != 0U) {
			tm_printf((UB *)"[S5 TIMING] clearance forward=%u ms "
				"side=%u ms total=%u ms; result=insufficient-side-data; "
				"retries=%u failed=%u/%u\n",
				(UINT)s5_elapsed_ms(forward_start_ms, forward_end_ms),
				(UINT)s5_elapsed_ms(side_start_ms, side_end_ms),
				(UINT)s5_elapsed_ms(clearance_start_ms, clearance_end_ms),
				(UINT)side_retry_count,
				(UINT)side_failed_count,
				(UINT)pulse_count);
		}
		return S5_ULTRASONIC_INVALID;
	}
	/* Re-sample a near-to-far transition for stronger edge evidence. */
	if (edge_found != 0U && edge_near_pulse_us != 0U) {
		status = scan_position_filtered(
			edge_near_pulse_us,
			&reading,
			S5_SIDE_EDGE_CONFIRM_SAMPLE_COUNT,
			S5_SIDE_EDGE_CONFIRM_MIN_VALID_SAMPLES,
			S5_SAMPLE_GAP_MS,
			S5_SIDE_EDGE_CONFIRM_SETTLE_DELAY_MS,
			0U,
			0,
			0,
			0);
		if (status != S5_ULTRASONIC_OK) {
			tm_printf((UB *)"[S5 CLEAR SCAN] edge confirmation failed "
				"at pulse=%u status=%s\n",
				(UINT)edge_near_pulse_us,
				(UB *)status_name(status));
			side_timing_valid = (uint8_t)(
				side_timing_valid != 0U &&
				s5_capture_uptime_ms(&side_end_ms));
			timing_valid = (uint8_t)(
				timing_valid != 0U &&
				s5_capture_uptime_ms(&clearance_end_ms));
			if (timing_valid != 0U && forward_timing_valid != 0U &&
				side_timing_valid != 0U) {
				tm_printf((UB *)"[S5 TIMING] clearance forward=%u ms "
					"side=%u ms total=%u ms; result=edge-confirmation-error\n",
					(UINT)s5_elapsed_ms(forward_start_ms,
						forward_end_ms),
					(UINT)s5_elapsed_ms(side_start_ms, side_end_ms),
					(UINT)s5_elapsed_ms(clearance_start_ms,
						clearance_end_ms));
			}
			return status;
		}
		if (reading.distance_cm_x10 < S5_DETECT_DISTANCE_X10) {
			edge_confirmed = 1U;
			tm_printf((UB *)"[S5 CLEAR SCAN] edge confirmation "
				"pulse=%u distance=",
				(UINT)edge_near_pulse_us);
			print_distance(reading.distance_cm_x10);
			tm_printf((UB *)" cm\n");
		} else {
			tm_printf((UB *)"[S5 CLEAR SCAN] edge confirmation "
				"rejected at pulse=%u distance=",
				(UINT)edge_near_pulse_us);
			print_distance(reading.distance_cm_x10);
			tm_printf((UB *)" cm\n");
		}
	}
	g_s5_clearance_edge_observation.side_near_count = side_near_count;
	g_s5_clearance_edge_observation.side_max_near_run = side_max_near_run;
	g_s5_clearance_edge_observation.side_pulse_count = pulse_count;
	g_s5_clearance_edge_observation.obstacle_detected =
		(uint8_t)(side_max_near_run >=
			S5_CLEARANCE_MIN_SIDE_NEAR_RUN);
	g_s5_clearance_edge_observation.edge_found = edge_found;
	g_s5_clearance_edge_observation.edge_pulse_us = edge_pulse_us;
	if (side_near_count == 0U) {
		g_s5_clearance_edge_observation.edge_confidence = 0U;
	} else if (edge_confirmed != 0U) {
		g_s5_clearance_edge_observation.edge_confidence = 2U;
	} else if (edge_found != 0U ||
		 side_max_near_run <= S5_CLEARANCE_MIN_SIDE_NEAR_RUN) {
		g_s5_clearance_edge_observation.edge_confidence = 1U;
	} else {
		g_s5_clearance_edge_observation.edge_confidence = 2U;
	}
	side_obstacle_detected =
		g_s5_clearance_edge_observation.obstacle_detected;
	tm_printf((UB *)"[S5 CLEAR SCAN] side near-points=%u/%u "
		"max-run=%u/%u edge-found=%u edge-pulse=%u us "
		"evidence-confidence=%u obstacle=%s threshold<",
		(UINT)side_near_count,
		(UINT)pulse_count,
		(UINT)side_max_near_run,
		(UINT)pulse_count,
		(UINT)edge_found,
		(UINT)edge_pulse_us,
		(UINT)g_s5_clearance_edge_observation.edge_confidence,
		side_obstacle_detected != 0U
			? (UB *)"PRESENT" : (UB *)"CLEAR");
	print_distance(S5_DETECT_DISTANCE_X10);
	tm_printf((UB *)" cm (minimum near positions=%u)\n",
		(UINT)S5_CLEARANCE_MIN_SIDE_NEAR_RUN);

	servo_error = s5_servo_move_smooth(S5_SERVO_FORWARD_PULSE_US);
	if (servo_error != E_OK) return S5_ULTRASONIC_SERVO_ERROR;
	side_timing_valid = (uint8_t)(
		side_timing_valid != 0U &&
		s5_capture_uptime_ms(&side_end_ms));
	timing_valid = (uint8_t)(
		timing_valid != 0U &&
		s5_capture_uptime_ms(&clearance_end_ms));
	servo_error = s5_publish_obstacle_range(nearest_distance_cm_x10);
	if (servo_error != E_OK) {
		tm_printf((UB *)"[S5 TEL] clearance range publish failed: %d\n",
			(INT)servo_error);
	}
	if (side_obstacle_detected != 0U) {
		g_s5_clearance_side_confirmed = 1U;
	} else if (g_s5_clearance_side_confirmed != 0U) {
		*result = S5_CLEARANCE_RESULT_CLEAR;
	} else {
		*result = S5_CLEARANCE_RESULT_UNOBSERVED;
	}
	if (timing_valid != 0U && forward_timing_valid != 0U &&
		side_timing_valid != 0U) {
		tm_printf((UB *)"[S5 TIMING] clearance forward=%u ms side=%u ms "
			"total=%u ms; side-points=%u valid=%u adaptive=%u "
			"retries=%u failed=%u\n",
			(UINT)s5_elapsed_ms(forward_start_ms, forward_end_ms),
			(UINT)s5_elapsed_ms(side_start_ms, side_end_ms),
			(UINT)s5_elapsed_ms(clearance_start_ms, clearance_end_ms),
			(UINT)pulse_count,
			(UINT)side_valid_count,
			(UINT)side_samples_saved,
			(UINT)side_retry_count,
			(UINT)side_failed_count);
	}
	return S5_ULTRASONIC_OK;
}

static ER s5_request_clearance_scan(
	s5_obstacle_direction_t bypass_direction,
	s5_clearance_scan_result_t *result,
	uint8_t forward_only
)
{
	UINT response_flags = 0U;
	ER error;

	if (result == 0 || (forward_only == 0U &&
		(bypass_direction != S5_DIRECTION_LEFT &&
		 bypass_direction != S5_DIRECTION_RIGHT))) {
		return E_PAR;
	}
	if (s5_stop_events <= 0) return E_OBJ;
	*result = S5_CLEARANCE_RESULT_PRESENT;
	if (forward_only == 0U) {
		g_s5_clearance_bypass_direction = bypass_direction;
	}
	g_s5_forward_only_clearance_request = forward_only;

	error = tk_set_flg(s5_stop_events, S5_CLEARANCE_SCAN_REQUEST);
	if (error != E_OK) return error;
	TMO wait_ms = TMO_FEVR;
#if TM_REST_SERVER && APP_REMOTE_DRIVE_TEST
	if (s5_auto_continue != 0) wait_ms = 10;
	for (unsigned waits = 0U;; ++waits) {
		if (s5_auto_continue != 0 &&
		    (waits >= 3000U || !s5_auto_continue())) return E_RLWAI;
#endif
	error = tk_wai_flg(s5_stop_events,
		S5_CLEARANCE_SCAN_DONE |
		S5_CLEARANCE_SCAN_CLEAR |
		S5_CLEARANCE_SCAN_BLOCKED |
		S5_CLEARANCE_SCAN_FAULT |
		S5_CLEARANCE_SCAN_UNOBSERVED |
		S5_CLEARANCE_SCAN_FORWARD_CLEAR,
		TWF_ORW | TWF_BITCLR,
		&response_flags,
		wait_ms);
#if TM_REST_SERVER && APP_REMOTE_DRIVE_TEST
		if (error != E_TMOUT) break;
	}
#endif
	if (error != E_OK) return error;
	if ((response_flags & S5_CLEARANCE_SCAN_FAULT) != 0U) return E_SYS;
	if ((response_flags & S5_CLEARANCE_SCAN_BLOCKED) != 0U) {
		*result = S5_CLEARANCE_RESULT_FORWARD_BLOCKED;
	} else if ((response_flags & S5_CLEARANCE_SCAN_CLEAR) != 0U) {
		*result = S5_CLEARANCE_RESULT_CLEAR;
	} else if ((response_flags & S5_CLEARANCE_SCAN_UNOBSERVED) != 0U) {
		*result = S5_CLEARANCE_RESULT_UNOBSERVED;
	} else if ((response_flags &
		S5_CLEARANCE_SCAN_FORWARD_CLEAR) != 0U) {
		*result = S5_CLEARANCE_RESULT_FORWARD_CLEAR;
	}
	return E_OK;
}

EXPORT ER s5_scan_obstacle_clearance(
	s5_obstacle_direction_t bypass_direction,
	s5_clearance_scan_result_t *result
)
{
	return s5_request_clearance_scan(bypass_direction, result, 0U);
}

EXPORT ER s5_scan_forward_clearance(s5_clearance_scan_result_t *result)
{
	return s5_request_clearance_scan(
		S5_DIRECTION_NONE, result, 1U);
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

	tm_printf((UB *)"[S5 %u] pre-stop forward p%u (held at same pulse)=",
		scan_number, (UINT)S5_SERVO_FORWARD_PULSE_US);
	print_distance(centre->distance_cm_x10);
	tm_printf((UB *)" cm; post-stop coarse p%u=",
		(UINT)(S5_SERVO_FORWARD_PULSE_US - 200U));
	print_distance(right->distance_cm_x10);
	tm_printf((UB *)" (physical right; approach from higher pulse) p%u=",
		(UINT)(S5_SERVO_FORWARD_PULSE_US + 200U));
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
	uint8_t refined_positions = 0U;
	uint8_t scheduled_refinements = 0U;
	uint8_t coarse_timing_valid;
	uint8_t refinement_timing_valid;
	uint8_t coarse_adaptive_positions = 0U;
	uint32_t dense_start_ms = 0U;
	uint32_t coarse_end_ms = 0U;
	uint32_t refinement_start_ms = 0U;
	uint32_t refinement_end_ms = 0U;
	uint8_t refine_flags[S5_PROFILE_SWEEP_COUNT] = {0};
	uint8_t nearest_index = 0U;
	uint8_t nearest_found = 0U;
	uint16_t pulse_us;
	uint8_t coarse_sample_saved;
	s5_ultrasonic_reading_t reading;
	s5_ultrasonic_status_t status;

	if (samples == 0 || near_counts == 0 || valid_counts == 0) {
		return S5_ULTRASONIC_INVALID;
	}

	incomplete_positions = 0U;
	tm_printf((UB *)"[S5 SCAN] dense sweep: RIGHT-to-LEFT pulse=%u..%u us "
		"positions=%u; coarse=%u max samples (min-valid=%u, adaptive "
		"after 2 agree within ",
		(UINT)S5_SERVO_SCAN_MIN_PULSE_US,
		(UINT)S5_SERVO_SCAN_MAX_PULSE_US,
		(UINT)S5_PROFILE_SWEEP_COUNT,
		(UINT)S5_PROFILE_COARSE_SAMPLE_COUNT,
		(UINT)S5_PROFILE_COARSE_MIN_VALID_SAMPLES);
	print_distance(S5_PROFILE_COARSE_ADAPTIVE_AGREEMENT_CM_X10);
	tm_printf((UB *)" cm across <");
	print_distance(S5_DETECT_DISTANCE_X10);
	tm_printf((UB *)" and <");
	print_distance(S5_RANGE_CLASS_CUTOFF_CM_X10);
	tm_printf((UB *)" cm)\n");
	coarse_timing_valid = s5_capture_uptime_ms(&dense_start_ms);
	for (i = 0U; i < S5_PROFILE_SWEEP_COUNT; i++) {
		pulse_us = (uint16_t)(S5_SERVO_SCAN_MIN_PULSE_US +
			((uint32_t)i *
			 (S5_SERVO_SCAN_MAX_PULSE_US -
			  S5_SERVO_SCAN_MIN_PULSE_US)) /
			 (S5_PROFILE_SWEEP_COUNT - 1U));
		coarse_sample_saved = 0U;
		status = scan_position_filtered(
			pulse_us,
			&reading,
			S5_PROFILE_COARSE_SAMPLE_COUNT,
			S5_PROFILE_COARSE_MIN_VALID_SAMPLES,
			S5_PROFILE_COARSE_SAMPLE_GAP_MS,
			S5_PROFILE_COARSE_SETTLE_DELAY_MS,
			S5_PROFILE_COARSE_ADAPTIVE_AGREEMENT_CM_X10,
			&valid_counts[i],
			&near_counts[i],
			&coarse_sample_saved);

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
			(UINT)S5_PROFILE_COARSE_SAMPLE_COUNT);
		tk_dly_tsk(S5_CONSOLE_DRAIN_DELAY_MS);

		if (status == S5_ULTRASONIC_SERVO_ERROR) {
			tm_printf((UB *)"[S5 TIMING] dense sweep aborted during "
				"coarse pass at position=%u/%u\n",
				(UINT)(i + 1U), (UINT)S5_PROFILE_SWEEP_COUNT);
			return status;
		}
		if (status != S5_ULTRASONIC_OK) {
			incomplete_positions++;
			continue;
		}
		if (coarse_sample_saved != 0U) {
			coarse_adaptive_positions++;
		}
	}
	coarse_timing_valid = (uint8_t)(
		coarse_timing_valid != 0U &&
		s5_capture_uptime_ms(&coarse_end_ms));
	refinement_timing_valid = s5_capture_uptime_ms(&refinement_start_ms);

	/* Refine only the nearest return and the coarse near/far transitions.
	 * The coarse pass still covers every pulse, while the five-ping pass is
	 * reserved for samples that influence the detected edge and turn geometry. */
	for (i = 0U; i < S5_PROFILE_SWEEP_COUNT; i++) {
		if (samples[i].valid != 0U &&
			(nearest_found == 0U ||
			 samples[i].distance_cm_x10 <
			 samples[nearest_index].distance_cm_x10)) {
			nearest_index = i;
			nearest_found = 1U;
		}
	}
	if (nearest_found != 0U) refine_flags[nearest_index] = 1U;
	for (i = 0U; i < S5_PROFILE_SWEEP_COUNT; i++) {
		uint8_t near_here = (uint8_t)(
			valid_counts[i] >= S5_PROFILE_COARSE_MIN_VALID_SAMPLES &&
			(uint16_t)near_counts[i] * 5U >=
				(uint16_t)valid_counts[i] * 4U);
		uint8_t boundary = 0U;

		if (near_here != 0U &&
			(i == 0U ||
			 valid_counts[i - 1U] < S5_PROFILE_COARSE_MIN_VALID_SAMPLES ||
			 (uint16_t)near_counts[i - 1U] * 5U <
				(uint16_t)valid_counts[i - 1U] * 4U)) {
			boundary = 1U;
		}
		if (near_here != 0U &&
			((uint8_t)(i + 1U) >= S5_PROFILE_SWEEP_COUNT ||
			 valid_counts[i + 1U] < S5_PROFILE_COARSE_MIN_VALID_SAMPLES ||
			 (uint16_t)near_counts[i + 1U] * 5U <
				(uint16_t)valid_counts[i + 1U] * 4U)) {
			boundary = 1U;
		}
		if (boundary != 0U) {
			refine_flags[i] = 1U;
			if (i > 0U) refine_flags[i - 1U] = 1U;
			if ((uint8_t)(i + 1U) < S5_PROFILE_SWEEP_COUNT) {
				refine_flags[i + 1U] = 1U;
			}
		}
	}

	for (i = 0U; i < S5_PROFILE_SWEEP_COUNT; i++) {
		if (refine_flags[i] != 0U) scheduled_refinements++;
	}
	tm_printf((UB *)"[S5 SCAN] refinement pass: selected=%u positions; "
		"samples=%u (min-valid=%u)\n",
		(UINT)scheduled_refinements,
		(UINT)S5_SAMPLE_COUNT,
		(UINT)S5_MIN_VALID_SAMPLES);
	for (i = 0U; i < S5_PROFILE_SWEEP_COUNT; i++) {
		if (refine_flags[i] == 0U) continue;
		refined_positions++;
		pulse_us = (uint16_t)(S5_SERVO_SCAN_MIN_PULSE_US +
			((uint32_t)i * (S5_SERVO_SCAN_MAX_PULSE_US -
			 S5_SERVO_SCAN_MIN_PULSE_US)) /
			(S5_PROFILE_SWEEP_COUNT - 1U));
		status = scan_position_filtered(
			pulse_us,
			&reading,
			S5_SAMPLE_COUNT,
			S5_MIN_VALID_SAMPLES,
			S5_SAMPLE_GAP_MS,
			S5_PROFILE_SETTLE_DELAY_MS,
			0U,
			&valid_counts[i],
			&near_counts[i],
			0);
		if (status == S5_ULTRASONIC_SERVO_ERROR) {
			tm_printf((UB *)"[S5 TIMING] dense sweep aborted during "
				"refinement at position=%u/%u\n",
				(UINT)refined_positions, (UINT)S5_PROFILE_SWEEP_COUNT);
			return status;
		}
		if (status != S5_ULTRASONIC_OK) {
			incomplete_positions++;
			continue;
		}
		samples[i].distance_cm_x10 = reading.distance_cm_x10;
		samples[i].valid = reading.valid;
		tm_printf((UB *)"[S5 SCAN REFINE] pulse=%u distance=",
			(UINT)pulse_us);
		print_distance(reading.distance_cm_x10);
		tm_printf((UB *)" cm near=%u/%u valid=%u/%u\n",
			(UINT)near_counts[i], (UINT)valid_counts[i],
			(UINT)valid_counts[i], (UINT)S5_SAMPLE_COUNT);
	}
	refinement_timing_valid = (uint8_t)(
		refinement_timing_valid != 0U &&
		s5_capture_uptime_ms(&refinement_end_ms));
	if (coarse_timing_valid != 0U && refinement_timing_valid != 0U) {
		tm_printf((UB *)"[S5 TIMING] dense sweep coarse=%u ms refine=%u ms "
			"total=%u ms; positions=%u coarse-adaptive=%u refined=%u "
			"incomplete=%u\n",
			(UINT)s5_elapsed_ms(dense_start_ms, coarse_end_ms),
			(UINT)s5_elapsed_ms(refinement_start_ms, refinement_end_ms),
			(UINT)s5_elapsed_ms(dense_start_ms, refinement_end_ms),
			(UINT)S5_PROFILE_SWEEP_COUNT,
			(UINT)coarse_adaptive_positions,
			(UINT)refined_positions,
			(UINT)incomplete_positions);
	}
	if (incomplete_positions != 0U) {
		tm_printf((UB *)"[S5 SCAN] %u pulse positions lacked enough "
			"valid echoes; turn clearance may be unavailable\n",
			(UINT)incomplete_positions);
	}
	return S5_ULTRASONIC_OK;
}

/* Re-measure only the samples that limit a turn at the former 60-degree
 * boundary. This reduces false rejections from coarse ultrasonic readings
 * without weakening the clearance requirement. */
static s5_ultrasonic_status_t rescan_turn_limiting_samples(
	s5_scan_sample_t *samples,
	uint8_t *near_counts,
	uint8_t *valid_counts,
	s5_obstacle_direction_t direction
)
{
	s5_turn_clearance_diagnostic_t diagnostic;
	s5_clearance_rejection_reason_t rejection_reason;
	s5_profile_status_t profile_status;
	s5_ultrasonic_reading_t reading;
	s5_ultrasonic_status_t status;
	uint16_t unused_angle = 0U;
	uint16_t pulse_us;
	uint8_t centre_index;
	uint8_t offset;
	uint8_t index;

	if (samples == 0 || near_counts == 0 || valid_counts == 0 ||
		(direction != S5_DIRECTION_LEFT && direction != S5_DIRECTION_RIGHT)) {
		return S5_ULTRASONIC_INVALID;
	}

	profile_status = s5_profile_turn_angle_for_clearance(
		samples,
		near_counts,
		valid_counts,
		S5_PROFILE_SWEEP_COUNT,
		direction,
		S5_POSITIONING_ROBOT_WIDTH_CM_X10,
		S5_POSITIONING_ROBOT_LENGTH_CM_X10,
		S5_POSITIONING_SIDE_CLEARANCE_MARGIN_CM_X10,
		S5_TURN_SENSOR_FORWARD_OFFSET_CM_X10,
		S5_TURN_RESCAN_LIMIT_DEG_X10,
		&unused_angle,
		&rejection_reason,
		&diagnostic);
	if (profile_status != S5_PROFILE_OK || diagnostic.valid == 0U ||
		rejection_reason != S5_CLEARANCE_REJECTION_NO_TURN_CLEARANCE) {
		return S5_ULTRASONIC_OK;
	}

	centre_index = diagnostic.limiting_sample_index;
	for (offset = 0U; offset < 3U; offset++) {
		if (offset == 0U) {
			if (centre_index == 0U) continue;
			index = (uint8_t)(centre_index - 1U);
		} else if (offset == 1U) {
			index = centre_index;
		} else {
			if ((uint8_t)(centre_index + 1U) >= S5_PROFILE_SWEEP_COUNT) {
				continue;
			}
			index = (uint8_t)(centre_index + 1U);
		}

		pulse_us = (uint16_t)(S5_SERVO_SCAN_MIN_PULSE_US +
			((uint32_t)index * (S5_SERVO_SCAN_MAX_PULSE_US -
			 S5_SERVO_SCAN_MIN_PULSE_US)) /
			(S5_PROFILE_SWEEP_COUNT - 1U));
		status = scan_position_filtered(
			pulse_us,
			&reading,
			S5_TURN_RESCAN_SAMPLE_COUNT,
			S5_TURN_RESCAN_MIN_VALID_SAMPLES,
			S5_SAMPLE_GAP_MS,
			S5_TURN_RESCAN_SETTLE_DELAY_MS,
			0U,
			&valid_counts[index],
			&near_counts[index],
			0);
		if (status == S5_ULTRASONIC_SERVO_ERROR) return status;
		if (status != S5_ULTRASONIC_OK) continue;
		samples[index].distance_cm_x10 = reading.distance_cm_x10;
		samples[index].valid = reading.valid;
		tm_printf((UB *)"[S5 SCAN RESCAN] direction=%s index=%u pulse=%u "
			"distance=",
			direction == S5_DIRECTION_LEFT ? (UB *)"LEFT" : (UB *)"RIGHT",
			(UINT)index,
			(UINT)pulse_us);
		print_distance(reading.distance_cm_x10);
		tm_printf((UB *)" cm near=%u/%u valid=%u/%u\n",
			(UINT)near_counts[index], (UINT)valid_counts[index],
			(UINT)valid_counts[index], (UINT)S5_TURN_RESCAN_SAMPLE_COUNT);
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

	error = s5_publish_obstacle_range(nearest_distance_cm_x10);
	if (error != E_OK) {
		tm_printf((UB *)"[S5 TEL] obstacle range publish failed: %d\n",
			(INT)error);
	}
}

#define S5_TELEMETRY_ENABLED \
	(BENCH_WIFI_ENABLE || (TM_REST_SERVER && APP_REMOTE_DRIVE_TEST))

static ER s5_publish(WIFI_TOPIC topic, INT value)
{
#if S5_TELEMETRY_ENABLED
	return wifi_telemetry_publish(topic, value);
#else
	(void)topic;
	(void)value;
	return E_OK;
#endif
}

/* Live ultrasonic range (scan nearest, clearance checks). The range that
 * triggered the stop is published separately, once, at detection. */
static ER s5_publish_obstacle_range(uint16_t distance_cm_x10)
{
	if (distance_cm_x10 > WIFI_MAX_OBSTACLE_LIVE_CM_X10)
		distance_cm_x10 = WIFI_MAX_OBSTACLE_LIVE_CM_X10;
	return s5_publish(WIFI_TOPIC_OBSTACLE_LIVE_CM_X10,
			  (INT)distance_cm_x10);
}

/* First telemetry for a new obstacle: the range that confirmed it. The
 * width from the previous obstacle is cleared until the sweep measures. */
static void s5_publish_obstacle_detected(uint16_t distance_cm_x10)
{
	if (distance_cm_x10 > WIFI_MAX_OBSTACLE_CM_X10)
		distance_cm_x10 = WIFI_MAX_OBSTACLE_CM_X10;
	if (s5_publish(WIFI_TOPIC_OBSTACLE_CM_X10, (INT)distance_cm_x10) != E_OK ||
	    s5_publish(WIFI_TOPIC_OBSTACLE_WIDTH_CM, 0) != E_OK ||
	    s5_publish(WIFI_TOPIC_OBSTACLE_EDGES, 0) != E_OK) {
		tm_printf((UB *)"[S5 TEL] detection publish failed\n");
	}
}

/* Width from the dense sweep. Index 0 is the lowest servo pulse, which is
 * the car's physical RIGHT, so low-index edge -> WIFI_EDGE_RIGHT. */
static void s5_publish_obstacle_width(
	const s5_scan_sample_t *samples,
	const uint8_t *near_counts,
	const uint8_t *valid_counts)
{
	uint16_t width_cm_x10 = 0U;
	uint8_t index_edges = 0U;
	UINT edges = 0U;
	UINT width_cm;

	if (s5_profile_width_from_sweep(samples, near_counts, valid_counts,
			S5_PROFILE_SWEEP_COUNT, &width_cm_x10,
			&index_edges) != S5_PROFILE_OK) {
		tm_printf((UB *)"[S5 WIDTH] unavailable (invalid sweep geometry)\n");
		return;
	}
	if (index_edges & 1U) edges |= WIFI_EDGE_RIGHT;
	if (index_edges & 2U) edges |= WIFI_EDGE_LEFT;
	width_cm = ((UINT)width_cm_x10 + 5U) / 10U;
	if (width_cm > WIFI_MAX_OBSTACLE_WIDTH_CM)
		width_cm = WIFI_MAX_OBSTACLE_WIDTH_CM;
	tm_printf((UB *)"[S5 WIDTH] %s%u cm; edges left=%u right=%u\n",
		(edges == (WIFI_EDGE_LEFT | WIFI_EDGE_RIGHT)) ? "" : ">= ",
		width_cm, (edges & WIFI_EDGE_LEFT) ? 1U : 0U,
		(edges & WIFI_EDGE_RIGHT) ? 1U : 0U);
	if (s5_publish(WIFI_TOPIC_OBSTACLE_WIDTH_CM, (INT)width_cm) != E_OK ||
	    s5_publish(WIFI_TOPIC_OBSTACLE_EDGES, (INT)edges) != E_OK) {
		tm_printf((UB *)"[S5 TEL] width publish failed\n");
	}
}

EXPORT ER s5_publish_telemetry_status(s5_telemetry_status_t status)
{
	if (status < S5_TELEMETRY_STATUS_IDLE ||
		status > S5_TELEMETRY_STATUS_CLEARANCE_CLEAR) {
		return E_PAR;
	}
	return s5_publish(WIFI_TOPIC_OBSTACLE_STATUS, (INT)status);
}

static void publish_obstacle_status(s5_telemetry_status_t status)
{
	ER error = s5_publish_telemetry_status(status);
	if (error != E_OK) {
		tm_printf((UB *)"[S5 TEL] obstacle status publish failed: %d\n",
			(INT)error);
	}
}

static const char *range_class_name(
	uint8_t near_count,
	uint8_t valid_count
)
{
	if (valid_count == 0U) return "NO_DATA";
	if (valid_count < S5_PROFILE_COARSE_MIN_VALID_SAMPLES) {
		return "INSUFFICIENT";
	}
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
		if (valid_counts[i] >= S5_PROFILE_COARSE_MIN_VALID_SAMPLES &&
			(uint16_t)near_counts[i] * 5U >=
				(uint16_t)valid_counts[i] * 4U) {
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
		tm_printf((UB *)" cm (open-side preference)\n");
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
		"open-side preference=%s\n",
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

	#define PRINT_CLEARANCE_DIAGNOSTIC(diag, label) do { \
		if ((diag).valid != 0U) { \
			tm_printf((UB *)"[S5 CLEARANCE] %s at angle=", \
				(UB *)(label)); \
				print_distance((diag).evaluated_angle_deg_x10); \
			tm_printf((UB *)" deg: minimum cross-track="); \
				print_distance((diag).minimum_cross_track_cm_x10); \
			tm_printf((UB *)" cm; required="); \
				print_distance((diag).required_clearance_cm_x10); \
			tm_printf((UB *)" cm; limiting sample=%u bearing=%d degx10\n", \
				(UINT)(diag).limiting_sample_index, \
				(INT)samples[(diag).limiting_sample_index].angle_deg_x10); \
		} \
	} while (0)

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
		S5_POSITIONING_SIDE_CLEARANCE_MARGIN_CM_X10,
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
		PRINT_CLEARANCE_DIAGNOSTIC(
			clearance_diagnostic, "last evaluated turn");
		if (clearance_reason ==
			S5_CLEARANCE_REJECTION_NEAR_POINT_WITHIN_SWEEP_RADIUS &&
			clearance_diagnostic.geometry_valid != 0U) {
			int32_t margin_cm_x10 =
				(int32_t)clearance_diagnostic.nearest_point_distance_cm_x10 -
				(int32_t)clearance_diagnostic.sweep_radius_cm_x10;
			tm_printf((UB *)"[S5 GEOMETRY] nearest point=");
			print_distance(
				clearance_diagnostic.nearest_point_distance_cm_x10);
			tm_printf((UB *)" cm; sweep radius=");
			print_distance(clearance_diagnostic.sweep_radius_cm_x10);
			tm_printf((UB *)" cm; margin=%s",
				margin_cm_x10 < 0 ? (UB *)"-" : (UB *)"+");
			print_distance((uint16_t)(margin_cm_x10 < 0
				? -margin_cm_x10 : margin_cm_x10));
			tm_printf((UB *)" cm; nearest sample=%u bearing=%d degx10\n",
				(UINT)clearance_diagnostic.nearest_sample_index,
				(INT)samples[clearance_diagnostic.nearest_sample_index].
					angle_deg_x10);
		}
	} else {
		if (clearance_diagnostic.geometry_valid != 0U &&
			clearance_diagnostic.nearest_point_distance_cm_x10 <
			clearance_diagnostic.sweep_radius_cm_x10) {
			tm_printf((UB *)"[S5 GEOMETRY] nearest point inside current "
				"radius; turn-path clearance accepted at angle evaluation\n");
		}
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
				S5_POSITIONING_SIDE_CLEARANCE_MARGIN_CM_X10,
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
	#undef PRINT_CLEARANCE_DIAGNOSTIC

	status = s5_profile_plan_positioning(
		samples,
		near_counts,
		valid_counts,
		S5_PROFILE_SWEEP_COUNT,
		direction,
		S5_POSITIONING_ROBOT_WIDTH_CM_X10,
		S5_POSITIONING_ROBOT_LENGTH_CM_X10,
		S5_POSITIONING_SIDE_CLEARANCE_MARGIN_CM_X10,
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
	static const uint16_t approach_side_pulses[
		S5_APPROACH_SIDE_PROBE_COUNT] = {
		(uint16_t)(S5_SERVO_FORWARD_PULSE_US - 200U),
		(uint16_t)(S5_SERVO_FORWARD_PULSE_US - 100U),
		(uint16_t)(S5_SERVO_FORWARD_PULSE_US - 50U),
		(uint16_t)(S5_SERVO_FORWARD_PULSE_US + 50U),
		(uint16_t)(S5_SERVO_FORWARD_PULSE_US + 100U),
		(uint16_t)(S5_SERVO_FORWARD_PULSE_US + 200U)
	};
	s5_ultrasonic_reading_t left;
	s5_ultrasonic_reading_t centre;
	s5_ultrasonic_reading_t right;
	s5_ultrasonic_reading_t approach_side;
#if S5_OBSTACLE_DENSE_SWEEP_ENABLE > 0U
	s5_scan_sample_t profile_samples[S5_PROFILE_SWEEP_COUNT];
	uint8_t profile_near_counts[S5_PROFILE_SWEEP_COUNT];
	uint8_t profile_valid_counts[S5_PROFILE_SWEEP_COUNT];
#endif
	s5_obstacle_profile_t profile;
	s5_ultrasonic_status_t left_status;
	s5_ultrasonic_status_t centre_status;
	s5_ultrasonic_status_t right_status;
	s5_ultrasonic_status_t approach_side_status;
	uint16_t scan_number;
	uint8_t fault_mask;
	UINT clearance_request;
	UINT clearance_response;
	uint8_t forward_only_clearance;
	uint8_t approach_side_near_samples;
	uint8_t approach_side_valid_samples;
	uint8_t off_axis_obstacle_detected;
	uint8_t approach_side_index;
	uint16_t approach_clearance_cm_x10;
	s5_clearance_scan_result_t clearance_result;
	s5_ultrasonic_status_t clearance_status;
	ER clearance_error;
#if S5_OBSTACLE_DENSE_SWEEP_ENABLE > 0U
	s5_ultrasonic_status_t sweep_status;
	s5_obstacle_direction_t preferred_direction;
	s5_obstacle_direction_t turn_direction;
	s5_obstacle_direction_t selected_edge_direction;
	s5_positioning_plan_t left_edge_plan;
	s5_positioning_plan_t right_edge_plan;
	uint8_t preference_valid;
	uint8_t scan_preference_defaulted;
	uint8_t left_edge_plan_valid;
	uint8_t right_edge_plan_valid;
	s5_profile_status_t direction_status;
	s5_profile_status_t edge_selection_status;
	UINT direction_result_flags;
	ER direction_result_error;
#endif

	(void)stacd;
	(void)exinf;
	scan_number = 0U;
	g_s5_latest_forward_distance_cm_x10 = 0U;
	g_s5_latest_forward_distance_valid = 0U;

	tm_printf((UB *)"[S5] scan task ready; TRIG=GP6 ECHO=GP7 SERVO=GP15\n");

#if TM_REST_SERVER && APP_REMOTE_DRIVE_TEST
	if (s5_servo_move_smooth(S5_SERVO_FORWARD_PULSE_US) != E_OK) {
		if (!s5_auto_cancelled)
			(void)s5_latch_stop_request(S5_STOP_REQUEST_SENSOR_FAULT);
		return;
	}
	(void)tk_dly_tsk(300);
#endif

	while (!s5_auto_cancelled) {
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
			S5_SERVO_FORWARD_PULSE_US,
			&centre,
			S5_FORWARD_SAMPLE_COUNT,
			S5_FORWARD_MIN_VALID_SAMPLES,
			S5_FORWARD_SAMPLE_GAP_MS,
			0U,
			0U,
			0,
			0,
			0);
		if (centre_status != S5_ULTRASONIC_OK) {
			fault_mask |= fault_bit_for_status(centre_status);
			goto scan_fault;
		}
#if !(TM_REST_SERVER && APP_REMOTE_DRIVE_TEST)
		g_s5_latest_forward_distance_cm_x10 = centre.distance_cm_x10;
		g_s5_latest_forward_distance_valid = 1U;
#endif
		off_axis_obstacle_detected = 0U;
		approach_clearance_cm_x10 = centre.distance_cm_x10;

		if (centre.distance_cm_x10 >= S5_DETECT_DISTANCE_X10) {
			for (approach_side_index = 0U;
			     approach_side_index < S5_APPROACH_SIDE_PROBE_COUNT;
			     approach_side_index++) {
				approach_side_status = scan_position_filtered(
					approach_side_pulses[approach_side_index],
					&approach_side,
					S5_FORWARD_SAMPLE_COUNT,
					S5_FORWARD_MIN_VALID_SAMPLES,
					S5_FORWARD_SAMPLE_GAP_MS,
					0U,
					0U,
					&approach_side_valid_samples,
					&approach_side_near_samples,
					0);
				if (approach_side_status ==
				    S5_ULTRASONIC_SERVO_ERROR) {
					fault_mask |= fault_bit_for_status(
						approach_side_status);
					goto scan_fault;
				}
				if (approach_side_status != S5_ULTRASONIC_OK) {
					tm_printf((UB *)"[S5 APPROACH] flank probe p%u "
						"unavailable: %s; retaining forward monitor\n",
						(UINT)approach_side_pulses[
							approach_side_index],
						(UB *)status_name(
							approach_side_status));
					continue;
				}
				if (approach_side.distance_cm_x10 <
				    approach_clearance_cm_x10) {
					approach_clearance_cm_x10 =
						approach_side.distance_cm_x10;
				}
				if (approach_side_near_samples >=
				    S5_APPROACH_SIDE_MIN_NEAR_SAMPLES) {
					off_axis_obstacle_detected = 1U;
					tm_printf((UB *)"[S5 APPROACH] off-axis "
						"proximity p%u distance=",
						(UINT)approach_side_pulses[
							approach_side_index]);
					print_distance(
						approach_side.distance_cm_x10);
					tm_printf((UB *)" cm near=%u/%u; requesting stop\n",
						(UINT)approach_side_near_samples,
						(UINT)approach_side_valid_samples);
					break;
				}
			}
		}
		g_s5_latest_forward_distance_cm_x10 =
			approach_clearance_cm_x10;

		if (centre.distance_cm_x10 >= S5_DETECT_DISTANCE_X10 &&
		    off_axis_obstacle_detected == 0U) {
#if TM_REST_SERVER && APP_REMOTE_DRIVE_TEST
			uint32_t now;
			if (!s5_capture_uptime_ms(&now)) goto scan_fault;
			s5_auto_forward_timestamp = now;
			g_s5_latest_forward_distance_valid = 1U;
#endif
			tk_dly_tsk(S5_SCAN_PAUSE_MS);
			continue;
		}

		/* First telemetry for this obstacle, before the stop handshake. */
		s5_publish_obstacle_detected(approach_clearance_cm_x10);
		{
			ER stop_error = s5_request_obstacle_stop_and_wait(
				off_axis_obstacle_detected != 0U
					? "off-axis" : "forward");
			if (stop_error != E_OK) {
				tm_printf((UB *)"[S5] CRITICAL: obstacle stop handshake failed: %d\n",
					  (INT)stop_error);
				goto scan_fault;
			}
		}

		/* Plan with side readings only after the motor owner confirms stop. */
		right_status = scan_position_filtered(
			(uint16_t)(S5_SERVO_FORWARD_PULSE_US - 200U),
			&right,
			S5_SAMPLE_COUNT,
			S5_MIN_VALID_SAMPLES,
			S5_SAMPLE_GAP_MS,
			300U,
			0U,
			0,
			0,
			0);
		if (right_status != S5_ULTRASONIC_OK) {
			fault_mask |= fault_bit_for_status(right_status);
			goto scan_fault;
		}
		left_status = scan_position_filtered(
			(uint16_t)(S5_SERVO_FORWARD_PULSE_US + 200U),
			&left,
			S5_SAMPLE_COUNT,
			S5_MIN_VALID_SAMPLES,
			S5_SAMPLE_GAP_MS,
			300U,
			0U,
			0,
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
		if (off_axis_obstacle_detected != 0U &&
		    profile.obstacle_detected == 0U) {
			/* The flank confirmation is a scan request even when the
			 * original coarse left/centre/right points missed the object. */
			profile.obstacle_detected = 1U;
			tm_printf((UB *)"[S5 APPROACH] confirmed flank proximity "
				"was not in coarse profile; running dense sweep\n");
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
			s5_publish_obstacle_width(profile_samples,
				profile_near_counts, profile_valid_counts);
			preferred_direction = print_scan_direction_preference(
				profile_near_counts,
				profile_valid_counts,
				left.distance_cm_x10,
				right.distance_cm_x10,
				&preference_valid);
			turn_direction = S5_DIRECTION_NONE;
			scan_preference_defaulted = 0U;
			if (preference_valid != 0U) {
				direction_status = s5_profile_select_turn_direction(
					preferred_direction,
					&turn_direction,
					&scan_preference_defaulted);
				if (direction_status != S5_PROFILE_OK) {
					tm_printf((UB *)"[S5 TURN] direction selection "
						"failed (error=%u); turn prohibited\n",
						(UINT)direction_status);
				} else {
					tm_printf((UB *)"[S5 TURN] open-side FAR-run "
						"preference=%s; edge plans remain safety gates\n",
						preferred_direction == S5_DIRECTION_LEFT
							? (UB *)"LEFT" :
						preferred_direction == S5_DIRECTION_RIGHT
							? (UB *)"RIGHT" : (UB *)"NONE");
				}
			}
			g_s5_clearance_dense_obstacle_seen = 0U;
			g_s5_clearance_side_confirmed = 0U;
			left_edge_plan_valid = 0U;
			right_edge_plan_valid = 0U;
			selected_edge_direction = S5_DIRECTION_NONE;
			if (preference_valid != 0U &&
				direction_status == S5_PROFILE_OK) {
				/* Both plans use measured obstacle edges and clearance
				 * geometry; the open-side preference only ranks valid plans. */
				sweep_status = rescan_turn_limiting_samples(
					profile_samples,
					profile_near_counts,
					profile_valid_counts,
					S5_DIRECTION_LEFT);
				if (sweep_status == S5_ULTRASONIC_SERVO_ERROR) {
					fault_mask |= (uint8_t)(S5_FAULT_SWEEP |
						fault_bit_for_status(sweep_status));
					goto scan_fault;
				}
				print_positioning_plan(
					profile_samples,
					profile_near_counts,
					profile_valid_counts,
					S5_DIRECTION_LEFT);
				left_edge_plan = g_s5_positioning_plan;
				left_edge_plan_valid =
					g_s5_turn_candidate_valid != 0U &&
					g_s5_positioning_plan.valid != 0U;

				sweep_status = rescan_turn_limiting_samples(
					profile_samples,
					profile_near_counts,
					profile_valid_counts,
					S5_DIRECTION_RIGHT);
				if (sweep_status == S5_ULTRASONIC_SERVO_ERROR) {
					fault_mask |= (uint8_t)(S5_FAULT_SWEEP |
						fault_bit_for_status(sweep_status));
					goto scan_fault;
				}
				print_positioning_plan(
					profile_samples,
					profile_near_counts,
					profile_valid_counts,
					S5_DIRECTION_RIGHT);
				right_edge_plan = g_s5_positioning_plan;
				right_edge_plan_valid =
					g_s5_turn_candidate_valid != 0U &&
					g_s5_positioning_plan.valid != 0U;

				edge_selection_status =
					s5_profile_select_positioning_direction(
						&left_edge_plan, &right_edge_plan,
						preferred_direction,
						&selected_edge_direction);
				if (edge_selection_status != S5_PROFILE_OK) {
					tm_printf((UB *)"[S5 EDGE SELECT] invalid candidate "
						"plans (error=%u); turn prohibited\n",
						(UINT)edge_selection_status);
					g_s5_turn_candidate_valid = 0U;
					g_s5_positioning_plan.valid = 0U;
					turn_direction = S5_DIRECTION_NONE;
				} else if (selected_edge_direction ==
					   S5_DIRECTION_LEFT) {
					g_s5_positioning_plan = left_edge_plan;
					g_s5_turn_direction = S5_DIRECTION_LEFT;
					g_s5_turn_angle_deg_x10 =
						left_edge_plan.turn_angle_deg_x10;
					g_s5_turn_candidate_valid =
						left_edge_plan_valid;
					turn_direction = S5_DIRECTION_LEFT;
				} else if (selected_edge_direction ==
					   S5_DIRECTION_RIGHT) {
					g_s5_positioning_plan = right_edge_plan;
					g_s5_turn_direction = S5_DIRECTION_RIGHT;
					g_s5_turn_angle_deg_x10 =
						right_edge_plan.turn_angle_deg_x10;
					g_s5_turn_candidate_valid =
						right_edge_plan_valid;
					turn_direction = S5_DIRECTION_RIGHT;
				} else {
					g_s5_turn_candidate_valid = 0U;
					g_s5_positioning_plan.valid = 0U;
					turn_direction = S5_DIRECTION_NONE;
				}

				tm_printf((UB *)"[S5 ROUTE SELECT] LEFT offset=%u.%u "
					"advance=%u.%u valid=%u; RIGHT offset=%u.%u "
					"advance=%u.%u valid=%u; selected=%s "
					"(open-side FAR-run preference=%s)\n",
					(UINT)(left_edge_plan.lateral_offset_cm_x10 / 10U),
					(UINT)(left_edge_plan.lateral_offset_cm_x10 % 10U),
					(UINT)(left_edge_plan.advance_distance_cm_x10 / 10U),
					(UINT)(left_edge_plan.advance_distance_cm_x10 % 10U),
					(UINT)left_edge_plan_valid,
					(UINT)(right_edge_plan.lateral_offset_cm_x10 / 10U),
					(UINT)(right_edge_plan.lateral_offset_cm_x10 % 10U),
					(UINT)(right_edge_plan.advance_distance_cm_x10 / 10U),
					(UINT)(right_edge_plan.advance_distance_cm_x10 % 10U),
					(UINT)right_edge_plan_valid,
					turn_direction == S5_DIRECTION_LEFT
						? (UB *)"LEFT" :
					turn_direction == S5_DIRECTION_RIGHT
						? (UB *)"RIGHT" : (UB *)"NONE",
					preferred_direction == S5_DIRECTION_LEFT
						? (UB *)"LEFT" :
					preferred_direction == S5_DIRECTION_RIGHT
						? (UB *)"RIGHT" : (UB *)"NONE; tie policy=RIGHT");

				if (turn_direction == S5_DIRECTION_LEFT ||
					turn_direction == S5_DIRECTION_RIGHT) {
					g_s5_clearance_dense_obstacle_seen =
						dense_scan_obstacle_side_seen(
							profile_near_counts,
							profile_valid_counts,
							turn_direction);
					g_s5_clearance_side_confirmed = 0U;
					publish_obstacle_status(
						S5_TELEMETRY_STATUS_STOPPED);
					tm_printf((UB *)"[S5 CLEARANCE] initial "
						"obstacle-side evidence=%s; clearance-side "
						"confirmation required\n",
						g_s5_clearance_dense_obstacle_seen != 0U
							? (UB *)"YES" : (UB *)"NO");
				}
				if (turn_direction == S5_DIRECTION_NONE) {
					tm_printf((UB *)"[S5 EDGE SELECT] neither measured "
						"edge plan is valid; no bypass motion\n");
				}
			} else {
				g_s5_turn_candidate_valid = 0U;
				g_s5_positioning_plan.valid = 0U;
				turn_direction = S5_DIRECTION_NONE;
			}
#endif
		}
		print_profile(scan_number, &left, &centre, &right, &profile);
		tm_printf((UB *)"\n");

		{
			ER centre_error = s5_servo_move_smooth(
				S5_SERVO_FORWARD_PULSE_US);
			if (centre_error != E_OK) {
				tm_printf((UB *)"[S5] CRITICAL: cannot centre servo: "
					"%d; turn prohibited\n", (INT)centre_error);
				(void)s5_latch_stop_request(
					S5_STOP_REQUEST_SENSOR_FAULT);
				while (!s5_auto_cancelled) tk_dly_tsk(S5_AUTO_CANCEL ? 20 : 1000);
				return;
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
			if (scan_preference_defaulted != 0U) {
				direction_result_flags |=
					S5_DIRECTION_NO_SCAN_PREFERENCE;
			}
			direction_result_error = tk_set_flg(
				s5_stop_events, direction_result_flags);
			if (direction_result_error != E_OK) {
				tm_printf((UB *)"[S5] CRITICAL: direction result "
					"publish failed: %d; turn prohibited\n",
					(INT)direction_result_error);
				(void)s5_latch_stop_request(
					S5_STOP_REQUEST_SENSOR_FAULT);
				while (!s5_auto_cancelled) tk_dly_tsk(S5_AUTO_CANCEL ? 20 : 1000);
				return;
			}
#endif
			tm_printf((UB *)"[S5] stopped profile captured; awaiting "
				"bounded clearance-scan requests\n");
			while (1) {
				clearance_request = 0U;
				clearance_error = tk_wai_flg(
					s5_stop_events,
					S5_CLEARANCE_SCAN_REQUEST | S5_AUTO_CANCEL,
					TWF_ORW | TWF_BITCLR,
					&clearance_request,
					TMO_FEVR);
				if (s5_auto_cancelled) return;
				if (clearance_error != E_OK) {
					tm_printf((UB *)"[S5] clearance request wait "
						"failed: %d; scans stopped\n",
						(INT)clearance_error);
					(void)s5_latch_stop_request(
						S5_STOP_REQUEST_SENSOR_FAULT);
					while (!s5_auto_cancelled) tk_dly_tsk(S5_AUTO_CANCEL ? 20 : 1000);
					return;
				}

				forward_only_clearance =
					g_s5_forward_only_clearance_request;
				g_s5_forward_only_clearance_request = 0U;
				clearance_result = S5_CLEARANCE_RESULT_PRESENT;
				clearance_status = scan_obstacle_clearance(
					g_s5_clearance_bypass_direction,
					&clearance_result,
					forward_only_clearance);
				if (s5_auto_cancelled) return;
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
					publish_obstacle_status(
						S5_TELEMETRY_STATUS_CLEARANCE_CLEAR);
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
					publish_obstacle_status(
						S5_TELEMETRY_STATUS_SIDE_UNOBSERVED);
					clearance_response |=
						S5_CLEARANCE_SCAN_UNOBSERVED;
					tm_printf((UB *)"[S5 CLEARANCE] obstacle side "
						"not positively observed; forward path clear; "
						"bounded verification required\n");
				} else if (clearance_result ==
					S5_CLEARANCE_RESULT_FORWARD_CLEAR) {
					clearance_response |=
						S5_CLEARANCE_SCAN_FORWARD_CLEAR;
					tm_printf((UB *)"[S5 CLEARANCE] forward path clear "
						"after vehicle-length verification\n");
				} else {
					publish_obstacle_status(
						S5_TELEMETRY_STATUS_SIDE_PRESENT);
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
					while (!s5_auto_cancelled) tk_dly_tsk(S5_AUTO_CANCEL ? 20 : 1000);
					return;
				}
			}
		}
		tk_dly_tsk(S5_SCAN_PAUSE_MS);
		continue;

scan_fault:
		if (s5_auto_cancelled) return;
		g_s5_latest_forward_distance_valid = 0U;
		/* Never continue scanning or publish a bypass from partial data. */
		{
			ER stop_error = s5_latch_stop_request(
				S5_STOP_REQUEST_SENSOR_FAULT);
			if (stop_error != E_OK) {
				tm_printf((UB *)"[S5] CRITICAL: sensor-fault stop request failed: %d\n",
					  (INT)stop_error);
			}
		}
		s5_servo_move_smooth(S5_SERVO_FORWARD_PULSE_US);
		tm_printf((UB *)"[S5 %u] FAULT mask=0x%02x; p%u=%s "
			  "p%u=%s p%u=%s; scanning stopped\n",
			  scan_number,
			  (UINT)fault_mask,
			  (UINT)(S5_SERVO_FORWARD_PULSE_US - 200U),
			  (UB *)status_name(right_status),
			  (UINT)S5_SERVO_FORWARD_PULSE_US,
			  (UB *)status_name(centre_status),
			  (UINT)(S5_SERVO_FORWARD_PULSE_US + 200U),
			  (UB *)status_name(left_status));
		while (!s5_auto_cancelled) tk_dly_tsk(S5_AUTO_CANCEL ? 20 : 1000);
		return;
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
		"[SERVO CAL] Test endpoints with motors disabled; stop on any "
		"binding or strain. Set chassis forward to 0 degrees; measure "
		"the "
		"ultrasonic transducer axis relative to that line.\n"
		"[SERVO CAL] One increasing sweep begins in %u seconds; record "
		"one bearing at each pulse from 900 to 2200 us.\n",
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

	for (pulse_us = S5_SERVO_CALIBRATION_MIN_PULSE_US;
	     pulse_us <= S5_SERVO_CALIBRATION_MAX_PULSE_US;
	     pulse_us = (uint16_t)(pulse_us + 50U)) {
		error = s5_servo_calibration_visit(
			pulse_us,
			pulse_us == S5_SERVO_CALIBRATION_MIN_PULSE_US
				? "decreasing" : "increasing");
		if (error != E_OK) return error;
	}
	error = s5_servo_move_smooth(S5_SERVO_FORWARD_PULSE_US);
	if (error != E_OK) {
		tm_printf((UB *)"[SERVO CAL] failed to return to centre: %d\n",
			(INT)error);
		return error;
	}
	tm_printf((UB *)"[SERVO CAL] sweep complete; servo returned to "
		"forward reference %u us\n",
		(UINT)S5_SERVO_FORWARD_PULSE_US);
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
	if (error == E_OK) {
		g_s5_servo_state.current_pulse_us = S5_SERVO_FORWARD_PULSE_US;
	}
	return error;
}

EXPORT ER subsystem5_start(void)
{
	ID tid;

	tid = app_start_task(subsystem5_task, S5_PRI_MAIN, 0U, "s5_ultrasonic");
	return (tid < E_OK) ? tid : E_OK;
}


#if TM_REST_SERVER && APP_REMOTE_DRIVE_TEST
/* Tasks on RP2040 enter with LR=0 (see kernel ARMv6-M cpu_task.h).
 * A normal C return from subsystem5_task() therefore faults the core.
 * AUTO cancellation has legitimate return paths; translate them into a
 * T-Kernel dormant task so s5_auto_cancel() can reap it with tk_del_tsk().
 * Do not alter the existing scanning/ultrasonic algorithm. */
static void s5_auto_task_entry(INT stacd, void *exinf)
{
    subsystem5_task(stacd, exinf);
    tk_ext_tsk();
}

/* Only the motor owner calls these. Reap the old scanner before clearing
 * its event bits, so a late result cannot enter a new AUTO session. */
EXPORT ER s5_auto_cancel(void)
{
	T_RTSK state;
	ER error;

	if (s5_auto_tid <= 0) return E_OK;
	s5_auto_cancelled = true;
	error = tk_set_flg(s5_stop_events, S5_AUTO_CANCEL);
	if (error != E_OK) return error;
	error = tk_ref_tsk(s5_auto_tid, &state);
	if (error != E_OK) return error;
	if (state.tskstat != TTS_DMT) return E_BUSY;
	error = tk_del_tsk(s5_auto_tid);
	if (error != E_OK) return error;
	s5_auto_tid = 0;
	s5_auto_continue = 0;
	return E_OK;
}

EXPORT ER s5_auto_start(bool (*continue_motion)(void))
{
	ER error;

	if (s5_auto_tid > 0) return E_BUSY;
	if (s5_stop_events <= 0) {
		error = subsystem5_init();
		if (error != E_OK) {
			if (s5_stop_events > 0) (void)tk_del_flg(s5_stop_events);
			s5_stop_events = 0;
			return error;
		}
	}
	error = tk_clr_flg(s5_stop_events, 0U);
	if (error != E_OK) return error;
	g_s5_latest_forward_distance_valid = 0U;
	s5_auto_cancelled = false;
	s5_auto_continue = continue_motion;
	s5_auto_tid = app_start_task(s5_auto_task_entry, S5_PRI_MAIN, 0U,
	                            "s5_auto");
	return s5_auto_tid < E_OK ? s5_auto_tid : E_OK;
}
#endif
