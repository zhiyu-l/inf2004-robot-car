/* Buddy 5 task: scan left, centre, and right, then publish a packed profile. */
#include "subsystem5.h"
#include "drv_servo.h"
#include "drv_ultrasonic.h"
#include "obstacle_scan.h"
#include "../subsystem1/subsystem1.h"

#define S5_SAMPLE_COUNT       (5U)
#define S5_MIN_VALID_SAMPLES  (3U)
#define S5_SAMPLE_GAP_MS      (70U)
#define S5_FORWARD_SAMPLE_COUNT (3U)
#define S5_FORWARD_MIN_VALID_SAMPLES (2U)
#define S5_FORWARD_SAMPLE_GAP_MS (30U)
#define S5_PROFILE_SWEEP_COUNT (53U)
#define S5_EDGE_DIAGNOSTIC_RISE_CM_X10 (100U)
#define S5_RANGE_CLASS_CUTOFF_CM_X10 (350U)
#define S5_CONSOLE_DRAIN_DELAY_MS (10U)
#define S5_SERVO_MOVE_STEP_US (25U)
#define S5_SERVO_MOVE_DELAY_MS (20U)
#define S5_PROFILE_SETTLE_DELAY_MS (300U)
#define S5_SCAN_PAUSE_MS       (250U)
#define S5_SERVO_SCAN_MIN_PULSE_US (1050U)
#define S5_SERVO_SCAN_MAX_PULSE_US (1950U)
/* Accumulate Buddy 5 fault causes in one five-bit mask for scan reporting. */
#define S5_FAULT_NO_ECHO       (1U << 0)
#define S5_FAULT_INVALID_RANGE (1U << 1)
#define S5_FAULT_SERVO         (1U << 2)
#define S5_FAULT_SWEEP         (1U << 3)

EXPORT ID s5_stop_events;

static struct
{
	uint16_t current_pulse_us : 11;
} g_s5_servo_state = {1500U};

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
	uint16_t settle_delay_ms,
	uint16_t *minimum_distance_cm_x10,
	uint16_t *maximum_distance_cm_x10,
	uint8_t *valid_sample_count,
	uint8_t *near_sample_count,
	uint16_t *raw_distances_cm_x10,
	uint8_t *raw_statuses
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
	if (minimum_distance_cm_x10 != 0) *minimum_distance_cm_x10 = 0U;
	if (maximum_distance_cm_x10 != 0) *maximum_distance_cm_x10 = 0U;
	if (valid_sample_count != 0) *valid_sample_count = 0U;
	if (near_sample_count != 0) *near_sample_count = 0U;
	if (required_samples == 0U ||
		required_samples > S5_SAMPLE_COUNT ||
		min_valid_samples == 0U ||
		min_valid_samples > required_samples) {
		return S5_ULTRASONIC_INVALID;
	}
	if (raw_distances_cm_x10 != 0 && raw_statuses != 0) {
		for (i = 0U; i < required_samples; i++) {
			raw_distances_cm_x10[i] = 0U;
			raw_statuses[i] = S5_ULTRASONIC_INVALID;
		}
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
		if (raw_distances_cm_x10 != 0 && raw_statuses != 0) {
			raw_statuses[i] = status;
		}
		if (status == S5_ULTRASONIC_OK && sample.valid != 0U) {
			if (raw_distances_cm_x10 != 0 && raw_statuses != 0) {
				raw_distances_cm_x10[i] =
					sample.distance_cm_x10;
			}
			samples[sample_count].distance_cm_x10 = sample.distance_cm_x10;
			if (sample.distance_cm_x10 < S5_RANGE_CLASS_CUTOFF_CM_X10) {
				near_count++;
			}
			sample_count++;
		} else if (status == S5_ULTRASONIC_OK &&
			raw_distances_cm_x10 != 0 && raw_statuses != 0) {
			raw_statuses[i] = S5_ULTRASONIC_INVALID;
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
	if (minimum_distance_cm_x10 != 0) {
		*minimum_distance_cm_x10 = samples[0].distance_cm_x10;
	}
	if (maximum_distance_cm_x10 != 0) {
		*maximum_distance_cm_x10 =
			samples[sample_count - 1U].distance_cm_x10;
	}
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

	tm_printf((UB *)"[S5 %u] pre-stop forward p1500 (held at same pulse)=",
		scan_number);
	print_distance(centre->distance_cm_x10);
	tm_printf((UB *)" cm; post-stop coarse p1300=");
	print_distance(left->distance_cm_x10);
	tm_printf((UB *)" (approach from higher pulse) p1700=");
	print_distance(right->distance_cm_x10);
	tm_printf((UB *)" (approach from lower pulse) cm; "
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
	uint16_t pulse_us;
	s5_ultrasonic_reading_t reading;
	s5_ultrasonic_status_t status;
	uint16_t minimum_distance_cm_x10;
	uint16_t maximum_distance_cm_x10;

	if (samples == 0 || near_counts == 0 || valid_counts == 0) {
		return S5_ULTRASONIC_INVALID;
	}

	tm_printf((UB *)"[S5 MAP] post-stop dense scan; "
		"direction=increasing pulse "
		"start=%u end=%u; distance=median of %u pings; "
		"first approach from higher pulse, then from lower pulse\n",
		(UINT)S5_SERVO_SCAN_MIN_PULSE_US,
		(UINT)S5_SERVO_SCAN_MAX_PULSE_US,
		(UINT)S5_SAMPLE_COUNT);
	for (i = 0U; i < S5_PROFILE_SWEEP_COUNT; i++) {
		uint16_t from_pulse_us = g_s5_servo_state.current_pulse_us;
		uint16_t raw_distances_cm_x10[S5_SAMPLE_COUNT];
		uint8_t raw_statuses[S5_SAMPLE_COUNT];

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
			&minimum_distance_cm_x10,
			&maximum_distance_cm_x10,
			&valid_counts[i],
			&near_counts[i],
			raw_distances_cm_x10,
			raw_statuses);

		tm_printf((UB *)"[S5 RAW] target=%u from=%u pulse-change=%s "
			"settle=%u ms result=%s servo-feedback=unavailable "
			"echoes_cm=[",
			(UINT)pulse_us,
			(UINT)from_pulse_us,
			pulse_us > from_pulse_us ? (UB *)"UP" :
			pulse_us < from_pulse_us ? (UB *)"DOWN" :
			(UB *)"HOLD",
			(UINT)S5_PROFILE_SETTLE_DELAY_MS,
			(UB *)status_name(status));
		{
			uint8_t ping_index;
			for (ping_index = 0U;
				ping_index < S5_SAMPLE_COUNT;
				ping_index++) {
				if (ping_index != 0U) {
					tm_printf((UB *)",");
				}
				if (raw_statuses[ping_index] ==
					S5_ULTRASONIC_OK) {
					print_distance(
						raw_distances_cm_x10[ping_index]);
				} else {
					tm_printf((UB *)"%s",
						(UB *)status_name(
							raw_statuses[ping_index]));
				}
			}
		}
		tm_printf((UB *)"]\n");
		tk_dly_tsk(S5_CONSOLE_DRAIN_DELAY_MS);
		if (status != S5_ULTRASONIC_OK) return status;

		samples[i].angle_deg_x10 = 0;
		samples[i].distance_cm_x10 = reading.distance_cm_x10;
		samples[i].valid = reading.valid;
		samples[i].min_distance_cm_x10 = minimum_distance_cm_x10;
		samples[i].max_distance_cm_x10 = maximum_distance_cm_x10;
	}
	return S5_ULTRASONIC_OK;
}

static void publish_nearest_scan_obstacle(
	const s5_scan_sample_t *samples
)
{
	uint16_t nearest_distance_cm_x10 = 0U;
	uint8_t nearest_index = 0U;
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
			nearest_index = i;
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
		return;
	}

	tm_printf((UB *)"[S5 TEL] nearest scan range=");
	print_distance(nearest_distance_cm_x10);
	tm_printf((UB *)" cm at pulse=%u; telemetry accepted\n",
		(UINT)(S5_SERVO_SCAN_MIN_PULSE_US +
			((uint32_t)nearest_index *
			 (S5_SERVO_SCAN_MAX_PULSE_US -
			  S5_SERVO_SCAN_MIN_PULSE_US)) /
			 (S5_PROFILE_SWEEP_COUNT - 1U)));
}

static void print_profile_samples(
	const s5_scan_sample_t *samples,
	const uint8_t *near_counts,
	const uint8_t *valid_counts
)
{
	uint8_t i;
	uint16_t pulse_us;

	for (i = 0U; i < S5_PROFILE_SWEEP_COUNT; i++) {
		pulse_us = (uint16_t)(S5_SERVO_SCAN_MIN_PULSE_US +
			((uint32_t)i *
			 (S5_SERVO_SCAN_MAX_PULSE_US -
			  S5_SERVO_SCAN_MIN_PULSE_US)) /
			 (S5_PROFILE_SWEEP_COUNT - 1U));
		tm_printf((UB *)"[S5 MAP] pulse=%u distance=",
			(UINT)pulse_us);
		print_distance(samples[i].distance_cm_x10);
		tm_printf((UB *)" cm min=");
		print_distance(samples[i].min_distance_cm_x10);
		tm_printf((UB *)" max=");
		print_distance(samples[i].max_distance_cm_x10);
		tm_printf((UB *)" cm near(<%u.%u)=%u/%u class=%s valid=%s\n",
			(UINT)(S5_RANGE_CLASS_CUTOFF_CM_X10 / 10U),
			(UINT)(S5_RANGE_CLASS_CUTOFF_CM_X10 % 10U),
			(UINT)near_counts[i],
			(UINT)valid_counts[i],
			range_class_name(
				near_counts[i], valid_counts[i]),
			samples[i].valid != 0U ? (UB *)"YES" : (UB *)"NO");
		tk_dly_tsk(S5_CONSOLE_DRAIN_DELAY_MS);
	}
}

static const char *range_class_name(
	uint8_t near_count,
	uint8_t valid_count
)
{
	if (valid_count == 0U) return "NO_DATA";
	if ((uint16_t)near_count * 5U >= (uint16_t)valid_count * 4U) {
		return "NEAR";
	}
	if ((uint16_t)near_count * 5U <= valid_count) {
		return "FAR";
	}
	return "MIXED";
}

static uint16_t profile_pulse_at_index(uint8_t index)
{
	return (uint16_t)(S5_SERVO_SCAN_MIN_PULSE_US +
		((uint32_t)index *
		 (S5_SERVO_SCAN_MAX_PULSE_US -
		  S5_SERVO_SCAN_MIN_PULSE_US)) /
		 (S5_PROFILE_SWEEP_COUNT - 1U));
}

static void print_range_regions(
	const uint8_t *near_counts,
	const uint8_t *valid_counts
)
{
	uint8_t start;
	uint8_t end;
	const char *class_name;

	tm_printf((UB *)"[S5 REGION] cutoff=%u.%u cm; "
		"NEAR/FAR require at least 80%% agreement; "
		"MIXED otherwise\n",
		(UINT)(S5_RANGE_CLASS_CUTOFF_CM_X10 / 10U),
		(UINT)(S5_RANGE_CLASS_CUTOFF_CM_X10 % 10U));
	start = 0U;
	while (start < S5_PROFILE_SWEEP_COUNT) {
		class_name = range_class_name(
			near_counts[start], valid_counts[start]);
		end = start;
		while ((uint8_t)(end + 1U) < S5_PROFILE_SWEEP_COUNT &&
			range_class_name(
				near_counts[end + 1U],
				valid_counts[end + 1U]) == class_name) {
			end++;
		}
		tm_printf((UB *)"[S5 REGION] pulse=%u..%u class=%s\n",
			(UINT)profile_pulse_at_index(start),
			(UINT)profile_pulse_at_index(end),
			(UB *)class_name);
		tk_dly_tsk(S5_CONSOLE_DRAIN_DELAY_MS);
		start = (uint8_t)(end + 1U);
	}
}

static void print_scan_direction_preference(
	const uint8_t *near_counts,
	const uint8_t *valid_counts
)
{
	s5_scan_direction_diagnostic_t diagnostic;
	s5_profile_status_t status;
	const char *preference;

	status = s5_profile_prefer_scan_direction(
		near_counts,
		valid_counts,
		S5_PROFILE_SWEEP_COUNT,
		&diagnostic);
	if (status != S5_PROFILE_OK) {
		tm_printf((UB *)"[S5 PREFERENCE] unavailable: invalid scan\n");
		return;
	}

	if (diagnostic.complete == 0U) {
		tm_printf((UB *)"[S5 PREFERENCE] unavailable: incomplete scan "
			"data; turn=NO\n");
		return;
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

	tm_printf((UB *)"[S5 PREFERENCE] outer thirds; LEFT=lower pulse, "
		"RIGHT=higher pulse; FAR(>=35 cm) positions=%u/%u vs %u/%u; "
		"preferred=%s; clearance=unverified; turn=NO\n",
		(UINT)diagnostic.left_far_positions,
		(UINT)diagnostic.positions_per_side,
		(UINT)diagnostic.right_far_positions,
		(UINT)diagnostic.positions_per_side,
		(UB *)preference);
}

static void print_relative_edge_diagnostic(
	const s5_scan_sample_t *samples
)
{
	s5_scan_edge_diagnostic_t diagnostic;
	s5_profile_status_t status;

	status = s5_profile_find_relative_edges(
		samples,
		S5_PROFILE_SWEEP_COUNT,
		S5_EDGE_DIAGNOSTIC_RISE_CM_X10,
		&diagnostic);
	if (status != S5_PROFILE_OK) {
		tm_printf((UB *)"[S5 RANGE-RISE] diagnostic invalid\n");
		return;
	}

	tm_printf((UB *)"[S5 RANGE-RISE] >=%u.%u cm for 3 samples "
		"from nearest: start(p%u)=%s end(p%u)=%s; "
		"relative-rise hint only; not physical edges or clearance\n",
		(UINT)(S5_EDGE_DIAGNOSTIC_RISE_CM_X10 / 10U),
		(UINT)(S5_EDGE_DIAGNOSTIC_RISE_CM_X10 % 10U),
		(UINT)S5_SERVO_SCAN_MIN_PULSE_US,
		diagnostic.left_edge_found != 0U
			? (UB *)"YES" : (UB *)"NO",
		(UINT)S5_SERVO_SCAN_MAX_PULSE_US,
		diagnostic.right_edge_found != 0U
			? (UB *)"YES" : (UB *)"NO");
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
#if S5_OBSTACLE_DENSE_SWEEP_ENABLE > 0U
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
			0U,
			0,
			0,
			0,
			0,
			0,
			0);
		if (centre_status != S5_ULTRASONIC_OK) {
			fault_mask |= fault_bit_for_status(centre_status);
			goto scan_fault;
		}
		if (centre.distance_cm_x10 >= S5_DETECT_DISTANCE_X10) {
			tm_printf((UB *)"[S5 %u] pre-stop forward p1500 "
				"approach=held at pulse; distance=",
				scan_number);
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
			300U,
			0,
			0,
			0,
			0,
			0,
			0);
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
			300U,
			0,
			0,
			0,
			0,
			0,
			0);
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
			print_profile_samples(
				profile_samples,
				profile_near_counts,
				profile_valid_counts);
			print_range_regions(
				profile_near_counts,
				profile_valid_counts);
			print_scan_direction_preference(
				profile_near_counts,
				profile_valid_counts);
			print_relative_edge_diagnostic(profile_samples);
#endif
		}
		print_profile(scan_number, &left, &centre, &right, &profile);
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
