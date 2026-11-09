/*
 *	subsystem5_test.c
 *	On-target tests for subsystem 5.  Built only with: make TEST=1
 *	Record results in testing/subsystem5/TEST_LOG.md.  IDs: S5-U01, ...
 */

#include <stdbool.h>

#include "subsystem5.h"
#include "obstacle_scan.h"
#include "../test_report.h"

#if APP_TEST

#define S5_TEST_DENSE_SCAN_COUNT (53U)

EXPORT void subsystem5_test(void)
{
	static const uint16_t calibration_pulses[] = {
		900U, 950U, 1000U, 1050U, 1100U, 1150U, 1200U, 1250U,
		1300U, 1350U, 1400U, 1450U, 1500U, 1550U, 1600U, 1650U,
		1700U, 1750U, 1800U, 1850U, 1900U, 1950U, 2000U, 2050U,
		2100U, 2150U, 2200U
	};
	static const int16_t calibration_angles[] = {
		-600, -580, -550, -530, -430, -380, -370, -310, -220,
		-180, -140, -130, -80, -50, 0, 50, 100, 120, 150,
		200, 250, 290, 330, 380, 420, 460, 500
	};
	s5_obstacle_profile_t profile;
	s5_profile_status_t status;
	s5_scan_sample_t scan[5];
	s5_scan_sample_t edge_scan[7];
	s5_scan_sample_t positioning_scan[S5_TEST_DENSE_SCAN_COUNT];
	s5_scan_edge_diagnostic_t edge_diagnostic;
	s5_scan_direction_diagnostic_t direction_diagnostic;
	uint8_t direction_near_counts[S5_TEST_DENSE_SCAN_COUNT];
	uint8_t direction_valid_counts[S5_TEST_DENSE_SCAN_COUNT];
	s5_positioning_plan_t positioning_plan;
	s5_clearance_rejection_reason_t clearance_rejection;
	s5_turn_clearance_diagnostic_t clearance_diagnostic;
	s5_obstacle_direction_t coarse_direction;
	s5_obstacle_direction_t selected_turn_direction;
	uint8_t turn_direction_defaulted;
	uint16_t turn_angle_candidate;
	uint8_t i;
	bool no_obstacle;
	bool left_candidate_is_unverified;
	bool no_side_candidate;
	bool invalid_input_rejected;
	bool bounded_positioning_plan;
	bool incomplete_positioning_rejected;
	bool clearance_turn_angle;
	bool turn_rejected_below_clearance;
	bool turn_angle_can_exceed_50_degrees;
	bool measured_servo_angle_mapping;
	bool interpolated_servo_angle_mapping;
	bool servo_angle_mapping_bounds_and_endpoints;
	bool coarse_fallback_finds_open_left;
	bool coarse_fallback_rejects_ambiguous_ranges;
	bool no_preference_defaults_right;
	bool preferred_direction_is_preserved;

	TEST_INIT();

	status = s5_profile_from_readings(600U, 550U, 650U, &profile);
	no_obstacle = status == S5_PROFILE_OK && profile.valid != 0U &&
		profile.obstacle_detected == 0U &&
		profile.candidate_direction == S5_DIRECTION_NONE;
	TEST_CHECK("S5-U01", no_obstacle,
		   "clear centre reading reports no obstacle");

	status = s5_profile_from_readings(400U, 200U, 300U, &profile);
	left_candidate_is_unverified = status == S5_PROFILE_OK &&
		profile.obstacle_detected != 0U &&
		profile.candidate_direction == S5_DIRECTION_LEFT &&
		profile.clearance_valid == 0U && profile.safe_to_bypass == 0U;
	TEST_CHECK("S5-U02", left_candidate_is_unverified,
		   "side preference never claims unmeasured clearance is safe");

	status = s5_profile_from_readings(200U, 200U, 220U, &profile);
	no_side_candidate = status == S5_PROFILE_OK &&
		profile.obstacle_detected != 0U &&
		profile.candidate_direction == S5_DIRECTION_NONE &&
		profile.safe_to_bypass == 0U;
	TEST_CHECK("S5-U03", no_side_candidate,
		   "blocked side readings produce no bypass candidate");

	status = s5_profile_from_readings(0U, 200U, 300U, &profile);
	invalid_input_rejected = status == S5_PROFILE_INVALID &&
		profile.valid == 0U && profile.safe_to_bypass == 0U;
	TEST_CHECK("S5-U04", invalid_input_rejected,
		   "out-of-range scan reading invalidates the profile");

	scan[0].angle_deg_x10 = -200;
	scan[0].distance_cm_x10 = 500U;
	scan[1].angle_deg_x10 = -100;
	scan[1].distance_cm_x10 = 250U;
	scan[2].angle_deg_x10 = 0;
	scan[2].distance_cm_x10 = 200U;
	scan[3].angle_deg_x10 = 100;
	scan[3].distance_cm_x10 = 250U;
	scan[4].angle_deg_x10 = 200;
	scan[4].distance_cm_x10 = 500U;
	scan[0].valid = 1U;
	scan[1].valid = 1U;
	scan[2].valid = 1U;
	scan[3].valid = 1U;
	scan[4].valid = 1U;

	status = s5_profile_from_readings(200U, 200U, 300U, &profile);
	if (status == S5_PROFILE_OK) {
		status = s5_profile_geometry_from_scan(scan, 5U, &profile);
	}
	TEST_CHECK("S5-U05", status == S5_PROFILE_OK && profile.valid != 0U &&
		   profile.geometry_valid != 0U &&
		   profile.candidate_direction == S5_DIRECTION_RIGHT &&
		   profile.obstacle_lateral_cm_x10 >= -5 &&
		   profile.obstacle_lateral_cm_x10 <= 5 &&
		   profile.obstacle_forward_cm_x10 >= 190U &&
		   profile.obstacle_forward_cm_x10 <= 210U,
		   "scan geometry estimates obstacle position from angle and range");

	TEST_CHECK("S5-U06", profile.width_valid != 0U &&
		   profile.obstacle_width_sampled_cm_x10 >= 80U &&
		   profile.obstacle_width_sampled_cm_x10 <= 100U &&
		   profile.clearance_valid == 0U && profile.safe_to_bypass == 0U,
		   "bracketed hits produce sampled width span, not clearance");

	scan[2].angle_deg_x10 = -100;
	status = s5_profile_geometry_from_scan(scan, 5U, &profile);
	TEST_CHECK("S5-U07", status == S5_PROFILE_INVALID && profile.valid != 0U &&
		   profile.geometry_valid == 0U && profile.safe_to_bypass == 0U,
		   "unordered scan angles reject geometry without erasing coarse data");

	scan[0].angle_deg_x10 = 200;
	scan[1].angle_deg_x10 = 100;
	scan[2].angle_deg_x10 = 0;
	scan[3].angle_deg_x10 = -100;
	scan[4].angle_deg_x10 = -200;
	status = s5_profile_geometry_from_scan(scan, 5U, &profile);
	TEST_CHECK("S5-U08", status == S5_PROFILE_OK &&
		   profile.geometry_valid != 0U &&
		   profile.obstacle_lateral_cm_x10 >= -5 &&
		   profile.obstacle_lateral_cm_x10 <= 5,
		   "reverse servo direction preserves geometry sign convention");

	edge_scan[0].distance_cm_x10 = 400U;
	edge_scan[1].distance_cm_x10 = 400U;
	edge_scan[2].distance_cm_x10 = 400U;
	edge_scan[3].distance_cm_x10 = 200U;
	edge_scan[4].distance_cm_x10 = 400U;
	edge_scan[5].distance_cm_x10 = 400U;
	edge_scan[6].distance_cm_x10 = 400U;
	for (i = 0U; i < 7U; i++) {
		edge_scan[i].valid = 1U;
	}
	status = s5_profile_find_relative_edges(
		edge_scan, 7U, 50U, &edge_diagnostic);
	TEST_CHECK("S5-U09", status == S5_PROFILE_OK &&
		   edge_diagnostic.left_edge_found != 0U &&
		   edge_diagnostic.right_edge_found != 0U,
		   "three sustained relative rises are found on both sides");

	edge_scan[4].distance_cm_x10 = 220U;
	edge_scan[5].distance_cm_x10 = 220U;
	edge_scan[6].distance_cm_x10 = 210U;
	status = s5_profile_find_relative_edges(
		edge_scan, 7U, 50U, &edge_diagnostic);
	TEST_CHECK("S5-U10", status == S5_PROFILE_OK &&
		   edge_diagnostic.left_edge_found != 0U &&
		   edge_diagnostic.right_edge_found == 0U,
		   "two-sample echo rise is rejected as an edge");

	for (i = 0U; i < 17U; i++) {
		direction_near_counts[i] = (i < 3U) ? 5U : 0U;
		direction_valid_counts[i] = 5U;
	}
	status = s5_profile_prefer_scan_direction(
		direction_near_counts,
		direction_valid_counts,
		17U,
		&direction_diagnostic);
	TEST_CHECK("S5-U11", status == S5_PROFILE_OK &&
		   direction_diagnostic.complete != 0U &&
		   direction_diagnostic.preferred_direction == S5_DIRECTION_LEFT &&
		   direction_diagnostic.left_far_run_length == 8U &&
		   direction_diagnostic.right_far_run_length == 5U,
		   "high-pulse FAR run maps to physical left");

	for (i = 0U; i < 17U; i++) {
		direction_near_counts[i] = (i >= 14U) ? 5U : 0U;
	}
	status = s5_profile_prefer_scan_direction(
		direction_near_counts,
		direction_valid_counts,
		17U,
		&direction_diagnostic);
	TEST_CHECK("S5-U12", status == S5_PROFILE_OK &&
		   direction_diagnostic.preferred_direction == S5_DIRECTION_RIGHT &&
		   direction_diagnostic.left_far_run_length == 5U &&
		   direction_diagnostic.right_far_run_length == 8U,
		   "low-pulse FAR run maps to physical right");

	for (i = 0U; i < 17U; i++) {
		direction_near_counts[i] =
			(i >= 7U && i <= 9U) ? 5U : 0U;
	}
	status = s5_profile_prefer_scan_direction(
		direction_near_counts,
		direction_valid_counts,
		17U,
		&direction_diagnostic);
	TEST_CHECK("S5-U13", status == S5_PROFILE_OK &&
		   direction_diagnostic.preferred_direction == S5_DIRECTION_NONE &&
		   direction_diagnostic.left_far_run_length == 7U &&
		   direction_diagnostic.right_far_run_length == 7U,
		   "equal background runs around a centred object produce no hint");

	for (i = 0U; i < 17U; i++) {
		direction_near_counts[i] = 0U;
	}
	direction_near_counts[10] = 2U;
	status = s5_profile_prefer_scan_direction(
		direction_near_counts,
		direction_valid_counts,
		17U,
		&direction_diagnostic);
	TEST_CHECK("S5-U14", status == S5_PROFILE_OK &&
		   direction_diagnostic.left_far_run_length == 6U &&
		   direction_diagnostic.right_far_run_length == 8U &&
		   direction_diagnostic.preferred_direction == S5_DIRECTION_NONE,
		   "MIXED readings break runs and small differences remain ambiguous");

	for (i = 0U; i < 17U; i++) {
		direction_near_counts[i] = (i <= 10U) ? 5U : 0U;
	}
	status = s5_profile_prefer_scan_direction(
		direction_near_counts,
		direction_valid_counts,
		17U,
		&direction_diagnostic);
	TEST_CHECK("S5-U15", status == S5_PROFILE_OK &&
		   direction_diagnostic.left_far_run_length == 6U &&
		   direction_diagnostic.right_far_run_length == 0U &&
		   direction_diagnostic.preferred_direction == S5_DIRECTION_LEFT,
		   "a broad near region leaves the high-pulse FAR side as a left hint");

	for (i = 0U; i < 17U; i++) {
		direction_near_counts[i] =
			(i < 3U || i >= 14U) ? 5U : 0U;
	}
	status = s5_profile_prefer_scan_direction(
		direction_near_counts,
		direction_valid_counts,
		17U,
		&direction_diagnostic);
	TEST_CHECK("S5-U16", status == S5_PROFILE_OK &&
		   direction_diagnostic.preferred_direction == S5_DIRECTION_NONE &&
		   direction_diagnostic.left_far_run_length == 5U &&
		   direction_diagnostic.right_far_run_length == 5U,
		   "equal FAR runs separated by multiple NEAR regions produce no hint");

	direction_valid_counts[0] = 1U;
	status = s5_profile_prefer_scan_direction(
		direction_near_counts,
		direction_valid_counts,
		17U,
		&direction_diagnostic);
	TEST_CHECK("S5-U17", status == S5_PROFILE_OK &&
		   direction_diagnostic.complete == 0U &&
		   direction_diagnostic.preferred_direction == S5_DIRECTION_NONE,
		   "a position with fewer than two valid pings keeps the scan incomplete");

	for (i = 0U; i < S5_TEST_DENSE_SCAN_COUNT; i++) {
		direction_near_counts[i] = 0U;
		direction_valid_counts[i] = 2U;
	}
	status = s5_profile_prefer_scan_direction(
		direction_near_counts,
		direction_valid_counts,
		S5_TEST_DENSE_SCAN_COUNT,
		&direction_diagnostic);
	TEST_CHECK("S5-U31", status == S5_PROFILE_OK &&
		   direction_diagnostic.complete != 0U &&
		   direction_diagnostic.preferred_direction == S5_DIRECTION_NONE,
		   "two valid adaptive coarse pings per position form a complete scan");

	for (i = 0U; i < S5_TEST_DENSE_SCAN_COUNT; i++) {
		direction_near_counts[i] = (i >= 3U && i <= 44U) ? 5U : 0U;
		direction_valid_counts[i] = 5U;
	}
	status = s5_profile_prefer_scan_direction(
		direction_near_counts,
		direction_valid_counts,
		S5_TEST_DENSE_SCAN_COUNT,
		&direction_diagnostic);
	TEST_CHECK("S5-U18", status == S5_PROFILE_OK &&
		   direction_diagnostic.preferred_direction == S5_DIRECTION_LEFT &&
		   direction_diagnostic.left_far_run_length == 8U &&
		   direction_diagnostic.right_far_run_length == 3U,
		   "observed broad near region maps high-pulse FAR run to physical left");

	for (i = 0U; i < S5_TEST_DENSE_SCAN_COUNT; i++) {
		positioning_scan[i].angle_deg_x10 =
			(int16_t)(((int16_t)i - 26) * 10);
		positioning_scan[i].distance_cm_x10 = 200U;
		positioning_scan[i].valid = 1U;
		direction_near_counts[i] = 0U;
		direction_valid_counts[i] = 5U;
	}
	for (i = 24U; i <= 36U; i++) {
		direction_near_counts[i] = 5U;
	}
	status = s5_profile_turn_angle_for_clearance(
		positioning_scan,
		direction_near_counts,
		direction_valid_counts,
		S5_TEST_DENSE_SCAN_COUNT,
		S5_DIRECTION_RIGHT,
		125U,
		175U,
		50U,
		100U,
		500U,
		&turn_angle_candidate,
		&clearance_rejection,
		&clearance_diagnostic);
	clearance_turn_angle = status == S5_PROFILE_OK &&
		clearance_rejection == S5_CLEARANCE_REJECTION_NONE &&
		turn_angle_candidate >= 300U &&
		turn_angle_candidate <= 400U &&
		clearance_diagnostic.valid != 0U &&
		clearance_diagnostic.evaluated_angle_deg_x10 ==
			turn_angle_candidate &&
		clearance_diagnostic.minimum_cross_track_cm_x10 >=
			clearance_diagnostic.required_clearance_cm_x10;
	TEST_CHECK("S5-U19", clearance_turn_angle,
		   "turn angle diagnostics report the limiting scan clearance");

	status = s5_profile_turn_angle_for_clearance(
		positioning_scan,
		direction_near_counts,
		direction_valid_counts,
		S5_TEST_DENSE_SCAN_COUNT,
		S5_DIRECTION_RIGHT,
		125U,
		175U,
		50U,
		100U,
		300U,
		&turn_angle_candidate,
		&clearance_rejection,
		0);
	turn_rejected_below_clearance = status == S5_PROFILE_OK &&
		turn_angle_candidate == 0U &&
		clearance_rejection ==
			S5_CLEARANCE_REJECTION_NO_TURN_CLEARANCE;
	TEST_CHECK("S5-U20", turn_rejected_below_clearance,
		   "turn is not issued when the bounded angle cannot clear the footprint");

	for (i = 0U; i < S5_TEST_DENSE_SCAN_COUNT; i++) {
		direction_near_counts[i] = 0U;
		direction_valid_counts[i] = 2U;
	}
	for (i = 24U; i <= 36U; i++) {
		direction_near_counts[i] = 2U;
	}
	status = s5_profile_turn_angle_for_clearance(
		positioning_scan,
		direction_near_counts,
		direction_valid_counts,
		S5_TEST_DENSE_SCAN_COUNT,
		S5_DIRECTION_RIGHT,
		125U,
		175U,
		50U,
		100U,
		500U,
		&turn_angle_candidate,
		&clearance_rejection,
		&clearance_diagnostic);
	TEST_CHECK("S5-U32", status == S5_PROFILE_OK &&
		   clearance_rejection == S5_CLEARANCE_REJECTION_NONE &&
		   turn_angle_candidate >= 300U &&
		   turn_angle_candidate <= 400U &&
		   clearance_diagnostic.valid != 0U,
		   "two valid adaptive pings preserve turn-clearance planning");

	for (i = 0U; i < S5_TEST_DENSE_SCAN_COUNT; i++) {
		positioning_scan[i].angle_deg_x10 = 0;
		positioning_scan[i].distance_cm_x10 = 184U;
		positioning_scan[i].valid = 1U;
		direction_near_counts[i] = 0U;
		direction_valid_counts[i] = 5U;
	}
	for (i = 15U; i <= 17U; i++) {
		positioning_scan[i].angle_deg_x10 =
			(int16_t)(((int16_t)i - 26) * 20);
		direction_near_counts[i] = 5U;
	}
	status = s5_profile_turn_angle_for_clearance(
		positioning_scan,
		direction_near_counts,
		direction_valid_counts,
		S5_TEST_DENSE_SCAN_COUNT,
		S5_DIRECTION_RIGHT,
		125U,
		175U,
		50U,
		100U,
		3600U,
		&turn_angle_candidate,
		0,
		0);
	turn_angle_can_exceed_50_degrees =
		status == S5_PROFILE_OK &&
		turn_angle_candidate > 500U &&
		turn_angle_candidate <= 3600U;
	TEST_CHECK("S5-U23", turn_angle_can_exceed_50_degrees,
		   "clearance search accepts angles above fifty degrees without an arbitrary cap");

	measured_servo_angle_mapping = true;
	for (i = 0U;
	     i < (uint8_t)(sizeof(calibration_pulses) /
		sizeof(calibration_pulses[0]));
	     i++) {
		if (s5_profile_angle_for_servo_pulse(
				calibration_pulses[i]) != calibration_angles[i]) {
			measured_servo_angle_mapping = false;
		}
	}
	TEST_CHECK("S5-U24", measured_servo_angle_mapping,
		   "all 25 visually estimated servo bearing measurements are preserved");

	interpolated_servo_angle_mapping =
		s5_profile_angle_for_servo_pulse(1600U) == 0;
	TEST_CHECK("S5-U25", interpolated_servo_angle_mapping,
		   "measured forward reference maps to zero bearing");

	servo_angle_mapping_bounds_and_endpoints =
		s5_profile_angle_for_servo_pulse(899U) ==
			S5_SCAN_ANGLE_UNCALIBRATED &&
		s5_profile_angle_for_servo_pulse(2201U) ==
			S5_SCAN_ANGLE_UNCALIBRATED &&
		s5_profile_angle_for_servo_pulse(900U) == -600 &&
		s5_profile_angle_for_servo_pulse(2100U) == 420 &&
		s5_profile_angle_for_servo_pulse(2200U) == 500;
	TEST_CHECK("S5-U26", servo_angle_mapping_bounds_and_endpoints,
		   "900-2100 us visual knots and extrapolated 2150-2200 us remain bounded");

	status = s5_profile_prefer_coarse_direction(
		1993U, 190U, &coarse_direction);
	coarse_fallback_finds_open_left =
		status == S5_PROFILE_OK &&
		coarse_direction == S5_DIRECTION_LEFT;
	TEST_CHECK("S5-U27", coarse_fallback_finds_open_left,
		   "incomplete dense scan can use a strongly clearer coarse left reading");

	status = s5_profile_prefer_coarse_direction(
		206U, 184U, &coarse_direction);
	coarse_fallback_rejects_ambiguous_ranges =
		status == S5_PROFILE_OK &&
		coarse_direction == S5_DIRECTION_NONE;
	TEST_CHECK("S5-U28", coarse_fallback_rejects_ambiguous_ranges,
		   "coarse readings without a far side and 20 cm advantage remain ambiguous");

	status = s5_profile_select_turn_direction(
		S5_DIRECTION_NONE,
		&selected_turn_direction,
		&turn_direction_defaulted);
	no_preference_defaults_right =
		status == S5_PROFILE_OK &&
		selected_turn_direction == S5_DIRECTION_RIGHT &&
		turn_direction_defaulted != 0U;
	TEST_CHECK("S5-U29", no_preference_defaults_right,
		   "no direction preference selects RIGHT and reports that it was defaulted");

	status = s5_profile_select_turn_direction(
		S5_DIRECTION_LEFT,
		&selected_turn_direction,
		&turn_direction_defaulted);
	preferred_direction_is_preserved =
		status == S5_PROFILE_OK &&
		selected_turn_direction == S5_DIRECTION_LEFT &&
		turn_direction_defaulted == 0U;
	TEST_CHECK("S5-U30", preferred_direction_is_preserved,
		   "a clear scan preference overrides the RIGHT default");

	for (i = 0U; i < S5_TEST_DENSE_SCAN_COUNT; i++) {
		positioning_scan[i].angle_deg_x10 =
			(i >= 15U && i <= 37U)
				? (int16_t)(((int16_t)i - 26) * 10)
				: S5_SCAN_ANGLE_UNCALIBRATED;
		positioning_scan[i].distance_cm_x10 =
			(i >= 25U && i <= 27U) ? 200U : 4000U;
		direction_near_counts[i] =
			(i >= 25U && i <= 27U) ? 5U : 0U;
	}
	positioning_scan[26].angle_deg_x10 = 5;

	status = s5_profile_plan_positioning(
		positioning_scan,
		direction_near_counts,
		direction_valid_counts,
		S5_TEST_DENSE_SCAN_COUNT,
		S5_DIRECTION_LEFT,
		125U,
		175U,
		50U,
		100U,
		500U,
		300U,
		450U,
		&positioning_plan);
	bounded_positioning_plan = status == S5_PROFILE_OK &&
		positioning_plan.valid != 0U &&
		positioning_plan.rejection_reason == S5_PLAN_REJECTION_NONE &&
		positioning_plan.direction == S5_DIRECTION_LEFT &&
		positioning_plan.retreat_distance_cm_x10 == 0U &&
		positioning_plan.straighten_angle_deg_x10 ==
			positioning_plan.turn_angle_deg_x10 &&
		positioning_plan.lateral_offset_cm_x10 >= 140U &&
		positioning_plan.lateral_offset_cm_x10 <= 150U &&
		positioning_plan.turn_angle_deg_x10 >= 440U &&
		positioning_plan.turn_angle_deg_x10 <= 460U &&
		positioning_plan.advance_distance_cm_x10 > 200U &&
		positioning_plan.advance_distance_cm_x10 < 230U;
	TEST_CHECK("S5-U21", bounded_positioning_plan,
		   "near-zero dense-sweep sample is accepted as forward for scan geometry");

	positioning_scan[4].valid = 0U;
	status = s5_profile_plan_positioning(
		positioning_scan,
		direction_near_counts,
		direction_valid_counts,
		S5_TEST_DENSE_SCAN_COUNT,
		S5_DIRECTION_LEFT,
		125U,
		175U,
		50U,
		100U,
		500U,
		300U,
		450U,
		&positioning_plan);
	incomplete_positioning_rejected = status == S5_PROFILE_OK &&
		positioning_plan.valid == 0U &&
		positioning_plan.rejection_reason ==
			S5_PLAN_REJECTION_INVALID_SCAN_SAMPLE;
	TEST_CHECK("S5-U22", incomplete_positioning_rejected,
		   "incomplete scan cannot produce a positioning plan");

	TEST_SUMMARY("subsystem5");
}

#endif /* APP_TEST */
