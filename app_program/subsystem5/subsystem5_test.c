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

EXPORT void subsystem5_test(void)
{
	s5_obstacle_profile_t profile;
	s5_profile_status_t status;
	s5_scan_sample_t scan[5];
	s5_scan_sample_t edge_scan[7];
	s5_scan_edge_diagnostic_t edge_diagnostic;
	s5_scan_direction_diagnostic_t direction_diagnostic;
	uint8_t direction_near_counts[17];
	uint8_t direction_valid_counts[17];
	uint8_t i;
	bool no_obstacle;
	bool left_candidate_is_unverified;
	bool no_side_candidate;
	bool invalid_input_rejected;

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
		   direction_diagnostic.preferred_direction == S5_DIRECTION_RIGHT &&
		   direction_diagnostic.left_far_run_length == 5U &&
		   direction_diagnostic.right_far_run_length == 8U,
		   "longer continuous FAR run on the right selects a right hint");

	for (i = 0U; i < 17U; i++) {
		direction_near_counts[i] = (i >= 14U) ? 5U : 0U;
	}
	status = s5_profile_prefer_scan_direction(
		direction_near_counts,
		direction_valid_counts,
		17U,
		&direction_diagnostic);
	TEST_CHECK("S5-U12", status == S5_PROFILE_OK &&
		   direction_diagnostic.preferred_direction == S5_DIRECTION_LEFT &&
		   direction_diagnostic.left_far_run_length == 8U &&
		   direction_diagnostic.right_far_run_length == 5U,
		   "longer continuous FAR run on the left selects a left hint");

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
		   direction_diagnostic.left_far_run_length == 8U &&
		   direction_diagnostic.right_far_run_length == 6U &&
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
		   direction_diagnostic.left_far_run_length == 0U &&
		   direction_diagnostic.right_far_run_length == 6U &&
		   direction_diagnostic.preferred_direction == S5_DIRECTION_RIGHT,
		   "a broad near region leaves only the sustained FAR side as a hint");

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

	direction_valid_counts[0] = 2U;
	status = s5_profile_prefer_scan_direction(
		direction_near_counts,
		direction_valid_counts,
		17U,
		&direction_diagnostic);
	TEST_CHECK("S5-U17", status == S5_PROFILE_OK &&
		   direction_diagnostic.complete == 0U &&
		   direction_diagnostic.preferred_direction == S5_DIRECTION_NONE,
		   "incomplete scan data suppresses direction preference");

	TEST_SUMMARY("subsystem5");
}

#endif /* APP_TEST */
