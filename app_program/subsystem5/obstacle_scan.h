/* Buddy 5 profile contract: compact distances, direction, and safety flags. */
#ifndef S5_OBSTACLE_SCAN_H
#define S5_OBSTACLE_SCAN_H

#include <stdint.h>

/* A return below 20.0 cm at any scanned bearing triggers a stop request. */
#define S5_DETECT_DISTANCE_X10 (200U)
/* Shared 30.0 cm threshold for profile-near and coarse far-side checks. */
#define S5_PROFILE_NEAR_DISTANCE_X10 (300U)
#define S5_SCAN_ANGLE_UNCALIBRATED (1023)

typedef enum
{
    S5_DIRECTION_NONE = 0,
    S5_DIRECTION_LEFT = 1,
    S5_DIRECTION_RIGHT = 2
} s5_obstacle_direction_t;

typedef uint8_t s5_profile_status_t;

enum
{
    S5_PROFILE_OK = 0,
    S5_PROFILE_INVALID
};

typedef struct
{
    /* -600..600 tenths of a degree, or S5_SCAN_ANGLE_UNCALIBRATED. */
    int16_t angle_deg_x10 : 11;
    /* 20..4000 tenths of a cm; requires 12 bits. */
    uint16_t distance_cm_x10 : 12;
    uint16_t valid : 1;
} s5_scan_sample_t;

typedef struct
{
    uint16_t left_distance_cm_x10 : 12;
    uint16_t centre_distance_cm_x10 : 12;
    uint16_t right_distance_cm_x10 : 12;
    /* Candidate is a relative preference; clearance is not inferred here. */
    uint16_t candidate_direction : 2;
    uint16_t obstacle_detected : 1;
    uint16_t safe_to_bypass : 1;
    uint16_t clearance_valid : 1;
    uint16_t valid : 1;
    /* ±3464 tenths of a cm at the validated 60-degree scan limit: 13 bits. */
    int16_t obstacle_lateral_cm_x10 : 13;
    /* 0..4000 tenths of a cm: 12 bits. */
    uint16_t obstacle_forward_cm_x10 : 12;
    /* 0..6928 tenths of a cm sampled span: 13 bits. */
    uint16_t obstacle_width_sampled_cm_x10 : 13;
    uint16_t geometry_valid : 1;
    uint16_t width_valid : 1;
} s5_obstacle_profile_t;

typedef struct
{
    uint8_t left_edge_found;
    uint8_t right_edge_found;
} s5_scan_edge_diagnostic_t;

typedef struct
{
    uint8_t left_far_run_length;
    uint8_t right_far_run_length;
    uint8_t positions_per_side;
    uint8_t complete;
    s5_obstacle_direction_t preferred_direction;
} s5_scan_direction_diagnostic_t;

/*
 * Returns the measured servo bearing in tenths of a degree for the
 * increasing-pulse sweep; out-of-range pulses return the uncalibrated marker.
 */
int16_t s5_profile_angle_for_servo_pulse(uint16_t pulse_us);

typedef struct
{
    uint16_t retreat_distance_cm_x10;
    uint16_t advance_distance_cm_x10;
    uint16_t turn_angle_deg_x10;
    uint16_t straighten_angle_deg_x10;
    uint16_t lateral_offset_cm_x10;
    s5_obstacle_direction_t direction;
    uint8_t valid;
    uint8_t rejection_reason; /* s5_plan_rejection_reason_t */
    uint8_t clearance_rejection_reason; /* s5_clearance_rejection_reason_t */
} s5_positioning_plan_t;

typedef enum
{
    S5_CLEARANCE_REJECTION_NONE = 0,
    S5_CLEARANCE_REJECTION_INVALID_INPUT,
    S5_CLEARANCE_REJECTION_INCOMPLETE_SCAN,
    S5_CLEARANCE_REJECTION_INVALID_NEAR_SAMPLE,
    S5_CLEARANCE_REJECTION_UNCALIBRATED_NEAR_ANGLE,
    S5_CLEARANCE_REJECTION_TOO_FEW_CALIBRATED_NEAR_SAMPLES,
    S5_CLEARANCE_REJECTION_NEAR_POINT_WITHIN_SWEEP_RADIUS,
    S5_CLEARANCE_REJECTION_NO_TURN_CLEARANCE
} s5_clearance_rejection_reason_t;

typedef struct
{
    uint16_t evaluated_angle_deg_x10;
    uint16_t minimum_cross_track_cm_x10;
    uint16_t required_clearance_cm_x10;
    uint16_t nearest_point_distance_cm_x10;
    uint16_t sweep_radius_cm_x10;
    uint8_t limiting_sample_index;
    uint8_t nearest_sample_index;
    uint8_t geometry_valid;
    uint8_t valid;
} s5_turn_clearance_diagnostic_t;

typedef enum
{
    S5_PLAN_REJECTION_NONE = 0,
    S5_PLAN_REJECTION_INVALID_INPUT,
    S5_PLAN_REJECTION_CLEARANCE,
    S5_PLAN_REJECTION_INCOMPLETE_SCAN,
    S5_PLAN_REJECTION_INVALID_SCAN_SAMPLE,
    S5_PLAN_REJECTION_UNCALIBRATED_NEAR_ANGLE,
    S5_PLAN_REJECTION_CENTRE_SAMPLE_MISSING,
    S5_PLAN_REJECTION_TOO_FEW_NEAR_SAMPLES,
    S5_PLAN_REJECTION_LATERAL_OFFSET_EXCEEDED,
    S5_PLAN_REJECTION_TARGET_DIRECTION_INVALID,
    S5_PLAN_REJECTION_TURN_ANGLE_EXCEEDED,
    S5_PLAN_REJECTION_ADVANCE_DISTANCE_EXCEEDED
} s5_plan_rejection_reason_t;

s5_profile_status_t s5_profile_from_readings(
    uint16_t left_distance_cm_x10,
    uint16_t centre_distance_cm_x10,
    uint16_t right_distance_cm_x10,
    s5_obstacle_profile_t *profile
);

/* Adds geometry to a valid coarse profile; accepts 1..17 monotonic samples. */
s5_profile_status_t s5_profile_geometry_from_scan(
    const s5_scan_sample_t *samples,
    uint8_t sample_count,
    s5_obstacle_profile_t *profile
);

/* Diagnostic only: finds relative range rises; does not identify physical edges. */
s5_profile_status_t s5_profile_find_relative_edges(
    const s5_scan_sample_t *samples,
    uint8_t sample_count,
    uint16_t rise_cm_x10,
    s5_scan_edge_diagnostic_t *diagnostic
);

/*
 * Compares longest continuous FAR runs on either side. A clear lead is used
 * as an open-side preference, subject to the positioning-plan safety checks.
 * The scan is low-to-high pulse; on this assembly, low pulse is physical
 * right and high pulse is physical left.
 */
s5_profile_status_t s5_profile_prefer_scan_direction(
    const uint8_t *near_counts,
    const uint8_t *valid_counts,
    uint8_t sample_count,
    s5_scan_direction_diagnostic_t *diagnostic
);

/*
 * Coarse fallback for incomplete dense scans. A side is preferred only when
 * it is FAR (>=30 cm) and leads the opposite side by at least 20 cm.
 */
s5_profile_status_t s5_profile_prefer_coarse_direction(
    uint16_t left_distance_cm_x10,
    uint16_t right_distance_cm_x10,
    s5_obstacle_direction_t *preferred_direction
);

/*
 * Provides deterministic RIGHT-first candidate evaluation order; it does not
 * select the final route.
 * used_default is nonzero only when no scan preference was available.
 */
s5_profile_status_t s5_profile_select_turn_direction(
    s5_obstacle_direction_t preferred_direction,
    s5_obstacle_direction_t *turn_direction,
    uint8_t *used_default
);

/*
 * Selects between bounded plans using the measured open-side scan preference.
 * The preferred side wins only if its edge-derived plan is valid; otherwise
 * the other valid plan is used. With no clear preference, ties resolve RIGHT.
 */
s5_profile_status_t s5_profile_select_positioning_direction(
    const s5_positioning_plan_t *left_plan,
    const s5_positioning_plan_t *right_plan,
    s5_obstacle_direction_t preferred_direction,
    s5_obstacle_direction_t *selected_direction
);

/*
 * Finds the smallest turn angle that clears the measured obstacle returns
 * using the robot footprint and the selected turn direction.  No object-size
 * assumption is used; the scan returns are treated as the obstacle boundary.
 * A zero angle means the scan cannot establish clearance within the bound.
 * When provided, rejection_reason identifies why no angle was returned and
 * diagnostic reports the limiting sample and clearance at the last angle.
 */
s5_profile_status_t s5_profile_turn_angle_for_clearance(
    const s5_scan_sample_t *samples,
    const uint8_t *near_counts,
    const uint8_t *valid_counts,
    uint8_t sample_count,
    s5_obstacle_direction_t direction,
    uint16_t robot_width_cm_x10,
    uint16_t robot_length_cm_x10,
    uint16_t clearance_margin_cm_x10,
    uint16_t sensor_forward_offset_cm_x10,
    uint16_t max_turn_angle_deg_x10,
    uint16_t *turn_angle_deg_x10,
    s5_clearance_rejection_reason_t *rejection_reason,
    s5_turn_clearance_diagnostic_t *diagnostic
);

/* Calculates a bounded staging candidate from measured obstacle edges; it does not certify clearance. */
s5_profile_status_t s5_profile_plan_positioning(
    const s5_scan_sample_t *samples,
    const uint8_t *near_counts,
    const uint8_t *valid_counts,
    uint8_t sample_count,
    s5_obstacle_direction_t direction,
    uint16_t robot_width_cm_x10,
    uint16_t robot_length_cm_x10,
    uint16_t clearance_margin_cm_x10,
    uint16_t sensor_forward_offset_cm_x10,
    uint16_t max_turn_angle_deg_x10,
    uint16_t desired_front_gap_cm_x10,
    uint16_t staging_front_gap_cm_x10,
    s5_positioning_plan_t *plan
);

/* Obstacle width from the dense sweep: lateral span of the NEAR run around
 * the nearest NEAR sample. edges bit 0/1 = low-/high-index edge positively seen;
 * without both edges the width is only a minimum. 0 = nothing near. */
s5_profile_status_t s5_profile_width_from_sweep(
    const s5_scan_sample_t *samples,
    const uint8_t *near_counts,
    const uint8_t *valid_counts,
    uint8_t sample_count,
    uint16_t *width_cm_x10,
    uint8_t *edges
);

#endif
