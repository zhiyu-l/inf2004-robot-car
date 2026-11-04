/* Buddy 5 profile contract: compact distances, direction, and safety flags. */
#ifndef S5_OBSTACLE_SCAN_H
#define S5_OBSTACLE_SCAN_H

#include <stdint.h>

/* A return below 20.0 cm at any scanned bearing triggers a stop request. */
#define S5_DETECT_DISTANCE_X10 (200U)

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
    /* -600..600 tenths of a degree; signed 11-bit range is sufficient. */
    int16_t angle_deg_x10 : 11;
    /* 20..4000 tenths of a cm; requires 12 bits. */
    uint16_t distance_cm_x10 : 12;
    uint16_t valid : 1;
    uint16_t min_distance_cm_x10;
    uint16_t max_distance_cm_x10;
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

/* Diagnostic only: compares longest continuous FAR runs on either side. */
s5_profile_status_t s5_profile_prefer_scan_direction(
    const uint8_t *near_counts,
    const uint8_t *valid_counts,
    uint8_t sample_count,
    s5_scan_direction_diagnostic_t *diagnostic
);

#endif
