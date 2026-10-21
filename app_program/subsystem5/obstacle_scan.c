/* Buddy 5 decision logic: classify a completed three-direction scan. */
#include <stdbool.h>

#include "obstacle_scan.h"

#define S5_DETECT_DISTANCE_X10    (300U)
#define S5_MIN_CLEARANCE_X10      (250U)
#define S5_MIN_VALID_DISTANCE_X10 (20U)
#define S5_MAX_VALID_DISTANCE_X10 (4000U)

static bool s5_distance_valid(uint16_t distance_cm_x10)
{
    return distance_cm_x10 >= S5_MIN_VALID_DISTANCE_X10 &&
           distance_cm_x10 <= S5_MAX_VALID_DISTANCE_X10;
}

s5_profile_status_t s5_profile_from_readings(
    uint16_t left_distance_cm_x10,
    uint16_t centre_distance_cm_x10,
    uint16_t right_distance_cm_x10,
    s5_obstacle_profile_t *profile
)
{
    if (profile == 0 ||
        !s5_distance_valid(left_distance_cm_x10) ||
        !s5_distance_valid(centre_distance_cm_x10) ||
        !s5_distance_valid(right_distance_cm_x10))
    {
        return S5_PROFILE_INVALID;
    }

    profile->left_distance_cm_x10 = left_distance_cm_x10;
    profile->centre_distance_cm_x10 = centre_distance_cm_x10;
    profile->right_distance_cm_x10 = right_distance_cm_x10;
    profile->recommended_direction = S5_DIRECTION_NONE;
    profile->obstacle_detected = centre_distance_cm_x10 < S5_DETECT_DISTANCE_X10;
    profile->safe_to_bypass = 0U;
    profile->valid = 1U;

    if (!profile->obstacle_detected) return S5_PROFILE_OK;

    if (left_distance_cm_x10 < S5_MIN_CLEARANCE_X10 &&
        right_distance_cm_x10 < S5_MIN_CLEARANCE_X10)
    {
        return S5_PROFILE_OK;
    }

    if (left_distance_cm_x10 >= right_distance_cm_x10 &&
        left_distance_cm_x10 >= S5_MIN_CLEARANCE_X10)
    {
        profile->recommended_direction = S5_DIRECTION_LEFT;
        profile->safe_to_bypass = 1U;
    }
    else if (right_distance_cm_x10 >= S5_MIN_CLEARANCE_X10)
    {
        profile->recommended_direction = S5_DIRECTION_RIGHT;
        profile->safe_to_bypass = 1U;
    }

    return S5_PROFILE_OK;
}
