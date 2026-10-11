#include "obstacle_scan.h"
#include "ultrasonic.h"

#define OBSTACLE_DETECT_CM       (30.0f)
#define MIN_BYPASS_CLEARANCE_CM  (25.0f)
#define MIN_VALID_DISTANCE_CM    (2.0f)
#define MAX_VALID_DISTANCE_CM    (400.0f)

static bool obstacle_distance_valid(float distance_cm)
{
    return distance_cm >= MIN_VALID_DISTANCE_CM &&
           distance_cm <= MAX_VALID_DISTANCE_CM;
}

void obstacle_scan_init(void)
{
    (void)ultrasonic_init();
}

obstacle_profile_status_t obstacle_scan_profile_from_readings(
    float left_distance_cm,
    float centre_distance_cm,
    float right_distance_cm,
    obstacle_profile_t *profile
)
{
    if (profile == 0 ||
        !obstacle_distance_valid(left_distance_cm) ||
        !obstacle_distance_valid(centre_distance_cm) ||
        !obstacle_distance_valid(right_distance_cm))
    {
        return OBSTACLE_PROFILE_INVALID;
    }

    profile->left_distance_cm = left_distance_cm;
    profile->centre_distance_cm = centre_distance_cm;
    profile->right_distance_cm = right_distance_cm;
    profile->obstacle_detected = centre_distance_cm < OBSTACLE_DETECT_CM;
    profile->recommended_direction = OBSTACLE_DIRECTION_NONE;
    profile->safe_to_bypass = false;
    profile->valid = true;

    if (!profile->obstacle_detected)
    {
        return OBSTACLE_PROFILE_OK;
    }

    if (left_distance_cm < MIN_BYPASS_CLEARANCE_CM &&
        right_distance_cm < MIN_BYPASS_CLEARANCE_CM)
    {
        return OBSTACLE_PROFILE_OK;
    }

    if (left_distance_cm >= right_distance_cm &&
        left_distance_cm >= MIN_BYPASS_CLEARANCE_CM)
    {
        profile->recommended_direction = OBSTACLE_DIRECTION_LEFT;
        profile->safe_to_bypass = true;
    }
    else if (right_distance_cm >= MIN_BYPASS_CLEARANCE_CM)
    {
        profile->recommended_direction = OBSTACLE_DIRECTION_RIGHT;
        profile->safe_to_bypass = true;
    }

    return OBSTACLE_PROFILE_OK;
}
