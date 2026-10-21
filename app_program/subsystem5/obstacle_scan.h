/* Buddy 5 profile contract: compact distances, direction, and safety flags. */
#ifndef S5_OBSTACLE_SCAN_H
#define S5_OBSTACLE_SCAN_H

#include <stdint.h>

typedef enum
{
    S5_DIRECTION_NONE = 0,
    S5_DIRECTION_LEFT = 1,
    S5_DIRECTION_RIGHT = 2
} s5_obstacle_direction_t;

typedef enum
{
    S5_PROFILE_OK = 0,
    S5_PROFILE_INVALID
} s5_profile_status_t;

typedef struct
{
    uint16_t left_distance_cm_x10 : 12;
    uint16_t centre_distance_cm_x10 : 12;
    uint16_t right_distance_cm_x10 : 12;
    uint16_t recommended_direction : 2;
    uint16_t obstacle_detected : 1;
    uint16_t safe_to_bypass : 1;
    uint16_t valid : 1;
    uint16_t reserved : 1;
} s5_obstacle_profile_t;

s5_profile_status_t s5_profile_from_readings(
    uint16_t left_distance_cm_x10,
    uint16_t centre_distance_cm_x10,
    uint16_t right_distance_cm_x10,
    s5_obstacle_profile_t *profile
);

#endif
