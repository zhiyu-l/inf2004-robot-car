#ifndef OBSTACLE_SCAN_H
#define OBSTACLE_SCAN_H

#include <stdbool.h>

typedef enum
{
    OBSTACLE_DIRECTION_NONE = 0,
    OBSTACLE_DIRECTION_LEFT = -1,
    OBSTACLE_DIRECTION_RIGHT = 1
} obstacle_direction_t;

typedef enum
{
    OBSTACLE_PROFILE_OK = 0,
    OBSTACLE_PROFILE_INVALID
} obstacle_profile_status_t;

typedef struct
{
    bool obstacle_detected;
    float left_distance_cm;
    float centre_distance_cm;
    float right_distance_cm;
    obstacle_direction_t recommended_direction;
    bool safe_to_bypass;
    bool valid;
} obstacle_profile_t;

void obstacle_scan_init(void);

obstacle_profile_status_t obstacle_scan_profile_from_readings(
    float left_distance_cm,
    float centre_distance_cm,
    float right_distance_cm,
    obstacle_profile_t *profile
);

#endif /* OBSTACLE_SCAN_H */
