/* Phase 9A: read-only front ultrasonic classification, not motion permission. */
#ifndef ROBOT_AUTO_FORWARD_PROBE_H
#define ROBOT_AUTO_FORWARD_PROBE_H
#include <stdint.h>
#include "../../../../app_program/subsystem5/obstacle_scan.h"
typedef enum {
    ROBOT_AUTO_FORWARD_INVALID = 0,
    ROBOT_AUTO_FORWARD_OBSTACLE,
    ROBOT_AUTO_FORWARD_CLEAR
} robot_auto_forward_probe_status_t;
static inline robot_auto_forward_probe_status_t robot_auto_forward_probe_classify(
    uint8_t read_ok, uint8_t valid, uint16_t cm_x10)
{
    /* The S5 driver clamps over-range echoes to 4000: treat as unknown. */
    if (!read_ok || !valid || cm_x10 < 20U || cm_x10 >= 4000U)
        return ROBOT_AUTO_FORWARD_INVALID;
    return cm_x10 < S5_DETECT_DISTANCE_X10
        ? ROBOT_AUTO_FORWARD_OBSTACLE : ROBOT_AUTO_FORWARD_CLEAR;
}
#endif
