/* Phase 9B: cancellable, motor-disabled three-bearing servo diagnostic.
 * Uses Buddy 5's calibrated pulse direction: 1400=physical RIGHT,
 * 1600=CENTRE, 1800=physical LEFT. A candidate is NOT a clearance permit.
 * One servo PWM step per worker tick; no sleeping inside scan control.
 */
#ifndef ROBOT_AUTO_SIDE_SCAN_H
#define ROBOT_AUTO_SIDE_SCAN_H
#include <stdint.h>
#include "robot_auto_forward_probe.h"

#define ROBOT_AUTO_SCAN_CENTRE_US (1600U)
#define ROBOT_AUTO_SCAN_RIGHT_US  (1400U)
#define ROBOT_AUTO_SCAN_LEFT_US   (1800U)
#define ROBOT_AUTO_SCAN_STEP_US   (25U)
#define ROBOT_AUTO_SCAN_SETTLE_TICKS (10U) /* 10 x 20ms = 200ms */
#define ROBOT_AUTO_SCAN_FAR_CM_X10 (300U) /* Buddy 5 coarse preference */
#define ROBOT_AUTO_SCAN_ADVANTAGE_CM_X10 (200U)

typedef enum {
    ROBOT_AUTO_SCAN_IDLE = 0,
    ROBOT_AUTO_SCAN_MOVE_RIGHT,
    ROBOT_AUTO_SCAN_SETTLE_RIGHT,
    ROBOT_AUTO_SCAN_READ_RIGHT,
    ROBOT_AUTO_SCAN_MOVE_LEFT,
    ROBOT_AUTO_SCAN_SETTLE_LEFT,
    ROBOT_AUTO_SCAN_READ_LEFT,
    ROBOT_AUTO_SCAN_MOVE_CENTRE,
    ROBOT_AUTO_SCAN_SETTLE_CENTRE,
    ROBOT_AUTO_SCAN_REPORT,
    ROBOT_AUTO_SCAN_WAIT_CLEAR
} robot_auto_scan_stage_t;

typedef enum {
    ROBOT_AUTO_SCAN_NO_ACTION = 0,
    ROBOT_AUTO_SCAN_WRITE_PULSE,
    ROBOT_AUTO_SCAN_TAKE_RIGHT,
    ROBOT_AUTO_SCAN_TAKE_LEFT,
    ROBOT_AUTO_SCAN_REPORT_RESULT
} robot_auto_scan_action_type_t;

typedef enum {
    ROBOT_AUTO_SCAN_NO_CANDIDATE = 0,
    ROBOT_AUTO_SCAN_CANDIDATE_LEFT,
    ROBOT_AUTO_SCAN_CANDIDATE_RIGHT
} robot_auto_scan_candidate_t;

typedef struct {
    robot_auto_scan_stage_t stage;
    uint16_t pulse_us;
    uint16_t right_cm_x10;
    uint16_t left_cm_x10;
    uint8_t right_valid;
    uint8_t left_valid;
    uint8_t obstacle_streak;
    uint8_t clear_streak;
    uint8_t settle_ticks;
} robot_auto_scan_t;

typedef struct {
    robot_auto_scan_action_type_t type;
    uint16_t pulse_us;
} robot_auto_scan_action_t;

static inline void robot_auto_scan_reset(robot_auto_scan_t *s)
{
    s->stage = ROBOT_AUTO_SCAN_IDLE;
    s->pulse_us = ROBOT_AUTO_SCAN_CENTRE_US;
    s->right_cm_x10 = 0U;
    s->left_cm_x10 = 0U;
    s->right_valid = 0U;
    s->left_valid = 0U;
    s->obstacle_streak = 0U;
    s->clear_streak = 0U;
    s->settle_ticks = 0U;
}

/* Returns 1 only on the second consecutive valid front-obstacle reading.
 * Re-arm the one-shot scan only after TWO consecutive clear front readings.
 */
static inline int robot_auto_scan_on_front(
    robot_auto_scan_t *s, robot_auto_forward_probe_status_t front)
{
    if (s->stage == ROBOT_AUTO_SCAN_WAIT_CLEAR) {
        if (front == ROBOT_AUTO_FORWARD_CLEAR) {
            if (++s->clear_streak >= 2U) robot_auto_scan_reset(s);
        } else s->clear_streak = 0U;
        return 0;
    }
    if (s->stage != ROBOT_AUTO_SCAN_IDLE) return 0;
    if (front != ROBOT_AUTO_FORWARD_OBSTACLE) {
        s->obstacle_streak = 0U;
        return 0;
    }
    if (++s->obstacle_streak < 2U) return 0;
    s->stage = ROBOT_AUTO_SCAN_MOVE_RIGHT;
    s->right_valid = 0U;
    s->left_valid = 0U;
    s->obstacle_streak = 0U;
    return 1;
}

static inline int robot_auto_scan_busy(const robot_auto_scan_t *s)
{
    return s->stage > ROBOT_AUTO_SCAN_IDLE &&
           s->stage < ROBOT_AUTO_SCAN_WAIT_CLEAR;
}

static inline void robot_auto_scan_fault(robot_auto_scan_t *s)
{
    /* Never restart on a persistent obstacle after a hardware error. */
    s->stage = ROBOT_AUTO_SCAN_WAIT_CLEAR;
    s->clear_streak = 0U;
}

static inline robot_auto_scan_action_t robot_auto_scan_tick(robot_auto_scan_t *s)
{
    robot_auto_scan_action_t action = {ROBOT_AUTO_SCAN_NO_ACTION, 0U};
    uint16_t target = 0U;
    robot_auto_scan_stage_t settle = ROBOT_AUTO_SCAN_IDLE;
    if (s->stage == ROBOT_AUTO_SCAN_MOVE_RIGHT) {
        target = ROBOT_AUTO_SCAN_RIGHT_US;
        settle = ROBOT_AUTO_SCAN_SETTLE_RIGHT;
    } else if (s->stage == ROBOT_AUTO_SCAN_MOVE_LEFT) {
        target = ROBOT_AUTO_SCAN_LEFT_US;
        settle = ROBOT_AUTO_SCAN_SETTLE_LEFT;
    } else if (s->stage == ROBOT_AUTO_SCAN_MOVE_CENTRE) {
        target = ROBOT_AUTO_SCAN_CENTRE_US;
        settle = ROBOT_AUTO_SCAN_SETTLE_CENTRE;
    }
    if (settle != ROBOT_AUTO_SCAN_IDLE) {
        if (s->pulse_us != target) {
            uint16_t next;
            if (s->pulse_us < target) {
                next = (uint16_t)(s->pulse_us + ROBOT_AUTO_SCAN_STEP_US);
                if (next > target) next = target;
            } else {
                next = (uint16_t)(s->pulse_us - ROBOT_AUTO_SCAN_STEP_US);
                if (next < target) next = target;
            }
            s->pulse_us = next;
            action.type = ROBOT_AUTO_SCAN_WRITE_PULSE;
            action.pulse_us = next;
        } else {
            s->stage = settle;
            s->settle_ticks = ROBOT_AUTO_SCAN_SETTLE_TICKS;
        }
    } else if (s->stage == ROBOT_AUTO_SCAN_SETTLE_RIGHT ||
               s->stage == ROBOT_AUTO_SCAN_SETTLE_LEFT ||
               s->stage == ROBOT_AUTO_SCAN_SETTLE_CENTRE) {
        if (s->settle_ticks != 0U) --s->settle_ticks;
        else if (s->stage == ROBOT_AUTO_SCAN_SETTLE_RIGHT)
            s->stage = ROBOT_AUTO_SCAN_READ_RIGHT;
        else if (s->stage == ROBOT_AUTO_SCAN_SETTLE_LEFT)
            s->stage = ROBOT_AUTO_SCAN_READ_LEFT;
        else s->stage = ROBOT_AUTO_SCAN_REPORT;
    } else if (s->stage == ROBOT_AUTO_SCAN_READ_RIGHT) {
        action.type = ROBOT_AUTO_SCAN_TAKE_RIGHT;
    } else if (s->stage == ROBOT_AUTO_SCAN_READ_LEFT) {
        action.type = ROBOT_AUTO_SCAN_TAKE_LEFT;
    } else if (s->stage == ROBOT_AUTO_SCAN_REPORT) {
        action.type = ROBOT_AUTO_SCAN_REPORT_RESULT;
        s->stage = ROBOT_AUTO_SCAN_WAIT_CLEAR;
        s->clear_streak = 0U;
    }
    return action;
}

static inline void robot_auto_scan_record_side(
    robot_auto_scan_t *s, int read_ok, int valid, uint16_t cm_x10)
{
    int good = robot_auto_forward_probe_classify((uint8_t)read_ok,
          (uint8_t)valid, cm_x10) != ROBOT_AUTO_FORWARD_INVALID;
    if (s->stage == ROBOT_AUTO_SCAN_READ_RIGHT) {
        s->right_valid = good ? 1U : 0U;
        s->right_cm_x10 = good ? cm_x10 : 0U;
        s->stage = ROBOT_AUTO_SCAN_MOVE_LEFT;
    } else if (s->stage == ROBOT_AUTO_SCAN_READ_LEFT) {
        s->left_valid = good ? 1U : 0U;
        s->left_cm_x10 = good ? cm_x10 : 0U;
        s->stage = ROBOT_AUTO_SCAN_MOVE_CENTRE;
    }
}

/* Mirrors Buddy 5's cautious coarse preference: both sides must be valid,
 * selected side >=30cm and >=20cm farther than opposite side. No default.
 */
static inline robot_auto_scan_candidate_t robot_auto_scan_candidate(
    const robot_auto_scan_t *s)
{
    if (!s->left_valid || !s->right_valid) return ROBOT_AUTO_SCAN_NO_CANDIDATE;
    if (s->left_cm_x10 >= ROBOT_AUTO_SCAN_FAR_CM_X10 &&
        s->left_cm_x10 >= (uint32_t)s->right_cm_x10 +
                          ROBOT_AUTO_SCAN_ADVANTAGE_CM_X10)
        return ROBOT_AUTO_SCAN_CANDIDATE_LEFT;
    if (s->right_cm_x10 >= ROBOT_AUTO_SCAN_FAR_CM_X10 &&
        s->right_cm_x10 >= (uint32_t)s->left_cm_x10 +
                           ROBOT_AUTO_SCAN_ADVANTAGE_CM_X10)
        return ROBOT_AUTO_SCAN_CANDIDATE_RIGHT;
    return ROBOT_AUTO_SCAN_NO_CANDIDATE;
}
#endif
