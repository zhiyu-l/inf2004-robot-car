/* Robot controller ownership state machine.
 * Pure C helpers: no GPIO, Wi-Fi, RTOS or motor calls here.
 * Robot code MUST stop motors successfully before calling switch_completed().
 */
#ifndef ROBOT_MODE_SM_H
#define ROBOT_MODE_SM_H

#include <stdint.h>

typedef enum {
    ROBOT_OWNER_NONE = 0,
    ROBOT_OWNER_MANUAL = 1,
    ROBOT_OWNER_AUTO = 2
} ROBOT_OWNER;

typedef struct {
    uint8_t active        : 2;
    uint8_t pending       : 2;
    uint8_t armed         : 1;
    uint8_t switching     : 1;
    uint8_t estop_latched : 1;
} ROBOT_MODE_SM;

typedef char robot_mode_sm_size_check[
    (sizeof(ROBOT_MODE_SM) == 1) ? 1 : -1
];

static inline void robot_mode_init(ROBOT_MODE_SM *sm)
{
    sm->active = ROBOT_OWNER_MANUAL; /* preserve existing startup behaviour */
    sm->pending = ROBOT_OWNER_NONE;
    sm->armed = 0U;
    sm->switching = 0U;
    sm->estop_latched = 0U;
}

/* Request ownership change; motor commands are denied immediately.
 * Returns 1 if a stop/transition is required, 0 otherwise. */
static inline int robot_mode_request(ROBOT_MODE_SM *sm, ROBOT_OWNER next)
{
    if (sm->estop_latched ||
        (next != ROBOT_OWNER_MANUAL && next != ROBOT_OWNER_AUTO))
        return 0;

    if (!sm->switching && sm->active == next)
        return 0;

    sm->active = ROBOT_OWNER_NONE;
    sm->pending = next;
    sm->armed = 0U;
    sm->switching = 1U;
    return 1;
}

/* Call ONLY after motor_stop_all() has returned E_OK. */
static inline int robot_mode_switch_completed(ROBOT_MODE_SM *sm)
{
    if (!sm->switching || sm->estop_latched)
        return 0;
    sm->active = sm->pending;
    sm->pending = ROBOT_OWNER_NONE;
    sm->switching = 0U;
    return 1;
}

static inline void robot_mode_disarm(ROBOT_MODE_SM *sm)
{
    sm->armed = 0U;
}

static inline int robot_mode_arm_manual(ROBOT_MODE_SM *sm)
{
    if (sm->estop_latched || sm->switching ||
        sm->active != ROBOT_OWNER_MANUAL)
        return 0;
    sm->armed = 1U;
    return 1;
}

/* AUTO must be armed explicitly AFTER ownership is selected and motors
 * have been stopped. Never use the MANUAL START command to arm AUTO. */
static inline int robot_mode_arm_auto(ROBOT_MODE_SM *sm)
{
    if (sm->estop_latched || sm->switching || sm->armed ||
        sm->active != ROBOT_OWNER_AUTO)
        return 0;
    sm->armed = 1U;
    return 1;
}

static inline int robot_mode_manual_allowed(const ROBOT_MODE_SM *sm)
{
    return sm->active == ROBOT_OWNER_MANUAL && sm->armed &&
           !sm->switching && !sm->estop_latched;
}

static inline int robot_mode_auto_allowed(const ROBOT_MODE_SM *sm)
{
    return sm->active == ROBOT_OWNER_AUTO && sm->armed &&
           !sm->switching && !sm->estop_latched;
}

static inline void robot_mode_estop(ROBOT_MODE_SM *sm)
{
    sm->estop_latched = 1U;
    sm->armed = 0U;
    sm->switching = 0U;
    sm->active = ROBOT_OWNER_NONE;
    sm->pending = ROBOT_OWNER_NONE;
}

#endif /* ROBOT_MODE_SM_H */
