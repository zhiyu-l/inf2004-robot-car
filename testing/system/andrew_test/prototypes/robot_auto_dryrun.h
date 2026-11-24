/* Phase 5B: non-motor AUTO session simulation. NOT autonomous motion.
 * Only the Wi-Fi command task owns and updates this state: no shared races.
 * The actual bench routines remain disconnected from motor execution.
 */
#ifndef ROBOT_AUTO_DRYRUN_H
#define ROBOT_AUTO_DRYRUN_H

#include <stdint.h>
#include "../../../../app_program/control/robot_mode_sm.h"

typedef struct {
    uint16_t ticks;
    uint8_t active;
    uint8_t cancelled;
} robot_auto_dryrun_t;

static inline void robot_auto_dryrun_init(robot_auto_dryrun_t *s)
{
    s->ticks = 0U;
    s->active = 0U;
    s->cancelled = 0U;
}

static inline void robot_auto_dryrun_cancel(robot_auto_dryrun_t *s)
{
    if (s->active) s->cancelled = 1U;
    s->active = 0U;
}

/* Called after STOP has succeeded and owner transfer has completed. */
static inline int robot_auto_dryrun_begin(robot_auto_dryrun_t *s,
                                          const ROBOT_MODE_SM *owner,
                                          int stopped, int link_connected)
{
    if (!stopped || !link_connected || !owner ||
        !robot_mode_auto_allowed(owner)) return 0;
    s->ticks = 0U;
    s->cancelled = 0U;
    s->active = 1U;
    return 1;
}

/* No motor commands. Only advances while AUTO is still selected and safe. */
static inline int robot_auto_dryrun_tick(robot_auto_dryrun_t *s,
                                         const ROBOT_MODE_SM *owner,
                                         int stopped, int link_connected,
                                         int motor_fault)
{
    if (!s->active) return 0;
    if (!stopped || !link_connected || motor_fault || !owner ||
        !robot_mode_auto_allowed(owner)) {
        robot_auto_dryrun_cancel(s);
        return 0;
    }
    if (s->ticks < UINT16_MAX) s->ticks++;
    return 1;
}

#endif
