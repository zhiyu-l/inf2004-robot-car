/* Phase 5C: pure C authorization ticket for a LOG-ONLY AUTO worker.
 * For firmware, caller MUST hold the µT-Kernel mutex while accessing it.
 * Not a permission to move motors. Generation prevents replaying stale tickets.
 */
#ifndef ROBOT_AUTO_GATE_H
#define ROBOT_AUTO_GATE_H
#include <stdint.h>

typedef struct {
    uint16_t generation;
    uint8_t enabled : 1;
} robot_auto_gate_t;

static inline void robot_auto_gate_init(robot_auto_gate_t *s)
{
    s->generation = 0U;
    s->enabled = 0U;
}

static inline void robot_auto_gate_set(robot_auto_gate_t *s, int enable)
{
    uint8_t desired = enable ? 1U : 0U;
    if (s->enabled != desired) {
        s->generation = (uint16_t)(s->generation + 1U);
        s->enabled = desired;
    }
}

static inline int robot_auto_gate_ticket_valid(
    const robot_auto_gate_t *s, uint16_t ticket)
{
    return s->enabled && s->generation == ticket;
}
#endif
