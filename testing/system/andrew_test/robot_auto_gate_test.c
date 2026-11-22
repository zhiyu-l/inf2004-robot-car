#include <assert.h>
#include <stdio.h>
#include "../../../app_program/auto/robot_auto_gate.h"

int main(void)
{
    robot_auto_gate_t s;
    uint16_t first, second;
    robot_auto_gate_init(&s);
    assert(!s.enabled);
    robot_auto_gate_set(&s, 0);
    assert(s.generation == 0);
    robot_auto_gate_set(&s, 1);
    assert(s.enabled);
    first = s.generation;
    assert(robot_auto_gate_ticket_valid(&s, first));
    robot_auto_gate_set(&s, 1);  /* repeated publish cannot restart session */
    assert(s.generation == first);
    robot_auto_gate_set(&s, 0);  /* STOP / ESTOP / switch / Wi-Fi loss */
    assert(!robot_auto_gate_ticket_valid(&s, first));
    robot_auto_gate_set(&s, 1);  /* re-entry gets a new session */
    second = s.generation;
    assert(second != first);
    assert(!robot_auto_gate_ticket_valid(&s, first));
    assert(robot_auto_gate_ticket_valid(&s, second));
    robot_auto_gate_set(&s, 0);
    assert(!robot_auto_gate_ticket_valid(&s, second));
    puts("PASS: AUTO worker gate, revocation, stale ticket, re-entry");
    return 0;
}
