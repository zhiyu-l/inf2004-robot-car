#include <assert.h>
#include <stdio.h>
#include "../../../app_program/auto/robot_auto_forward_probe.h"
#include "../../../app_program/auto/robot_auto_gate.h"
int main(void)
{
    robot_auto_gate_t gate;
    unsigned int ticket;
    assert(robot_auto_forward_probe_classify(0,1,100)==ROBOT_AUTO_FORWARD_INVALID);
    assert(robot_auto_forward_probe_classify(1,0,100)==ROBOT_AUTO_FORWARD_INVALID);
    assert(robot_auto_forward_probe_classify(1,1,0)==ROBOT_AUTO_FORWARD_INVALID);
    assert(robot_auto_forward_probe_classify(1,1,19)==ROBOT_AUTO_FORWARD_INVALID);
    assert(robot_auto_forward_probe_classify(1,1,4001)==ROBOT_AUTO_FORWARD_INVALID);
    assert(robot_auto_forward_probe_classify(1,1,4000)==ROBOT_AUTO_FORWARD_INVALID);
    assert(robot_auto_forward_probe_classify(1,1,20)==ROBOT_AUTO_FORWARD_OBSTACLE);
    assert(robot_auto_forward_probe_classify(1,1,199)==ROBOT_AUTO_FORWARD_OBSTACLE);
    assert(robot_auto_forward_probe_classify(1,1,200)==ROBOT_AUTO_FORWARD_CLEAR);
    assert(robot_auto_forward_probe_classify(1,1,450)==ROBOT_AUTO_FORWARD_CLEAR);
    robot_auto_gate_init(&gate);
    robot_auto_gate_set(&gate, 1);
    ticket=gate.generation;
    assert(robot_auto_gate_ticket_valid(&gate,(uint16_t)ticket));
    robot_auto_gate_set(&gate, 0);
    assert(!robot_auto_gate_ticket_valid(&gate,(uint16_t)ticket));
    puts("PASS: Phase 9A ultrasonic classification, fail-closed, stale session");
    return 0;
}
