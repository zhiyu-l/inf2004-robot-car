#include <assert.h>
#include <stdio.h>
#include "../../../app_program/auto/robot_auto_side_scan.h"
#include "../../../app_program/auto/robot_auto_gate.h"

static robot_auto_scan_action_t until_action(
    robot_auto_scan_t *s, robot_auto_scan_action_type_t want)
{
    int i;
    for (i = 0; i < 150; ++i) {
        robot_auto_scan_action_t a = robot_auto_scan_tick(s);
        if (a.type == ROBOT_AUTO_SCAN_WRITE_PULSE) {
            assert(a.pulse_us >= ROBOT_AUTO_SCAN_RIGHT_US);
            assert(a.pulse_us <= ROBOT_AUTO_SCAN_LEFT_US);
        }
        if (a.type == want) return a;
    }
    assert(!"scan failed to progress");
    return (robot_auto_scan_action_t){ROBOT_AUTO_SCAN_NO_ACTION,0U};
}

int main(void)
{
    robot_auto_scan_t s;
    robot_auto_gate_t gate;
    uint16_t ticket;
    robot_auto_scan_action_t a;
    robot_auto_scan_reset(&s);
    assert(!robot_auto_scan_on_front(&s, ROBOT_AUTO_FORWARD_OBSTACLE));
    assert(!robot_auto_scan_on_front(&s, ROBOT_AUTO_FORWARD_INVALID));
    assert(!robot_auto_scan_on_front(&s, ROBOT_AUTO_FORWARD_OBSTACLE));
    assert(robot_auto_scan_on_front(&s, ROBOT_AUTO_FORWARD_OBSTACLE));
    assert(robot_auto_scan_busy(&s));
    a=until_action(&s,ROBOT_AUTO_SCAN_TAKE_RIGHT);
    assert(a.type==ROBOT_AUTO_SCAN_TAKE_RIGHT);
    assert(s.pulse_us==1400U);
    robot_auto_scan_record_side(&s,1,1,100U); /* right obstructed at 10cm */
    until_action(&s,ROBOT_AUTO_SCAN_TAKE_LEFT);
    assert(s.pulse_us==1800U);
    robot_auto_scan_record_side(&s,1,1,600U); /* left clear at 60cm */
    until_action(&s,ROBOT_AUTO_SCAN_REPORT_RESULT);
    assert(s.pulse_us==1600U);
    assert(robot_auto_scan_candidate(&s)==ROBOT_AUTO_SCAN_CANDIDATE_LEFT);
    assert(!robot_auto_scan_busy(&s));
    /* One scan per obstruction; wait for 2 real clear samples. */
    assert(!robot_auto_scan_on_front(&s, ROBOT_AUTO_FORWARD_OBSTACLE));
    assert(!robot_auto_scan_on_front(&s, ROBOT_AUTO_FORWARD_CLEAR));
    assert(!robot_auto_scan_on_front(&s, ROBOT_AUTO_FORWARD_INVALID));
    assert(!robot_auto_scan_on_front(&s, ROBOT_AUTO_FORWARD_CLEAR));
    assert(!robot_auto_scan_on_front(&s, ROBOT_AUTO_FORWARD_CLEAR));
    assert(s.stage==ROBOT_AUTO_SCAN_IDLE);
    assert(!robot_auto_scan_on_front(&s, ROBOT_AUTO_FORWARD_OBSTACLE));
    assert(robot_auto_scan_on_front(&s, ROBOT_AUTO_FORWARD_OBSTACLE));
    until_action(&s,ROBOT_AUTO_SCAN_TAKE_RIGHT);
    robot_auto_scan_record_side(&s,1,1,500U);
    until_action(&s,ROBOT_AUTO_SCAN_TAKE_LEFT);
    robot_auto_scan_record_side(&s,1,1,600U);
    until_action(&s,ROBOT_AUTO_SCAN_REPORT_RESULT);
    assert(robot_auto_scan_candidate(&s)==ROBOT_AUTO_SCAN_NO_CANDIDATE); /* <20cm difference */
    robot_auto_scan_reset(&s);
    assert(!robot_auto_scan_on_front(&s,ROBOT_AUTO_FORWARD_OBSTACLE));
    assert(robot_auto_scan_on_front(&s,ROBOT_AUTO_FORWARD_OBSTACLE));
    until_action(&s,ROBOT_AUTO_SCAN_TAKE_RIGHT);
    robot_auto_scan_record_side(&s,1,1,4000U); /* clamped over-range */
    until_action(&s,ROBOT_AUTO_SCAN_TAKE_LEFT);
    robot_auto_scan_record_side(&s,1,1,100U);
    until_action(&s,ROBOT_AUTO_SCAN_REPORT_RESULT);
    assert(robot_auto_scan_candidate(&s)==ROBOT_AUTO_SCAN_NO_CANDIDATE);
    robot_auto_scan_reset(&s);
    assert(!robot_auto_scan_on_front(&s,ROBOT_AUTO_FORWARD_OBSTACLE));
    assert(robot_auto_scan_on_front(&s,ROBOT_AUTO_FORWARD_OBSTACLE));
    a=robot_auto_scan_tick(&s);
    assert(a.type==ROBOT_AUTO_SCAN_WRITE_PULSE);
    robot_auto_scan_reset(&s); /* STOP: no more servo or sonar actions */
    for(int i=0;i<50;i++)
        assert(robot_auto_scan_tick(&s).type==ROBOT_AUTO_SCAN_NO_ACTION);
    robot_auto_gate_init(&gate);
    robot_auto_gate_set(&gate,1);
    ticket=gate.generation;
    robot_auto_gate_set(&gate,0);
    assert(!robot_auto_gate_ticket_valid(&gate,ticket));
    puts("PASS: Phase 9B servo scan state machine, sides, fail-closed, cancel");
    return 0;
}
