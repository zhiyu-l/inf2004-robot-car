/* Phase 8C: host-only authorization test, no motor hardware touched. */
#include <assert.h>
#include <stdio.h>
#include "../../../app_program/control/robot_mode_sm.h"
#include "../../../app_program/auto/robot_auto_gate.h"
#include "../../../app_program/auto/robot_auto_dryrun.h"

int main(void)
{
    ROBOT_MODE_SM sm;
    robot_auto_gate_t gate;
    robot_auto_dryrun_t dryrun;
    uint16_t ticket;
    robot_mode_init(&sm);
    robot_auto_gate_init(&gate);
    robot_auto_dryrun_init(&dryrun);

    /* Selection never implies permission to run AUTO. */
    assert(!robot_mode_arm_auto(&sm));
    assert(robot_mode_request(&sm, ROBOT_OWNER_AUTO));
    assert(!robot_mode_arm_auto(&sm)); /* motor_stop_all not confirmed */
    assert(robot_mode_switch_completed(&sm));
    assert(!robot_mode_auto_allowed(&sm));
    assert(!robot_auto_dryrun_begin(&dryrun, &sm, 1, 1));
    robot_auto_gate_set(&gate, robot_mode_auto_allowed(&sm));
    assert(!gate.enabled);

    /* After a successful motor stop, a separate arm request is required. */
    assert(robot_mode_arm_auto(&sm));
    assert(robot_mode_auto_allowed(&sm));
    assert(!robot_mode_manual_allowed(&sm));
    assert(!robot_mode_arm_manual(&sm));
    assert(!robot_mode_arm_auto(&sm));
    assert(robot_auto_dryrun_begin(&dryrun, &sm, 1, 1));
    robot_auto_gate_set(&gate, robot_mode_auto_allowed(&sm));
    ticket = gate.generation;
    assert(robot_auto_gate_ticket_valid(&gate, ticket));

    /* STOP revokes both the authorization and worker session. */
    robot_mode_disarm(&sm);
    assert(!robot_auto_dryrun_tick(&dryrun, &sm, 1, 1, 0));
    robot_auto_gate_set(&gate, robot_mode_auto_allowed(&sm));
    assert(!robot_auto_gate_ticket_valid(&gate, ticket));
    assert(!robot_mode_auto_allowed(&sm));
    assert(robot_mode_arm_auto(&sm)); /* fresh explicit arm after STOP */
    assert(robot_auto_dryrun_begin(&dryrun, &sm, 1, 1));

    /* Returning to MANUAL revokes AUTO; MANUAL remains disarmed. */
    assert(robot_mode_request(&sm, ROBOT_OWNER_MANUAL));
    assert(!robot_mode_auto_allowed(&sm));
    assert(!robot_auto_dryrun_tick(&dryrun, &sm, 1, 1, 0));
    assert(robot_mode_switch_completed(&sm));
    assert(!robot_mode_manual_allowed(&sm));
    assert(!robot_mode_arm_auto(&sm));

    /* ESTOP blocks all future arming until a deliberate reset. */
    assert(robot_mode_request(&sm, ROBOT_OWNER_AUTO));
    assert(robot_mode_switch_completed(&sm));
    assert(robot_mode_arm_auto(&sm));
    robot_mode_estop(&sm);
    assert(!robot_mode_auto_allowed(&sm));
    assert(!robot_mode_arm_auto(&sm));
    assert(!robot_mode_arm_manual(&sm));
    assert(!robot_mode_request(&sm, ROBOT_OWNER_MANUAL));

    puts("PASS: Phase 8C AUTO select, explicit arm, STOP, MANUAL lockout, switch, ESTOP");
    return 0;
}
