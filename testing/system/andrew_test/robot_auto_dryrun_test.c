#include <assert.h>
#include <stdio.h>
#include "../../../app_program/auto/robot_auto_dryrun.h"

static void select_auto(ROBOT_MODE_SM *sm)
{
    robot_mode_init(sm);
    assert(robot_mode_request(sm, ROBOT_OWNER_AUTO));
    assert(robot_mode_switch_completed(sm));
}
int main(void)
{
    ROBOT_MODE_SM sm;
    robot_auto_dryrun_t d;
    robot_mode_init(&sm);
    robot_auto_dryrun_init(&d);
    assert(!robot_auto_dryrun_begin(&d,&sm,1,1));
    select_auto(&sm);
    assert(!robot_auto_dryrun_begin(&d,&sm,0,1));
    assert(!robot_auto_dryrun_begin(&d,&sm,1,0));
    assert(!robot_auto_dryrun_begin(&d,&sm,1,1)); /* selected != armed */
    assert(robot_mode_arm_auto(&sm));
    assert(robot_auto_dryrun_begin(&d,&sm,1,1));
    for (int i=0;i<50;i++) assert(robot_auto_dryrun_tick(&d,&sm,1,1,0));
    assert(d.ticks==50 && d.active);
    assert(!robot_auto_dryrun_tick(&d,&sm,1,0,0));
    assert(!d.active && d.cancelled);
    robot_mode_disarm(&sm); /* Wi-Fi loss revokes AUTO authorization */
    assert(!robot_auto_dryrun_begin(&d,&sm,1,1));
    assert(robot_mode_arm_auto(&sm));
    assert(robot_auto_dryrun_begin(&d,&sm,1,1));
    assert(d.ticks==0 && !d.cancelled);
    assert(robot_mode_request(&sm,ROBOT_OWNER_MANUAL));
    assert(!robot_auto_dryrun_tick(&d,&sm,1,1,0));
    assert(d.cancelled);
    assert(robot_mode_switch_completed(&sm));
    assert(!robot_auto_dryrun_begin(&d,&sm,1,1));
    select_auto(&sm);
    assert(!robot_auto_dryrun_begin(&d,&sm,1,1));
    assert(robot_mode_arm_auto(&sm));
    assert(robot_auto_dryrun_begin(&d,&sm,1,1));
    robot_mode_estop(&sm);
    assert(!robot_auto_dryrun_tick(&d,&sm,1,1,0));
    assert(d.cancelled);
    select_auto(&sm);
    assert(robot_mode_arm_auto(&sm));
    assert(robot_auto_dryrun_begin(&d,&sm,1,1));
    robot_mode_disarm(&sm); /* motor fault revokes armed permission */
    assert(!robot_auto_dryrun_tick(&d,&sm,1,1,1));
    assert(d.cancelled);
    puts("PASS: AUTO dry-run gate, stop-before-start, link loss, switch, re-entry, ESTOP, motor fault");
    return 0;
}
