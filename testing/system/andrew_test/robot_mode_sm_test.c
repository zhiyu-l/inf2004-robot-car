/* Laptop/WSL log-only state machine test. No motor driver involved. */
#include <assert.h>
#include <stdio.h>
#include "../../../app_program/control/robot_mode_sm.h"

int main(void)
{
    ROBOT_MODE_SM sm;
    robot_mode_init(&sm);
    assert(sm.active == ROBOT_OWNER_MANUAL && !sm.armed);
    assert(!robot_mode_manual_allowed(&sm));
    puts("[PASS] Boot: MANUAL selected but disarmed");

    assert(robot_mode_arm_manual(&sm));
    assert(robot_mode_manual_allowed(&sm));
    puts("[PASS] START arms MANUAL");

    assert(robot_mode_request(&sm, ROBOT_OWNER_AUTO));
    assert(sm.switching && !robot_mode_manual_allowed(&sm));
    assert(!robot_mode_auto_allowed(&sm));
    puts("[PASS] AUTO requested: both owners disabled until stop confirmed");

    /* Simulates a successful motor_stop_all() return. */
    assert(robot_mode_switch_completed(&sm));
    assert(sm.active == ROBOT_OWNER_AUTO && !sm.armed);
    assert(!robot_mode_arm_manual(&sm));
    assert(!robot_mode_auto_allowed(&sm));
    assert(robot_mode_arm_auto(&sm));
    assert(robot_mode_auto_allowed(&sm));
    assert(!robot_mode_manual_allowed(&sm));
    assert(!robot_mode_arm_auto(&sm)); /* cannot re-arm an active session */
    puts("[PASS] AUTO selected: manual START rejected; explicit AUTO arm required");

    assert(robot_mode_request(&sm, ROBOT_OWNER_MANUAL));
    assert(!robot_mode_manual_allowed(&sm));
    assert(robot_mode_switch_completed(&sm));
    assert(!robot_mode_manual_allowed(&sm));
    assert(robot_mode_arm_manual(&sm));
    puts("[PASS] Back to MANUAL: requires new START");

    robot_mode_disarm(&sm);
    assert(!robot_mode_manual_allowed(&sm));
    puts("[PASS] STOP / Wi-Fi loss disarms");

    robot_mode_estop(&sm);
    assert(!robot_mode_arm_manual(&sm));
    assert(!robot_mode_request(&sm, ROBOT_OWNER_AUTO));
    puts("[PASS] ESTOP latched: restart/mode changes blocked");

    puts("All mode-state tests passed (no physical motors tested).");
    return 0;
}
