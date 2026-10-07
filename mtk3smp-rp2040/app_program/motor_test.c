#include <tk/tkernel.h>
#include <tm/tmonitor.h>

#include "motor_test.h"
#include "motor.h"
#include "motion_control.h"
#include "encoder.h"

static void motor_test_print_distance_cm(float distance_cm)
{
    INT whole;
    INT frac;

    whole = (INT)distance_cm;
    frac = (INT)((distance_cm - (float)whole) * 100.0f);

    if (frac < 0)
    {
        frac = -frac;
    }

    tm_printf("%d.%02d", whole, frac);
}

static void motor_test_wait_for_motion_complete(void)
{
    while (motion_is_busy() == true)
    {
        motion_update();
        tk_dly_tsk(10);
    }
}

static void motor_test_print_turn_result(const char *p_name, float target_angle_deg)
{
    tm_printf("%s complete.\n", p_name);
    tm_printf("Target angle        = %d deg\n", (INT)target_angle_deg);
    tm_printf("Measured distance   = ");
    motor_test_print_distance_cm(motion_get_distance_cm());
    tm_printf(" cm\n");
    tm_printf("Left ticks          = %ld\n", (long)motion_get_left_ticks());
    tm_printf("Right ticks         = %ld\n", (long)motion_get_right_ticks());
    tm_printf("State               = %d\n", motion_get_state());
}

static void motor_test_run_left_turn(float angle_deg)
{
    motion_status_t status;

    tm_printf("\n================================\n");
    tm_printf("LEFT TURN TEST: %d deg\n", (INT)angle_deg);
    tm_printf("================================\n");

    status = turn_left(angle_deg);

    if (status != MOTION_OK)
    {
        tm_printf("turn_left failed: %d\n", status);
        return;
    }

    motor_test_wait_for_motion_complete();
    motor_test_print_turn_result("Left turn", angle_deg);

    tm_printf("Measure the real turn angle now.\n");
    tk_dly_tsk(4000);
}

static void motor_test_run_right_turn(float angle_deg)
{
    motion_status_t status;

    tm_printf("\n================================\n");
    tm_printf("RIGHT TURN TEST: %d deg\n", (INT)angle_deg);
    tm_printf("================================\n");

    status = turn_right(angle_deg);

    if (status != MOTION_OK)
    {
        tm_printf("turn_right failed: %d\n", status);
        return;
    }

    motor_test_wait_for_motion_complete();
    motor_test_print_turn_result("Right turn", angle_deg);

    tm_printf("Measure the real turn angle now.\n");
    tk_dly_tsk(4000);
}

void motor_test_task(INT start_code, void *p_context)
{
    ER err;

    (void)start_code;
    (void)p_context;

    tm_printf("\n====================================\n");
    tm_printf("motor_test_task started\n");
    tm_printf("Turn calibration test active\n");
    tm_printf("Straight-line calibration kept fixed\n");
    tm_printf("====================================\n");

    err = motor_init();
    if (err != E_OK)
    {
        tm_printf("motor_init failed: %d\n", err);
        tk_ext_tsk();
    }

    err = encoder_init();
    if (err != E_OK)
    {
        tm_printf("encoder_init failed: %d\n", err);
        tk_ext_tsk();
    }

    motion_init();
    motion_set_base_speed(5.0f);

    tk_dly_tsk(1000);

    while (1)
    {
        motor_test_run_left_turn(90.0f);
        motor_test_run_left_turn(90.0f);
        motor_test_run_left_turn(90.0f);

        motor_test_run_right_turn(90.0f);
        motor_test_run_right_turn(90.0f);
        motor_test_run_right_turn(90.0f);

        tm_printf("\nTurn calibration cycle complete.\n");
        tm_printf("Restarting in 5 seconds.\n");

        tk_dly_tsk(5000);
    }
}