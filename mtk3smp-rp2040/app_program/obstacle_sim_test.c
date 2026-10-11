#include <tk/tkernel.h>
#include <tm/tmonitor.h>

#include "obstacle_scan.h"
#include "obstacle_sim_test.h"

static void print_distance(float distance_cm)
{
    INT whole;
    INT fraction;

    whole = (INT)distance_cm;
    fraction = (INT)((distance_cm - (float)whole) * 10.0f);
    tm_printf((UB *)"%d.%d", whole, fraction);
}

static void print_profile(
    const char *name,
    float left_distance_cm,
    float centre_distance_cm,
    float right_distance_cm
)
{
    obstacle_profile_t profile;
    obstacle_profile_status_t status;
    const char *decision;

    status = obstacle_scan_profile_from_readings(
        left_distance_cm,
        centre_distance_cm,
        right_distance_cm,
        &profile
    );

    tm_printf((UB *)"\nScenario: %s\n", (UB *)name);
    tm_printf((UB *)"left=");
    print_distance(left_distance_cm);
    tm_printf((UB *)" cm centre=");
    print_distance(centre_distance_cm);
    tm_printf((UB *)" cm right=");
    print_distance(right_distance_cm);
    tm_printf((UB *)" cm\n");

    if (status != OBSTACLE_PROFILE_OK)
    {
        tm_printf((UB *)"profile invalid -> SAFE_STOP\n");
        return;
    }

    if (!profile.obstacle_detected)
    {
        decision = "NO_OBSTACLE";
    }
    else if (!profile.safe_to_bypass)
    {
        decision = "SAFE_STOP";
    }
    else if (profile.recommended_direction == OBSTACLE_DIRECTION_LEFT)
    {
        decision = "BYPASS_LEFT";
    }
    else
    {
        decision = "BYPASS_RIGHT";
    }

    tm_printf((UB *)"obstacle=%d safe=%d decision=%s\n",
              profile.obstacle_detected,
              profile.safe_to_bypass,
              (UB *)decision);
}

EXPORT void obstacle_sim_test_task(INT start_code, void *p_context)
{
    (void)start_code;
    (void)p_context;

    obstacle_scan_init();
    tm_printf((UB *)"obstacle simulation test started\n");

    while (1)
    {
        print_profile("left clear", 45.0f, 18.0f, 38.0f);
        print_profile("right clear", 20.0f, 18.0f, 42.0f);
        print_profile("both blocked", 20.0f, 18.0f, 22.0f);
        print_profile("no obstacle", 40.0f, 60.0f, 35.0f);
        print_profile("invalid reading", 0.0f, 18.0f, 40.0f);
        tk_dly_tsk(5000);
    }
}
