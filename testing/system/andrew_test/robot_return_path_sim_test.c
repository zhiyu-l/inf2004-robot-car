/*
 * Model-based host test of the existing app_main.c bench maneuver sequence.
 * NOT compiled from Pico firmware; does NOT validate live scan, encoders,
 * motor dynamics, heading correction, or runtime mode integration.
 *
 * app_main.c sequence mirrored here:
 *   offset turn -> offset forward -> offset counterturn
 *   bounded forward clearance -> two clear stopped scans after verification
 *   return turn -> return forward -> return counterturn -> STOP
 *
 * Geometry uses point-centre pose with obstacle expanded by robot radius.
 */
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>

typedef struct { double x, y, heading_deg; bool stopped; } Pose;
typedef struct { double min_x, max_x, min_y, max_y; } Obstacle;
typedef struct {
    double turn_deg, offset_cm, clearance_cm, return_cm;
    int side;  /* +1 = left, -1 = right */
    int clear_scans_after_verification;
    bool forward_path_clear;
    bool motor_fault;
} Scenario;
typedef enum {
    SIM_REJOIN_OK, SIM_STOP_NO_CLEARANCE, SIM_STOP_COLLISION,
    SIM_STOP_MOTION_FAULT, SIM_STOP_ROUTE_ERROR, SIM_STOP_BAD_INPUT
} Result;

#define PI 3.14159265358979323846
#define ROBOT_RADIUS_CM 5.0
#define POSITION_TOL_CM 2.0
#define HEADING_TOL_DEG 2.0

static double absd(double x) { return x < 0 ? -x : x; }
static double rad(double degrees) { return degrees * PI / 180.0; }
static double norm_deg(double d)
{
    while (d >= 180.0) d -= 360.0;
    while (d < -180.0) d += 360.0;
    return d;
}
static bool collision(Pose p, Obstacle o)
{
    return p.x >= o.min_x - ROBOT_RADIUS_CM &&
           p.x <= o.max_x + ROBOT_RADIUS_CM &&
           p.y >= o.min_y - ROBOT_RADIUS_CM &&
           p.y <= o.max_y + ROBOT_RADIUS_CM;
}
static bool forward(Pose *p, double cm, Obstacle o)
{
    /* Conservative sampled swept-path test at <=0.25 cm increments. */
    int steps = (int)ceil(cm * 4.0);
    double dx, dy;
    int i;
    if (steps < 1) return false;
    dx = (cm / steps) * cos(rad(p->heading_deg));
    dy = (cm / steps) * sin(rad(p->heading_deg));
    p->stopped = false;
    for (i = 0; i < steps; ++i) {
        p->x += dx;
        p->y += dy;
        if (collision(*p, o)) { p->stopped = true; return false; }
    }
    p->stopped = true; /* bench_execute_bounded_command stops per segment */
    return true;
}
static void turn(Pose *p, double degrees)
{
    p->heading_deg = norm_deg(p->heading_deg + degrees);
    p->stopped = true;
}
static Result simulate(Scenario s, Obstacle obstacle, Pose *final_pose)
{
    Pose p = {0.0, 0.0, 0.0, true};
    Result result = SIM_REJOIN_OK;
    if (s.side != 1 && s.side != -1) result = SIM_STOP_BAD_INPUT;
    else if (s.turn_deg <= 0.0 || s.turn_deg > 90.0 ||
             s.offset_cm <= 0.0 || s.offset_cm > 40.0 ||
             s.return_cm <= 0.0 || s.return_cm > 40.0 ||
             s.clearance_cm < 24.0 || s.clearance_cm > 100.0)
        result = SIM_STOP_BAD_INPUT;
    if (result != SIM_REJOIN_OK) goto done;

    /* Offset stage: same order as bench_execute_offset_stage(). */
    turn(&p, s.side * s.turn_deg);
    if (!forward(&p, s.offset_cm, obstacle)) { result = SIM_STOP_COLLISION; goto done; }
    turn(&p, -s.side * s.turn_deg);

    /* Clearance is bounded. Real firmware uses stopped ultrasonic scans.
     * Here we REQUIRE independently scripted 2 clear scans after vehicle-
     * length verification: no unobserved or blocked scan is treated as clear.
     */
    if (!forward(&p, s.clearance_cm, obstacle)) { result = SIM_STOP_COLLISION; goto done; }
    if (!s.forward_path_clear || s.clear_scans_after_verification < 2) {
        result = SIM_STOP_NO_CLEARANCE;
        goto done;
    }
    if (s.motor_fault) { result = SIM_STOP_MOTION_FAULT; goto done; }

    /* Return stage: reverse turn direction, matching forward offset length. */
    turn(&p, -s.side * s.turn_deg);
    if (!forward(&p, s.return_cm, obstacle)) { result = SIM_STOP_COLLISION; goto done; }
    turn(&p, s.side * s.turn_deg);

    /* Original travel line is y=0 and heading=0, but final x is allowed
     * to have advanced beyond obstacle; rejoin != return to original x.
     */
    if (absd(p.y) > POSITION_TOL_CM ||
        absd(norm_deg(p.heading_deg)) > HEADING_TOL_DEG)
        result = SIM_STOP_ROUTE_ERROR;
done:
    p.stopped = true;  /* never simulate an automatic forward restart */
    if (final_pose) *final_pose = p;
    return result;
}
static void check(const char *name, Scenario s, Obstacle o, Result expected)
{
    Pose p;
    Result actual = simulate(s, o, &p);
    if (actual != expected || !p.stopped) {
        fprintf(stderr, "FAIL %-26s result=%d expected=%d stopped=%d\n",
                name, actual, expected, (int)p.stopped);
        assert(actual == expected && p.stopped);
    }
    printf("PASS %-26s final x=%6.2f cm y=%6.2f cm heading=%6.2f deg stopped=1\n",
           name, p.x, p.y, p.heading_deg);
}
int main(void)
{
    const Obstacle central = {35.0, 65.0, -8.0, 8.0};
    Scenario left = {45.0, 35.0, 70.0, 35.0, 1, 2, true, false};
    Scenario right = {45.0, 35.0, 70.0, 35.0, -1, 2, true, false};
    Scenario s;
    check("left-side bypass and rejoin", left, central, SIM_REJOIN_OK);
    check("right-side bypass and rejoin", right, central, SIM_REJOIN_OK);
    s = left; s.clear_scans_after_verification = 1;
    check("one clear scan must stop", s, central, SIM_STOP_NO_CLEARANCE);
    s = left; s.forward_path_clear = false;
    check("forward blocked must stop", s, central, SIM_STOP_NO_CLEARANCE);
    s = left; s.motor_fault = true;
    check("motor fault must stop", s, central, SIM_STOP_MOTION_FAULT);
    s = left; s.return_cm = 25.0;
    check("short return misses line", s, central, SIM_STOP_ROUTE_ERROR);
    s = left; s.offset_cm = 12.0;
    check("small offset hits obstacle", s, central, SIM_STOP_COLLISION);
    s = left; s.clearance_cm = 15.0;
    check("insufficient verification", s, central, SIM_STOP_BAD_INPUT);
    puts("PASS: model-based bypass/return safety scenarios (8/8)");
    return 0;
}
