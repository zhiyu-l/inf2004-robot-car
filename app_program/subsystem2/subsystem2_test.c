/*
 * subsystem2_test.c -- Buddy 2 automated motor test image.
 *
 * Built only with TEST=1 (APP_TEST=1). It takes over start-up through the
 * linker option --wrap=usermain, so NO other source file is changed.
 * Normal and bench builds ignore this file.
 *
 * WHEELS MUST BE OFF THE GROUND: the motors run during the tests.
 * Results are printed as "[TEST] S2-Uxx PASS|FAIL|SKIP  description [a b c d]".
 * The full report is repeated every 15 s so a late serial monitor still gets it.
 */
#include <sys/machine.h>
#include <tk/tkernel.h>
#include <bsp/libbsp.h>
#include <tm/tmonitor.h>
#include <stdint.h>
#include <stdbool.h>

#include "motor.h"
#include "encoder.h"
#include "motion_control.h"

#if APP_TEST

#define S2_START_DELAY_S      (10)
#define S2_RUN_TIMEOUT_MS     (30000U)
#define S2_INACTIVITY_MS      (750U)
#define S2_MAX_RESULTS        (48)

#define S2_PWM_LEVEL_MAX      (6250U)          /* TOP 6249 + 1 */
#define S2_LVL(d)             ((S2_PWM_LEVEL_MAX * (UW)(d)) / 100U)
#define S2_HI(v)              ((UW)(v) << 16)  /* compare channel B */

typedef struct
{
    const char *id;
    const char *desc;
    char verdict;           /* 'P', 'F' or 'S' */
    long v[4];
} s2_result_t;

static s2_result_t g_res[S2_MAX_RESULTS];
static int g_n;

typedef struct
{
    motion_status_t status;
    bool complete;
    bool inactivity;
    bool timeout;
    bool fault;
    long l;
    long r;
    long mm;
    long ms;
} s2_run_t;

static const char *s2_word(char v)
{
    return (v == 'P') ? "PASS" : (v == 'F') ? "FAIL" : "SKIP";
}

static void s2_print(const s2_result_t *r)
{
    tm_printf((UB *)"[TEST] %s %s  %s [%ld %ld %ld %ld]\n",
              r->id, s2_word(r->verdict), r->desc,
              r->v[0], r->v[1], r->v[2], r->v[3]);
}

static void s2_record(const char *id, char verdict, const char *desc,
                      long a, long b, long c, long d)
{
    if (g_n < S2_MAX_RESULTS)
    {
        s2_result_t *r = &g_res[g_n++];
        r->id = id;
        r->desc = desc;
        r->verdict = verdict;
        r->v[0] = a; r->v[1] = b; r->v[2] = c; r->v[3] = d;
        s2_print(r);
    }
}

static void s2_check(const char *id, bool ok, const char *desc,
                     long a, long b, long c, long d)
{
    s2_record(id, ok ? 'P' : 'F', desc, a, b, c, d);
}

static void s2_skip(const char *id, const char *why)
{
    s2_record(id, 'S', why, 0, 0, 0, 0);
}

static void s2_report(void)
{
    int i, p = 0, f = 0, s = 0;

    tm_printf((UB *)"[S2] REPORT BEGIN\n");
    for (i = 0; i < g_n; i++)
    {
        s2_print(&g_res[i]);
        if (g_res[i].verdict == 'P') p++;
        else if (g_res[i].verdict == 'F') f++;
        else s++;
        tk_dly_tsk(30);
    }
    tm_printf((UB *)"[TEST] subsystem2 SUMMARY %d passed, %d failed, %d skipped\n",
              p, f, s);
    tm_printf((UB *)"[S2] REPORT END\n");
}

static UW s2_now(void)
{
    SYSTIM t;

    if (tk_get_otm(&t) != E_OK)
    {
        return 0U;
    }
    return (UW)t.lo;
}

static long s2_abs(long x)
{
    return (x < 0) ? -x : x;
}

static UW s2_cc4(void) { return in_w(PWM_CH4_BASE + PWM_CHx_CC); }
static UW s2_cc5(void) { return in_w(PWM_CH5_BASE + PWM_CHx_CC); }

static void s2_stop(void)
{
    motion_stop();
    (void)motor_stop_all();
}

/* ------------------------------------------------------------------ */
/* Phase 1: motor driver, register level                              */
/* ------------------------------------------------------------------ */
static void s2_test_driver(void)
{
    UINT m;
    int i;
    int bad;
    ER e0, e3, e255;
    ER r;
    UW a, b;
    static const INT over[4] = { 101, -101, 1000, -1000 };
    static const INT edge[3] = { -100, 0, 100 };

    e0 = motor_set_duty(0U, 10);
    e3 = motor_set_duty(3U, 10);
    e255 = motor_set_duty(255U, 10);
    s2_check("S2-U01",
             e0 == E_PAR && e3 == E_PAR && e255 == E_PAR &&
             s2_cc4() == 0U && s2_cc5() == 0U,
             "invalid motor IDs 0/3/255 rejected, outputs untouched (errors)",
             e0, e3, e255, 0);

    bad = 0;
    for (m = MOTOR_1; m <= MOTOR_2; m++)
    {
        for (i = 0; i < 4; i++)
        {
            if (motor_set_duty(m, over[i]) != E_PAR) bad++;
        }
    }
    s2_check("S2-U02", bad == 0 && s2_cc4() == 0U && s2_cc5() == 0U,
             "duty 101/-101/1000/-1000 rejected on both motors (bad count)",
             bad, 0, 0, 0);

    bad = 0;
    for (m = MOTOR_1; m <= MOTOR_2; m++)
    {
        for (i = 0; i < 3; i++)
        {
            if (motor_set_duty(m, edge[i]) != E_OK) bad++;
        }
    }
    (void)motor_stop_all();
    s2_check("S2-U04", bad == 0,
             "duties -100, 0, +100 accepted on both motors (bad count)",
             bad, 0, 0, 0);

    (void)motor_set_duty(MOTOR_1, 40);
    (void)motor_set_duty(MOTOR_2, 40);
    r = motor_stop_all();
    a = s2_cc4();
    b = s2_cc5();
    s2_check("S2-U05", r == E_OK && a == 0U && b == 0U,
             "motor_stop_all zeroes both outputs (CC4, CC5)",
             (long)a, (long)b, 0, 0);

    r = motor_set_duty(MOTOR_2, 50);
    a = s2_cc5();
    (void)motor_stop_all();
    s2_check("S2-U06", r == E_OK && a == S2_LVL(50),
             "motor 2 +50 gives CC5 = 3125 (CC5, expected)",
             (long)a, (long)S2_LVL(50), 0, 0);

    r = motor_set_duty(MOTOR_2, -50);
    a = s2_cc5();
    (void)motor_stop_all();
    s2_check("S2-U07", r == E_OK && a == S2_HI(S2_LVL(50)),
             "motor 2 -50 gives CC5 = 3125<<16 (CC5 low16, high16)",
             (long)(a & 0xFFFFU), (long)(a >> 16), 0, 0);

    r = motor_set_duty(MOTOR_1, 50);
    a = s2_cc4();
    (void)motor_set_duty(MOTOR_1, -50);
    b = s2_cc4();
    (void)motor_stop_all();
    s2_check("S2-U08",
             r == E_OK && a == S2_HI(S2_LVL(50)) && b == S2_LVL(50),
             "motor 1 inverted: +50 -> high half, -50 -> low half (+50 high16, -50 low16)",
             (long)(a >> 16), (long)(b & 0xFFFFU), 0, 0);

    (void)motor_set_duty(MOTOR_2, 100);
    a = s2_cc5();
    (void)motor_set_duty(MOTOR_1, 100);
    b = s2_cc4();
    (void)motor_stop_all();
    s2_check("S2-U09", a == S2_LVL(100) && b == S2_HI(S2_LVL(100)),
             "full scale 100% gives level 6250 (M2 low16, M1 high16)",
             (long)(a & 0xFFFFU), (long)(b >> 16), 0, 0);
}

/* ------------------------------------------------------------------ */
/* Phase 2: motion layer duty mapping, register level                 */
/* ------------------------------------------------------------------ */
static void s2_expect_duties(const char *id, const char *desc,
                             UW exp4, UW exp5, UW got4, UW got5,
                             bool started)
{
    s2_check(id, started && got4 == exp4 && got5 == exp5, desc,
             (long)got4, (long)exp4, (long)got5, (long)exp5);
}

static void s2_test_motion_duty(void)
{
    motion_status_t st, st2;
    UW a, b, a2, b2;
    bool ok;
    motion_feedback_t f;
    float nan_value = __builtin_nanf("");

    (void)motion_set_base_speed(3.0f);
    st = move_forward(10.0f);
    a = s2_cc4(); b = s2_cc5();
    s2_stop();
    s2_expect_duties("S2-U10",
        "3 cm/s clamps to 20%: M1 high16 1250, M2 low16 1375 (CC4,exp4,CC5,exp5)",
        S2_HI(S2_LVL(20)), S2_LVL(22), a, b, st == MOTION_OK);

    (void)motion_set_base_speed(10.0f);
    st = move_forward(10.0f);
    a = s2_cc4(); b = s2_cc5();
    s2_stop();
    s2_expect_duties("S2-U11",
        "10 cm/s gives 30%/32% (CC4,exp4,CC5,exp5)",
        S2_HI(S2_LVL(30)), S2_LVL(32), a, b, st == MOTION_OK);

    (void)motion_set_base_speed(50.0f);
    st = move_forward(10.0f);
    a = s2_cc4(); b = s2_cc5();
    s2_stop();
    s2_expect_duties("S2-U12",
        "50 cm/s caps at 100% on both (CC4,exp4,CC5,exp5)",
        S2_HI(S2_LVL(100)), S2_LVL(100), a, b, st == MOTION_OK);

    (void)motion_set_base_speed(3.0f);
    st = move_backward(10.0f);
    a = s2_cc4(); b = s2_cc5();
    s2_stop();
    s2_expect_duties("S2-U13",
        "backward at 3 cm/s: M1 low16 1250, M2 high16 2250 (CC4,exp4,CC5,exp5)",
        S2_LVL(20), S2_HI(S2_LVL(36)), a, b, st == MOTION_OK);

    st = turn_left(90.0f);
    a = s2_cc4(); b = s2_cc5();
    s2_stop();
    st2 = turn_right(90.0f);
    a2 = s2_cc4(); b2 = s2_cc5();
    s2_stop();
    ok = (st == MOTION_OK) && (st2 == MOTION_OK) &&
         a == S2_LVL(20) && b == S2_LVL(22) &&
         a2 == S2_HI(S2_LVL(20)) && b2 == S2_HI(S2_LVL(36));
    s2_check("S2-U14", ok,
        "turn trims: left (1250,1375) right (1250<<16, 2250<<16) (L:CC4,CC5 R:CC4>>16,CC5>>16)",
        (long)a, (long)b, (long)(a2 >> 16), (long)(b2 >> 16));

    st = move_forward(10.0f);
    a = s2_cc4(); b = s2_cc5();
    st2 = motion_execute(CMD_BACKWARD, 10.0f);
    a2 = s2_cc4(); b2 = s2_cc5();
    s2_stop();
    s2_check("S2-U15",
        st == MOTION_OK && st2 == MOTION_BUSY && a2 == a && b2 == b,
        "second command refused with MOTION_BUSY, outputs unchanged (status1, status2)",
        (long)st, (long)st2, 0, 0);

    st = move_forward(10.0f);
    s2_stop();
    f = motion_get_feedback();
    s2_check("S2-U16",
        st == MOTION_OK && s2_cc4() == 0U && s2_cc5() == 0U &&
        !motion_is_busy() && motion_get_state() == MOTION_STOPPED,
        "motion_stop zeroes outputs, clears busy, state STOPPED (CC4, CC5, state)",
        (long)s2_cc4(), (long)s2_cc5(), (long)f.state, 0);

    {
        int bad = 0;
        float bad_speeds[4];

        bad_speeds[0] = nan_value;
        bad_speeds[1] = 0.0f;
        bad_speeds[2] = 50.1f;
        bad_speeds[3] = -1.0f;
        if (motion_set_base_speed(5.0f) != MOTION_OK) bad++;
        {
            int i;
            for (i = 0; i < 4; i++)
            {
                if (motion_set_base_speed(bad_speeds[i]) != MOTION_INVALID_PARAM)
                    bad++;
            }
        }
        if (motion_get_base_speed() != 5.0f) bad++;
        s2_check("S2-U17", bad == 0,
            "NaN/0/50.1/-1 cm/s rejected, previous 5.0 kept (bad count)",
            bad, 0, 0, 0);
    }
}

/* ------------------------------------------------------------------ */
/* Phase 3: moves with encoder feedback (wheels raised)               */
/* ------------------------------------------------------------------ */
static void s2_run(motion_command_t cmd, float value, s2_run_t *o)
{
    motion_feedback_t fb;
    UW t0, now, last_l, last_r;
    int16_t pl = 0, pr = 0;

    o->complete = false; o->inactivity = false; o->timeout = false;
    o->fault = false; o->l = 0; o->r = 0; o->mm = 0; o->ms = 0;

    s2_stop();
    motion_reset_encoders();
    o->status = motion_execute(cmd, value);
    if (o->status != MOTION_OK)
    {
        return;
    }

    t0 = s2_now();
    last_l = t0;
    last_r = t0;
    for (;;)
    {
        motion_update();
        fb = motion_get_feedback();
        o->l = fb.left_ticks;
        o->r = fb.right_ticks;
        o->mm = (long)fb.distance_mm;
        now = s2_now();

        if (fb.faults != MOTION_FAULT_NONE || fb.state == MOTION_FAULT)
        {
            o->fault = true; break;
        }
        if (!fb.busy)
        {
            o->complete = true; break;
        }
        if (fb.left_ticks != pl)  { pl = fb.left_ticks;  last_l = now; }
        if (fb.right_ticks != pr) { pr = fb.right_ticks; last_r = now; }
        if ((UW)(now - last_l) >= S2_INACTIVITY_MS ||
            (UW)(now - last_r) >= S2_INACTIVITY_MS)
        {
            o->inactivity = true; break;
        }
        if ((UW)(now - t0) >= S2_RUN_TIMEOUT_MS)
        {
            o->timeout = true; break;
        }
        tk_dly_tsk(10);
    }
    s2_stop();
    fb = motion_get_feedback();
    o->l = fb.left_ticks;
    o->r = fb.right_ticks;
    o->mm = (long)fb.distance_mm;
    o->ms = (long)(s2_now() - t0);
    tk_dly_tsk(1000);
}

static void s2_log_run(const char *name, const s2_run_t *o)
{
    tm_printf((UB *)"[S2] %s status=%d complete=%d inact=%d timeout=%d fault=%d "
                    "L=%ld R=%ld mm=%ld ms=%ld\n",
              name, (int)o->status, (int)o->complete, (int)o->inactivity,
              (int)o->timeout, (int)o->fault, o->l, o->r, o->mm, o->ms);
}

static long s2_worst_pct_x10(const long *v, int n)
{
    long sum = 0, mean, worst = 0, dev;
    int i;

    for (i = 0; i < n; i++) sum += v[i];
    mean = sum / n;
    if (mean <= 0) return 9999;
    for (i = 0; i < n; i++)
    {
        dev = (s2_abs(v[i] - mean) * 1000L) / mean;
        if (dev > worst) worst = dev;
    }
    return worst;
}

static void s2_test_runs(void)
{
    s2_run_t a, b, c, d, e, f;
    long mean, diff, pct;
    long lv[3], rv[3];
    long wl, wr;
    motion_feedback_t f0, f1, f2;
    UW t0;

    (void)motion_set_base_speed(3.0f);

    s2_run(CMD_FORWARD, 60.0f, &a);   s2_log_run("fwd60 #1", &a);
    s2_check("S2-U20",
        a.complete && a.l < 0 && a.r > 0 && a.mm >= 570 && a.mm <= 630,
        "forward 60 cm: complete, left count negative, right positive, 570-630 mm (L, R, mm)",
        a.l, a.r, a.mm, a.status);

    mean = (s2_abs(a.l) + s2_abs(a.r)) / 2;
    diff = s2_abs(s2_abs(a.l) - s2_abs(a.r));
    pct = (mean > 0) ? (diff * 1000L) / mean : 9999;
    s2_check("S2-U24", a.complete && pct <= 50,
        "left/right counts within 5.0% (difference in 0.1%, L, R)",
        pct, a.l, a.r, 0);

    s2_run(CMD_BACKWARD, 60.0f, &b);  s2_log_run("bwd60", &b);
    s2_check("S2-U21",
        b.complete && b.l > 0 && b.r < 0 && b.mm >= 570 && b.mm <= 630,
        "backward 60 cm: complete, left positive, right negative, no stall (L, R, mm)",
        b.l, b.r, b.mm, b.status);

    s2_run(CMD_LEFT, 90.0f, &c);      s2_log_run("left90", &c);
    s2_check("S2-U22", c.complete && c.l > 0 && c.r > 0 && !c.inactivity,
        "left 90: complete, both counts positive, no stall (L, R, mm)",
        c.l, c.r, c.mm, c.status);

    s2_run(CMD_RIGHT, 90.0f, &d);     s2_log_run("right90", &d);
    s2_check("S2-U23", d.complete && d.l < 0 && d.r < 0 && !d.inactivity,
        "right 90: complete, both counts negative, no stall on weak right motor (L, R, mm)",
        d.l, d.r, d.mm, d.status);

    s2_run(CMD_FORWARD, 60.0f, &e);   s2_log_run("fwd60 #2", &e);
    s2_run(CMD_FORWARD, 60.0f, &f);   s2_log_run("fwd60 #3", &f);
    lv[0] = s2_abs(a.l); lv[1] = s2_abs(e.l); lv[2] = s2_abs(f.l);
    rv[0] = s2_abs(a.r); rv[1] = s2_abs(e.r); rv[2] = s2_abs(f.r);
    wl = s2_worst_pct_x10(lv, 3);
    wr = s2_worst_pct_x10(rv, 3);
    s2_check("S2-U25",
        a.complete && e.complete && f.complete && wl <= 30 && wr <= 30,
        "3 forward runs within 3.0% of mean per wheel (worst L, worst R in 0.1%, run3 L, run3 R)",
        wl, wr, f.l, f.r);

    /* S2-U26: wheels stationary 0.5 s after the stop command */
    s2_stop();
    motion_reset_encoders();
    if (motion_execute(CMD_FORWARD, 100.0f) != MOTION_OK)
    {
        s2_check("S2-U26", false, "stop response: move did not start", 0, 0, 0, 0);
    }
    else
    {
        t0 = s2_now();
        for (;;)
        {
            motion_update();
            f0 = motion_get_feedback();
            if (!f0.busy || f0.distance_mm >= 150U ||
                (UW)(s2_now() - t0) > 15000U)
            {
                break;
            }
            tk_dly_tsk(10);
        }
        s2_stop();
        f0 = motion_get_feedback();
        tk_dly_tsk(500);
        f1 = motion_get_feedback();
        tk_dly_tsk(500);
        f2 = motion_get_feedback();
        {
            long coast_l = s2_abs((long)f1.left_ticks - (long)f0.left_ticks);
            long coast_r = s2_abs((long)f1.right_ticks - (long)f0.right_ticks);
            long rest_l = s2_abs((long)f2.left_ticks - (long)f1.left_ticks);
            long rest_r = s2_abs((long)f2.right_ticks - (long)f1.right_ticks);

            s2_check("S2-U26",
                f0.distance_mm >= 100U && rest_l <= 2 && rest_r <= 2,
                "no wheel counts 0.5-1.0 s after stop (coast L, coast R, rest L, rest R)",
                coast_l, coast_r, rest_l, rest_r);
        }
    }
}

/* ------------------------------------------------------------------ */
static void s2_test_task(INT stacd, void *exinf)
{
    ER er;
    int i;
    motion_feedback_t f;
    bool still;

    (void)stacd;
    (void)exinf;

    tm_printf((UB *)"\n[S2] Buddy 2 automated motor test image, built " __DATE__ " " __TIME__ "\n");
    tm_printf((UB *)"[S2] WHEELS MUST BE OFF THE GROUND. Tests start in %d s.\n",
              S2_START_DELAY_S);
    for (i = S2_START_DELAY_S; i > 0; i--)
    {
        tm_printf((UB *)"[S2] starting in %d s\n", i);
        tk_dly_tsk(1000);
    }

    /* S2-U03 must run before motor_init. */
    er = motor_set_duty(MOTOR_1, 10);
    s2_check("S2-U03", er == E_OBJ,
             "motor_set_duty before motor_init returns E_OBJ (error code)",
             (long)er, 0, 0, 0);

    er = motor_init();
    if (er != E_OK)
    {
        tm_printf((UB *)"[S2] motor_init failed: %d\n", (int)er);
        s2_check("S2-U18", false, "motor_init failed (error code)", (long)er, 0, 0, 0);
        goto finish;
    }
    (void)motor_stop_all();

    s2_check("S2-U18",
        (in_w(PWM_CH4_BASE + PWM_CHx_CSR) & PWM_CH_CSR_EN) != 0U &&
        (in_w(PWM_CH5_BASE + PWM_CHx_CSR) & PWM_CH_CSR_EN) != 0U &&
        in_w(PWM_CH4_BASE + PWM_CHx_DIV) == 0x10U &&
        in_w(PWM_CH5_BASE + PWM_CHx_DIV) == 0x10U &&
        in_w(PWM_CH4_BASE + PWM_CHx_TOP) == 6249U &&
        in_w(PWM_CH5_BASE + PWM_CHx_TOP) == 6249U &&
        s2_cc4() == 0U && s2_cc5() == 0U,
        "PWM slices 4/5 enabled, DIV 16, TOP 6249, outputs 0 (TOP4, TOP5, CC4, CC5)",
        (long)in_w(PWM_CH4_BASE + PWM_CHx_TOP), (long)in_w(PWM_CH5_BASE + PWM_CHx_TOP),
        (long)s2_cc4(), (long)s2_cc5());

    er = encoder_init();
    if (er != E_OK)
    {
        tm_printf((UB *)"[S2] encoder_init failed: %d\n", (int)er);
        s2_check("S2-U19", false, "encoder_init failed (error code)", (long)er, 0, 0, 0);
        goto finish;
    }
    motion_init();

    still = true;
    f = motion_get_feedback();
    for (i = 0; i < 60; i++)
    {
        f = motion_get_feedback();
        if (f.left_ticks != 0 || f.right_ticks != 0 || f.busy)
        {
            still = false;
        }
        tk_dly_tsk(50);
    }
    s2_check("S2-U19", still,
        "no wheel counts and no motion for 3 s before any command (L, R)",
        (long)f.left_ticks, (long)f.right_ticks, 0, 0);

    s2_test_driver();
    s2_test_motion_duty();
    s2_test_runs();

finish:
    s2_stop();
    s2_skip("S2-U27", "not automated: floor distance needs a tape measure");
    s2_skip("S2-U28", "not automated: floor distance needs a tape measure");
    s2_skip("S2-U29", "not automated: floor angle needs a protractor");
    s2_skip("S2-U30", "not automated: floor angle needs a protractor");
    s2_skip("S2-U31", "not automated: needs a motor lead unplugged by hand");
    s2_skip("S2-U32", "not automated: needs a motor lead unplugged by hand");
    s2_skip("S2-U33", "not automated: needs a scope");

    for (;;)
    {
        s2_report();
        tk_dly_tsk(15000);
    }
}

EXPORT INT __wrap_usermain(void);

EXPORT INT __wrap_usermain(void)
{
    T_CTSK ct = {0};
    ID tid;
    ER er;

    ct.task = s2_test_task;
    ct.itskpri = 10;
    ct.stksz = 4096;
    ct.tskatr = TA_HLNG | TA_RNG3;

    tid = tk_cre_tsk(&ct);
    if (tid < E_OK)
    {
        tm_printf((UB *)"[S2] cannot create test task: %d\n", (int)tid);
        return 1;
    }
    er = tk_sta_tsk(tid, 0);
    if (er != E_OK)
    {
        tm_printf((UB *)"[S2] cannot start test task: %d\n", (int)er);
        return 1;
    }

    /* usermain must not return: the kernel would shut down. */
    tk_slp_tsk(TMO_FEVR);
    return 0;
}

#endif /* APP_TEST */