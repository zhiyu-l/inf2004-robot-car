#include <sys/machine.h>
#include <tk/tkernel.h>
#include <tk/syslib.h>
#include <tm/tmonitor.h>
#include <bsp/libbsp.h>

#include "motor_test.h"
#include "motor.h"

#if TK_SUPPORT_SMP
#error "This test uses single-core DI/EI protection."
#endif

#define ENC_IRQ           13U
#define ENC_PRIORITY      2

#define ENC_BASE          0x40014000U
#define ENC_INTR0         (ENC_BASE + 0x0F0U)
#define ENC_PROC0_INTE0    (ENC_BASE + 0x100U)
#define ENC_PROC1_INTE0    (ENC_BASE + 0x130U)
#define ENC_PROC0_INTS0    (ENC_BASE + 0x120U)
#define ENC_PROC1_INTS0    (ENC_BASE + 0x150U)

#define ENC_CPUID         0xD0000000U
#define ENC_GPIO_IN       0xD0000004U

#define ENC_LEFT_A_PIN    2U
#define ENC_LEFT_B_PIN    3U
#define ENC_RIGHT_A_PIN   4U
#define ENC_RIGHT_B_PIN   5U

#define ENC_LEFT_EDGE     (1U << 11U)
#define ENC_RIGHT_EDGE    (1U << 19U)
#define ENC_EDGES         (ENC_LEFT_EDGE | ENC_RIGHT_EDGE)

/* Provisional calibration from five forward revolutions. */
#define ENC_LEFT_COUNTS_PER_REV   629.2f
#define ENC_RIGHT_COUNTS_PER_REV  626.8f

#define ENC_LEFT_FORWARD_SIGN     (-1)
#define ENC_RIGHT_FORWARD_SIGN    (+1)

/* Both tyres have a measured outside diameter of 64 mm. */
#define WHEEL_DIAMETER_MM          64.0f
#define WHEEL_CIRCUMFERENCE_MM     \
    (3.14159265f * WHEEL_DIAMETER_MM)

static UW status_reg;

static volatile W left_count;
static volatile W right_count;
static volatile INT left_direction;
static volatile INT right_direction;
static volatile UW left_edges;
static volatile UW right_edges;

static W count_step(W count, INT direction)
{
    if (direction > 0)
    {
        if (count < 2147483647L)
        {
            count++;
        }
    }
    else
    {
        if (count > (-2147483647L - 1L))
        {
            count--;
        }
    }

    return count;
}

/* Bound the result before converting float to signed integer. */
static W float_to_word(float value)
{
    if (value >= 2147483648.0f)
    {
        return (W)2147483647L;
    }

    if (value <= -2147483648.0f)
    {
        return (W)(-2147483647L - 1L);
    }

    return (W)value;
}

static void wheel_inthdr(UINT intno)
{
    UW pending;
    UW inputs;

    (void)intno;

    pending = in_w(status_reg) & ENC_EDGES;

    if (pending == 0U)
    {
        return;
    }

    inputs = in_w(ENC_GPIO_IN);

    /* Acknowledge only the rising-edge events handled here. */
    out_w(ENC_INTR0, pending);

    if ((pending & ENC_LEFT_EDGE) != 0U)
    {
        left_edges++;

        left_direction =
            ((inputs & (1U << ENC_LEFT_B_PIN)) != 0U)
            ? 1 : -1;

        left_count = count_step(left_count, left_direction);
    }

    if ((pending & ENC_RIGHT_EDGE) != 0U)
    {
        right_edges++;

        right_direction =
            ((inputs & (1U << ENC_RIGHT_B_PIN)) != 0U)
            ? 1 : -1;

        right_count = count_step(right_count, right_direction);
    }
}

static ER wheel_counter_init(UINT *owner_core)
{
    const T_DINT dint = {
        .intatr = TA_HLNG,
        .inthdr = wheel_inthdr
    };

    const UINT pins[] = {
        ENC_LEFT_A_PIN,
        ENC_LEFT_B_PIN,
        ENC_RIGHT_A_PIN,
        ENC_RIGHT_B_PIN
    };

    UINT i;
    UINT interrupt_state;
    UW core;
    UW enable_reg;
    ER error;

    for (i = 0U; i < 4U; i++)
    {
        error = gpio_set_pin(pins[i], GPIO_MODE_IN);

        if (error != E_OK)
        {
            tm_printf(
                (UB *)"[encoder_test] GP%u init error=%d\n",
                pins[i], error
            );

            return error;
        }
    }

    left_count = 0;
    right_count = 0;
    left_direction = 0;
    right_direction = 0;
    left_edges = 0U;
    right_edges = 0U;

    error = tk_def_int(ENC_IRQ, &dint);

    if (error != E_OK)
    {
        return error;
    }

    DI(interrupt_state);

    core = in_w(ENC_CPUID) & 1U;

    enable_reg = (core == 0U)
        ? ENC_PROC0_INTE0
        : ENC_PROC1_INTE0;

    status_reg = (core == 0U)
        ? ENC_PROC0_INTS0
        : ENC_PROC1_INTS0;

    DisableInt(ENC_IRQ);

    clr_w(enable_reg, ENC_EDGES);
    out_w(ENC_INTR0, ENC_EDGES);
    ClearInt(ENC_IRQ);

    set_w(enable_reg, ENC_EDGES);
    EnableInt(ENC_IRQ, ENC_PRIORITY);

    EI(interrupt_state);

    *owner_core = (UINT)core;

    return E_OK;
}

void motor_test_task(INT start_code, void *p_context)
{
    ER error;
    UINT owner_core;
    UINT snapshot_state;

    W left;
    W right;
    INT left_dir;
    INT right_dir;
    UW le;
    UW re;
    UW inputs;

    float left_revolutions;
    float right_revolutions;
    float left_distance_mm;
    float right_distance_mm;

    W left_rev_milli;
    W right_rev_milli;
    W left_distance_whole_mm;
    W right_distance_whole_mm;

    (void)start_code;
    (void)p_context;

    error = motor_init();

    if (error != E_OK)
    {
        tm_printf(
            (UB *)"[encoder_test] motor init error=%d\n",
            error
        );

        goto failed;
    }

    motor_stop_all();

    tk_dly_tsk(2000);

    tm_printf(
        (UB *)"[encoder_test] enabling counters\n"
    );

    error = wheel_counter_init(&owner_core);

    if (error != E_OK)
    {
        tm_printf(
            (UB *)"[encoder_test] counter init error=%d\n",
            error
        );

        goto failed;
    }

    tm_printf(
        (UB *)"[encoder_test] ready; IRQ core=%u; motors stopped\n",
        owner_core
    );

    while (1)
    {
        /* Copy shared values with interrupts briefly disabled. */
        DI(snapshot_state);

        left = left_count;
        right = right_count;
        left_dir = left_direction;
        right_dir = right_direction;
        le = left_edges;
        re = right_edges;
        inputs = in_w(ENC_GPIO_IN);

        EI(snapshot_state);

        /* Forward-positive revolutions since initialisation. */
        left_revolutions =
            ENC_LEFT_FORWARD_SIGN * (float)left
            / ENC_LEFT_COUNTS_PER_REV;

        right_revolutions =
            ENC_RIGHT_FORWARD_SIGN * (float)right
            / ENC_RIGHT_COUNTS_PER_REV;

        /* Signed wheel distance, not total absolute travel. */
        left_distance_mm =
            left_revolutions * WHEEL_CIRCUMFERENCE_MM;

        right_distance_mm =
            right_revolutions * WHEEL_CIRCUMFERENCE_MM;

        left_rev_milli =
            float_to_word(left_revolutions * 1000.0f);

        right_rev_milli =
            float_to_word(right_revolutions * 1000.0f);

        left_distance_whole_mm =
            float_to_word(left_distance_mm);

        right_distance_whole_mm =
            float_to_word(right_distance_mm);

        /* Raw diagnostics retain the original count signs. */
        tm_printf(
            (UB *)"[encoder_test] L=%ld d=%d edges=%lu AB=%u%u"
                  " R=%ld d=%d edges=%lu AB=%u%u\n",
            (long)left,
            left_dir,
            (unsigned long)le,
            (UINT)((inputs >> ENC_LEFT_A_PIN) & 1U),
            (UINT)((inputs >> ENC_LEFT_B_PIN) & 1U),
            (long)right,
            right_dir,
            (unsigned long)re,
            (UINT)((inputs >> ENC_RIGHT_A_PIN) & 1U),
            (UINT)((inputs >> ENC_RIGHT_B_PIN) & 1U)
        );

        /* Integer formatting avoids requiring %f support. */
        tm_printf(
            (UB *)"[motion] rev_x1000: L=%ld R=%ld"
                  " distance_mm: L=%ld R=%ld\n",
            (long)left_rev_milli,
            (long)right_rev_milli,
            (long)left_distance_whole_mm,
            (long)right_distance_whole_mm
        );

        tk_dly_tsk(500);
    }

failed:
    while (1)
    {
        tk_dly_tsk(1000);
    }
}