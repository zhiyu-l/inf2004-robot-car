#include <sys/machine.h>
#include <tk/tkernel.h>
#include <tk/syslib.h>
#include <bsp/libbsp.h>

#include "encoder.h"

#define ENC_LEFT_A_PIN     (2U)
#define ENC_LEFT_B_PIN     (3U)
#define ENC_RIGHT_A_PIN    (4U)
#define ENC_RIGHT_B_PIN    (5U)

#define ENC_IRQ_NUMBER     (13U)
#define ENC_IRQ_PRIORITY   (2)

/* RP2040 GPIO interrupt registers for GPIO0 through GPIO7. */
#define ENC_INTR0          (IO_BANK0_BASE + 0x0F0U)
#define ENC_PROC0_INTE0    (IO_BANK0_BASE + 0x100U)
#define ENC_PROC0_INTS0    (IO_BANK0_BASE + 0x120U)
#define ENC_PROC1_INTE0    (IO_BANK0_BASE + 0x130U)
#define ENC_PROC1_INTS0    (IO_BANK0_BASE + 0x150U)

/* SIO CPUID: 0 for hardware core 0, 1 for hardware core 1. */
#define ENC_CPUID          (0xD0000000U)

/* Each GPIO has four interrupt bits; rising edge is bit 3. */
#define ENC_RISE_BIT(pin)  (1U << ((4U * (pin)) + 3U))

#define ENC_LEFT_RISE      ENC_RISE_BIT(ENC_LEFT_A_PIN)
#define ENC_RIGHT_RISE     ENC_RISE_BIT(ENC_RIGHT_A_PIN)
#define ENC_EDGE_MASK      (ENC_LEFT_RISE | ENC_RIGHT_RISE)

static volatile W left_count = 0;
static volatile W right_count = 0;

static UW encoder_ints_reg;
static BOOL encoder_ready = FALSE;

/* Keep signed counters within range without signed overflow. */
static W encoder_next_count(W value, BOOL positive)
{
    if (positive)
    {
        return (value == 2147483647L) ?
               (-2147483647L - 1L) : value + 1;
    }

    return (value == (-2147483647L - 1L)) ?
           2147483647L : value - 1;
}

static void encoder_inthdr(UINT intno)
{
    UW pending;
    UW inputs;

    (void)intno;

    pending = in_w(encoder_ints_reg) & ENC_EDGE_MASK;

    if (pending == 0U)
    {
        return;
    }

    /* Acknowledge only our rising edges: write-one-to-clear. */
    out_w(ENC_INTR0, pending);

    /* Sample both B channels from one GPIO input register read. */
    inputs = in_w(GPIO_IN);

    if ((pending & ENC_LEFT_RISE) != 0U)
    {
        left_count = encoder_next_count(
            left_count,
            (inputs & (1U << ENC_LEFT_B_PIN)) != 0U
        );
    }

    if ((pending & ENC_RIGHT_RISE) != 0U)
    {
        right_count = encoder_next_count(
            right_count,
            (inputs & (1U << ENC_RIGHT_B_PIN)) != 0U
        );
    }
}

ER encoder_init(void)
{
    const T_DINT dint = {
        .intatr = TA_HLNG,
        .inthdr = encoder_inthdr
    };

    const UINT pins[] = {
        ENC_LEFT_A_PIN,
        ENC_LEFT_B_PIN,
        ENC_RIGHT_A_PIN,
        ENC_RIGHT_B_PIN
    };

    UINT index;
    UW core;
    UW inte_reg;
    ER error;

    if (encoder_ready)
    {
        return E_OBJ;
    }

    core = in_w(ENC_CPUID) & 1U;

    if (core == 0U)
    {
        inte_reg = ENC_PROC0_INTE0;
        encoder_ints_reg = ENC_PROC0_INTS0;
    }
    else
    {
        inte_reg = ENC_PROC1_INTE0;
        encoder_ints_reg = ENC_PROC1_INTS0;
    }

    /*
     * This test owns IO_IRQ_BANK0 on this core.
     * No other GPIO interrupt handler may share it yet.
     */
    DisableInt(ENC_IRQ_NUMBER);

    clr_w(inte_reg, ENC_EDGE_MASK);

    for (index = 0U; index < 4U; index++)
    {
        error = gpio_set_pin(pins[index], GPIO_MODE_IN);

        if (error != E_OK)
        {
            return error;
        }
    }

    error = tk_def_int(ENC_IRQ_NUMBER, &dint);

    if (error != E_OK)
    {
        return error;
    }

    left_count = 0;
    right_count = 0;

    /* Clear stale peripheral edges and NVIC pending state. */
    out_w(ENC_INTR0, ENC_EDGE_MASK);
    ClearInt(ENC_IRQ_NUMBER);

    set_w(inte_reg, ENC_EDGE_MASK);
    EnableInt(ENC_IRQ_NUMBER, ENC_IRQ_PRIORITY);

    encoder_ready = TRUE;
    return E_OK;
}

void encoder_get_counts(ENCODER_COUNTS *counts)
{
    /*
     * Caller must run on the same pinned core as encoder_init().
     * Disabling that core's IRQ makes the two-count snapshot coherent.
     */
    DisableInt(ENC_IRQ_NUMBER);

    counts->left = left_count;
    counts->right = right_count;

    if (encoder_ready)
    {
        EnableInt(ENC_IRQ_NUMBER, ENC_IRQ_PRIORITY);
    }
}