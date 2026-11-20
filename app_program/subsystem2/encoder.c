#include <sys/machine.h>
#include <tk/tkernel.h>
#include <tk/syslib.h>
#include <bsp/libbsp.h>
#include <stdint.h>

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

/*
 * Application counts:
 * signed 16-bit storage, range -32768 through +32767.
 *
 * ISR writes them.
 * The owning task reads/resets them with the encoder IRQ disabled.
 */
static volatile int16_t left_count = 0;
static volatile int16_t right_count = 0;

/*
 * Odometer counts: signed edge totals since encoder_init().
 * encoder_reset_counts() does NOT clear these, so a reader can
 * accumulate distance across motion commands. Only the ISR writes them.
 * int32 wraps after ~2^31 edges (thousands of km): not a practical limit.
 */
static volatile int32_t left_odometer = 0;
static volatile int32_t right_odometer = 0;

/*
 * Packed application flags:
 * ready  : 1 bit
 * faults : 2 bits
 *
 * Access contract:
 * - one owning task;
 * - task and encoder ISR on the same core;
 * - no access from other ISRs;
 * - task updates shared flags only with encoder IRQ disabled.
 *
 * volatile provides visibility, not synchronisation.
 */
typedef struct
{
    uint8_t ready  : 1;
    uint8_t faults : 2;
} encoder_flags_t;

static volatile encoder_flags_t g_encoder_flags = { 0U, 0U };

/* Hardware register address, retained at the BSP's register width. */
static UW encoder_ints_reg;

/*
 * Update one count without signed overflow.
 *
 * If an edge would exceed the representable range:
 * - retain the boundary value;
 * - latch the corresponding overflow fault.
 *
 * Once a wheel faults, freeze its count until reset.
 * This prevents invalid post-overflow counts being treated as valid.
 */
static void encoder_update_count(
    volatile int16_t *count,
    BOOL positive,
    UINT fault_mask
)
{
    if (((UINT)g_encoder_flags.faults & fault_mask) != 0U)
    {
        return;
    }

    if (positive)
    {
        if (*count == ENCODER_COUNT_MAX)
        {
            g_encoder_flags.faults =
                (uint8_t)((UINT)g_encoder_flags.faults | fault_mask);
        }
        else
        {
            *count = (int16_t)((INT)*count + 1);
        }
    }
    else
    {
        if (*count == ENCODER_COUNT_MIN)
        {
            g_encoder_flags.faults =
                (uint8_t)((UINT)g_encoder_flags.faults | fault_mask);
        }
        else
        {
            *count = (int16_t)((INT)*count - 1);
        }
    }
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
        left_odometer += ((inputs & (1U << ENC_LEFT_B_PIN)) != 0U) ? 1 : -1;
        encoder_update_count(
            &left_count,
            (inputs & (1U << ENC_LEFT_B_PIN)) != 0U,
            ENCODER_FAULT_LEFT_OVERFLOW
        );
    }

    if ((pending & ENC_RIGHT_RISE) != 0U)
    {
        right_odometer += ((inputs & (1U << ENC_RIGHT_B_PIN)) != 0U) ? 1 : -1;
        encoder_update_count(
            &right_count,
            (inputs & (1U << ENC_RIGHT_B_PIN)) != 0U,
            ENCODER_FAULT_RIGHT_OVERFLOW
        );
    }
}

ER encoder_init(void)
{
    const T_DINT dint = {
        .intatr = TA_HLNG,
        .inthdr = encoder_inthdr
    };

    static const uint8_t pins[] = {
        ENC_LEFT_A_PIN,
        ENC_LEFT_B_PIN,
        ENC_RIGHT_A_PIN,
        ENC_RIGHT_B_PIN
    };

    UINT index;
    UW core;
    UW inte_reg;
    ER error;

    if (g_encoder_flags.ready != 0U)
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
     * This driver exclusively owns IO_IRQ_BANK0 on this core.
     * Do not share it with another GPIO interrupt handler.
     */
    DisableInt(ENC_IRQ_NUMBER);
    clr_w(inte_reg, ENC_EDGE_MASK);

    g_encoder_flags.ready = 0U;
    g_encoder_flags.faults = ENCODER_FAULT_NONE;

    for (index = 0U; index < 4U; index++)
    {
        error = gpio_set_pin((UINT)pins[index], GPIO_MODE_IN);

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

    /*
     * Set application flags before enabling the interrupt.
     * Packed-field writes must not race with the ISR.
     */
    g_encoder_flags.ready = 1U;

    set_w(inte_reg, ENC_EDGE_MASK);
    EnableInt(ENC_IRQ_NUMBER, ENC_IRQ_PRIORITY);

    return E_OK;
}

void encoder_get_counts(ENCODER_COUNTS *counts)
{
    if (counts == 0)
    {
        return;
    }

    /*
     * Before initialisation there is no encoder ISR to exclude.
     * Callers must check encoder_init() before trusting snapshots.
     */
    if (g_encoder_flags.ready == 0U)
    {
        counts->left = 0;
        counts->right = 0;
        counts->faults = ENCODER_FAULT_NONE;
        return;
    }

    /*
     * Same-core, single-owner task context only.
     * Caller must not enter with this IRQ intentionally disabled.
     */
    DisableInt(ENC_IRQ_NUMBER);

    counts->left = left_count;
    counts->right = right_count;
    counts->faults = g_encoder_flags.faults;

    EnableInt(ENC_IRQ_NUMBER, ENC_IRQ_PRIORITY);
}

void encoder_get_odometer(int32_t *left, int32_t *right)
{
    if (left == 0 || right == 0)
    {
        return;
    }

    if (g_encoder_flags.ready == 0U)
    {
        *left = 0;
        *right = 0;
        return;
    }

    /* Same-core, single-owner task context, as encoder_get_counts(). */
    DisableInt(ENC_IRQ_NUMBER);

    *left = left_odometer;
    *right = right_odometer;

    EnableInt(ENC_IRQ_NUMBER, ENC_IRQ_PRIORITY);
}

void encoder_reset_counts(void)
{
    if (g_encoder_flags.ready == 0U)
    {
        return;
    }

    /*
     * Motors must be stopped.
     * Same-core, single-owner task context only.
     */
    DisableInt(ENC_IRQ_NUMBER);

    left_count = 0;
    right_count = 0;
    g_encoder_flags.faults = ENCODER_FAULT_NONE;

    /*
     * Discard pending encoder edges at the reset boundary.
     * Do not use this reset during a move being measured.
     */
    out_w(ENC_INTR0, ENC_EDGE_MASK);
    ClearInt(ENC_IRQ_NUMBER);

    EnableInt(ENC_IRQ_NUMBER, ENC_IRQ_PRIORITY);
}