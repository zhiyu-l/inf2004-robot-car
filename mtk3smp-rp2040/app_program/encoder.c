#include <sys/machine.h>
#include <tk/tkernel.h>
#include <tk/syslib.h>
#include <bsp/libbsp.h>

#include "encoder.h"

#define ENC_LEFT_A_PIN          (2U)
#define ENC_LEFT_B_PIN          (3U)
#define ENC_RIGHT_A_PIN         (4U)
#define ENC_RIGHT_B_PIN         (5U)

#define ENC_IRQ_NUMBER          (13U)
#define ENC_IRQ_PRIORITY        (2)

#define ENC_INTR0               (IO_BANK0_BASE + 0x0F0U)
#define ENC_PROC0_INTE0         (IO_BANK0_BASE + 0x100U)
#define ENC_PROC0_INTS0         (IO_BANK0_BASE + 0x120U)
#define ENC_PROC1_INTE0         (IO_BANK0_BASE + 0x130U)
#define ENC_PROC1_INTS0         (IO_BANK0_BASE + 0x150U)

#define ENC_CPUID               (0xD0000000U)

#define ENC_INT_RISE_BIT(pin)   (1U << ((4U * (pin)) + 3U))

#define ENC_LEFT_RISE           ENC_INT_RISE_BIT(ENC_LEFT_A_PIN)
#define ENC_RIGHT_RISE          ENC_INT_RISE_BIT(ENC_RIGHT_A_PIN)
#define ENC_EDGE_MASK           (ENC_LEFT_RISE | ENC_RIGHT_RISE)

#define ENC_COUNT_MAX           (2147483647L)
#define ENC_COUNT_MIN           (-2147483647L - 1L)

static volatile W g_encoder_left_count = 0;
static volatile W g_encoder_right_count = 0;

static UW g_encoder_ints_reg = 0U;
static BOOL g_encoder_ready = FALSE;

static W encoder_next_count(W current_value, BOOL positive_direction)
{
    if (positive_direction != FALSE)
    {
        return (current_value == ENC_COUNT_MAX) ?
               ENC_COUNT_MIN : (current_value + 1);
    }

    return (current_value == ENC_COUNT_MIN) ?
           ENC_COUNT_MAX : (current_value - 1);
}

static void encoder_inthdr(UINT intno)
{
    UW pending_edges;
    UW gpio_inputs;

    (void)intno;

    pending_edges = in_w(g_encoder_ints_reg) & ENC_EDGE_MASK;

    if (pending_edges == 0U)
    {
        return;
    }

    out_w(ENC_INTR0, pending_edges);

    gpio_inputs = in_w(GPIO_IN);

    if ((pending_edges & ENC_LEFT_RISE) != 0U)
    {
        g_encoder_left_count = encoder_next_count(
            g_encoder_left_count,
            (gpio_inputs & (1U << ENC_LEFT_B_PIN)) != 0U
        );
    }

    if ((pending_edges & ENC_RIGHT_RISE) != 0U)
    {
        g_encoder_right_count = encoder_next_count(
            g_encoder_right_count,
            (gpio_inputs & (1U << ENC_RIGHT_B_PIN)) != 0U
        );
    }
}

ER encoder_init(void)
{
    const T_DINT dint = {
        .intatr = TA_HLNG,
        .inthdr = encoder_inthdr
    };

    const UINT encoder_pins[] = {
        ENC_LEFT_A_PIN,
        ENC_LEFT_B_PIN,
        ENC_RIGHT_A_PIN,
        ENC_RIGHT_B_PIN
    };

    UINT index;
    UW core_id;
    UW inte_reg;
    ER error;

    if (g_encoder_ready != FALSE)
    {
        return E_OBJ;
    }

    core_id = in_w(ENC_CPUID) & 1U;

    if (core_id == 0U)
    {
        inte_reg = ENC_PROC0_INTE0;
        g_encoder_ints_reg = ENC_PROC0_INTS0;
    }
    else
    {
        inte_reg = ENC_PROC1_INTE0;
        g_encoder_ints_reg = ENC_PROC1_INTS0;
    }

    DisableInt(ENC_IRQ_NUMBER);

    clr_w(inte_reg, ENC_EDGE_MASK);

    for (index = 0U; index < 4U; index++)
    {
        error = gpio_set_pin(encoder_pins[index], GPIO_MODE_IN);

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

    g_encoder_left_count = 0;
    g_encoder_right_count = 0;

    out_w(ENC_INTR0, ENC_EDGE_MASK);
    ClearInt(ENC_IRQ_NUMBER);

    set_w(inte_reg, ENC_EDGE_MASK);
    EnableInt(ENC_IRQ_NUMBER, ENC_IRQ_PRIORITY);

    g_encoder_ready = TRUE;

    return E_OK;
}

void encoder_get_counts(encoder_counts_t *p_counts)
{
    if (p_counts == NULL)
    {
        return;
    }

    DisableInt(ENC_IRQ_NUMBER);

    p_counts->left = g_encoder_left_count;
    p_counts->right = g_encoder_right_count;

    if (g_encoder_ready != FALSE)
    {
        EnableInt(ENC_IRQ_NUMBER, ENC_IRQ_PRIORITY);
    }
}

void encoder_reset_counts(void)
{
    DisableInt(ENC_IRQ_NUMBER);

    g_encoder_left_count = 0;
    g_encoder_right_count = 0;

    if (g_encoder_ready != FALSE)
    {
        EnableInt(ENC_IRQ_NUMBER, ENC_IRQ_PRIORITY);
    }
}