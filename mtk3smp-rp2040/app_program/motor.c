#include <sys/machine.h>
#include "motor.h"
#include <bsp/libbsp.h>
#include <tm/tmonitor.h>

#define MOTOR_M1_A_PIN    (8U)
#define MOTOR_M1_B_PIN    (9U)
#define MOTOR_M2_A_PIN    (10U)
#define MOTOR_M2_B_PIN    (11U)

#define MOTOR_PWM_TOP     (6249U)
#define MOTOR_PWM_DIV     (1U << 4)

static BOOL motor_ready = FALSE;

static const UINT motor_pins[] =
{
    MOTOR_M1_A_PIN,
    MOTOR_M1_B_PIN,
    MOTOR_M2_A_PIN,
    MOTOR_M2_B_PIN
};

static void motor_configure_slice(UW slice_base)
{
    /* Disable before changing the counter configuration. */
    out_w(slice_base + PWM_CHx_CSR, 0U);

    out_w(slice_base + PWM_CHx_DIV, MOTOR_PWM_DIV);
    out_w(slice_base + PWM_CHx_CTR, 0U);
    out_w(slice_base + PWM_CHx_CC, 0U);
    out_w(slice_base + PWM_CHx_TOP, MOTOR_PWM_TOP);
}

static void motor_print_pwm(UINT motor, UW slice_base)
{
    UINT pin_a;
    UINT pin_b;
    UW counter_before;
    UW counter_after;

    pin_a = (motor == MOTOR_1) ?
            MOTOR_M1_A_PIN : MOTOR_M2_A_PIN;
    pin_b = pin_a + 1U;

    counter_before = in_w(slice_base + PWM_CHx_CTR);
    tk_dly_tsk(1);
    counter_after = in_w(slice_base + PWM_CHx_CTR);

    tm_printf(
        (UB *)"[pwm] M%u CSR=%08x DIV=%08x TOP=%u CC=%08x\n",
        motor,
        (UINT)in_w(slice_base + PWM_CHx_CSR),
        (UINT)in_w(slice_base + PWM_CHx_DIV),
        (UINT)in_w(slice_base + PWM_CHx_TOP),
        (UINT)in_w(slice_base + PWM_CHx_CC)
    );

    tm_printf(
        (UB *)"[pwm] GP%u CTRL=%08x GP%u CTRL=%08x CTR=%u->%u\n",
        pin_a,
        (UINT)in_w(GPIO_CTRL(pin_a)),
        pin_b,
        (UINT)in_w(GPIO_CTRL(pin_b)),
        (UINT)counter_before,
        (UINT)counter_after
    );
}

ER motor_init(void)
{
    UINT index;
    UINT attempt;
    ER error;

    motor_ready = FALSE;

    /* Preload all GPIO output latches low. */
    for (index = 0U; index < 4U; index++)
    {
        error = gpio_set_val(motor_pins[index], 0U);

        if (error != E_OK)
        {
            return error;
        }
    }

    /* Keep motor inputs low while preparing PWM. */
    for (index = 0U; index < 4U; index++)
    {
        error = gpio_set_pin(motor_pins[index], GPIO_MODE_OUT);

        if (error != E_OK)
        {
            return error;
        }
    }

    tm_printf(
        (UB *)"[pwm] before release RESET=%08x DONE=%08x\n",
        (UINT)in_w(RESETS_RESET),
        (UINT)in_w(RESETS_RESET_DONE)
    );

    /* Release only PWM from reset. */
    clr_w(RESETS_RESET, RESETS_RESET_PWM);

    /* Wait up to approximately 100 ms for PWM to become ready. */
    for (attempt = 0U; attempt < 100U; attempt++)
    {
        if ((in_w(RESETS_RESET_DONE) & RESETS_RESET_PWM) != 0U)
        {
            break;
        }

        tk_dly_tsk(1);
    }

    if ((in_w(RESETS_RESET_DONE) & RESETS_RESET_PWM) == 0U)
    {
        tm_printf((UB *)"[pwm] reset release timed out\n");
        return E_TMOUT;
    }

    tm_printf(
        (UB *)"[pwm] after release RESET=%08x DONE=%08x\n",
        (UINT)in_w(RESETS_RESET),
        (UINT)in_w(RESETS_RESET_DONE)
    );

    motor_configure_slice(PWM_CH4_BASE);
    motor_configure_slice(PWM_CH5_BASE);

    /* Select PWM only after both channels are configured to zero. */
    for (index = 0U; index < 4U; index++)
    {
        error = pwm_set_pin(motor_pins[index]);

        if (error != E_OK)
        {
            return error;
        }
    }

    out_w(PWM_CH4_BASE + PWM_CHx_CSR, PWM_CH_CSR_EN);
    out_w(PWM_CH5_BASE + PWM_CHx_CSR, PWM_CH_CSR_EN);

    motor_ready = TRUE;

    tm_printf((UB *)"[pwm] initial configuration\n");
    motor_print_pwm(MOTOR_1, PWM_CH4_BASE);
    motor_print_pwm(MOTOR_2, PWM_CH5_BASE);

    return E_OK;
}

ER motor_stop_all(void)
{
    /* Command zero duty on both channels of both slices. */
    out_w(PWM_CH4_BASE + PWM_CHx_CC, 0U);
    out_w(PWM_CH5_BASE + PWM_CHx_CC, 0U);

    return E_OK;
}

ER motor_set_duty(UINT motor, INT duty_percent)
{
    UW slice_base;
    UW level;
    UW compare_value;

    if (motor_ready == FALSE)
    {
        return E_OBJ;
    }

    if ((duty_percent < -100) || (duty_percent > 100))
    {
        return E_PAR;
    }

    switch (motor)
    {
    case MOTOR_1:
        slice_base = PWM_CH4_BASE;
        break;

    case MOTOR_2:
        slice_base = PWM_CH5_BASE;
        break;

    default:
        return E_PAR;
    }

    /*
     * Invert the electrical direction to match the observed wiring:
     * positive API duty means forward; negative means backward.
     */
    duty_percent = -duty_percent;

    if (duty_percent >= 0)
    {
        level = ((MOTOR_PWM_TOP + 1U) *
                 (UW)duty_percent) / 100U;

        /* Channel A active; channel B low. */
        compare_value = level;
    }
    else
    {
        level = ((MOTOR_PWM_TOP + 1U) *
                 (UW)(-duty_percent)) / 100U;

        /* Channel B active; channel A low. */
        compare_value = level << 16;
    }

    /*
     * Retain the diagnostic per-command configuration for now.
     * Only the motor task should own these slices.
     */
    motor_configure_slice(slice_base);

    /* Load the requested duty before enabling the counter. */
    out_w(slice_base + PWM_CHx_CC, compare_value);
    out_w(slice_base + PWM_CHx_CSR, PWM_CH_CSR_EN);

    motor_print_pwm(motor, slice_base);

    return E_OK;
}