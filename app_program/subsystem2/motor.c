#include <sys/machine.h>
#include <tk/tkernel.h>
#include <bsp/libbsp.h>
#include <tm/tmonitor.h>
#include <stdint.h>

#include "motor.h"

#define MOTOR_M1_A_PIN               (8U)
#define MOTOR_M1_B_PIN               (9U)
#define MOTOR_M2_A_PIN               (10U)
#define MOTOR_M2_B_PIN               (11U)

#define MOTOR_PWM_TOP                (6249U)
#define MOTOR_PWM_DIV                (1U << 4)

#define MOTOR_PIN_COUNT              (4U)
#define MOTOR_RESET_WAIT_LIMIT       (100U)
#define MOTOR_DUTY_MAX_PERCENT       (100)
#define MOTOR_PWM_LEVEL_MAX          (MOTOR_PWM_TOP + 1U)

/*
 * Application state:
 * ready has two valid values and therefore requires one bit.
 *
 * The compiler still allocates an addressable storage unit.
 * This declaration does not imply a one-bit sizeof().
 *
 * Access is restricted to one owning task.
 */
typedef struct
{
    uint8_t ready : 1;
} motor_flags_t;

static motor_flags_t g_motor_flags = { 0U };

/*
 * Hardware pin configuration, not runtime application state.
 * GP8 through GP11 fit in uint8_t.
 */
static const uint8_t g_motor_pins[MOTOR_PIN_COUNT] =
{
    MOTOR_M1_A_PIN,
    MOTOR_M1_B_PIN,
    MOTOR_M2_A_PIN,
    MOTOR_M2_B_PIN
};

/*
 * Addresses and register values retain the BSP's UW type.
 */
static void motor_configure_slice(UW slice_base)
{
    out_w(slice_base + PWM_CHx_CSR, 0U);
    out_w(slice_base + PWM_CHx_DIV, MOTOR_PWM_DIV);
    out_w(slice_base + PWM_CHx_CTR, 0U);
    out_w(slice_base + PWM_CHx_CC, 0U);
    out_w(slice_base + PWM_CHx_TOP, MOTOR_PWM_TOP);
}

/*
 * Input is an arithmetic intermediate derived from a validated duty.
 * Its valid range is 0 through 100.
 *
 * Multiplication is explicitly performed using UW so that narrowing
 * application data does not narrow the hardware calculation.
 */
static UW motor_calculate_pwm_level(INT duty_magnitude)
{
    UW level;

    level = (MOTOR_PWM_LEVEL_MAX * (UW)duty_magnitude) /
            (UW)MOTOR_DUTY_MAX_PERCENT;

    if (level > MOTOR_PWM_LEVEL_MAX)
    {
        level = MOTOR_PWM_LEVEL_MAX;
    }

    return level;
}

static void motor_print_pwm_status(UINT motor, UW slice_base)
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

    g_motor_flags.ready = 0U;

    for (index = 0U; index < MOTOR_PIN_COUNT; index++)
    {
        error = gpio_set_val((UINT)g_motor_pins[index], 0U);

        if (error != E_OK)
        {
            return error;
        }
    }

    for (index = 0U; index < MOTOR_PIN_COUNT; index++)
    {
        error = gpio_set_pin(
            (UINT)g_motor_pins[index],
            GPIO_MODE_OUT
        );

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

    clr_w(RESETS_RESET, RESETS_RESET_PWM);

    for (attempt = 0U;
         attempt < MOTOR_RESET_WAIT_LIMIT;
         attempt++)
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

    for (index = 0U; index < MOTOR_PIN_COUNT; index++)
    {
        error = pwm_set_pin((UINT)g_motor_pins[index]);

        if (error != E_OK)
        {
            return error;
        }
    }

    out_w(PWM_CH4_BASE + PWM_CHx_CSR, PWM_CH_CSR_EN);
    out_w(PWM_CH5_BASE + PWM_CHx_CSR, PWM_CH_CSR_EN);

    g_motor_flags.ready = 1U;

    tm_printf((UB *)"[pwm] initial configuration\n");

    motor_print_pwm_status(MOTOR_1, PWM_CH4_BASE);
    motor_print_pwm_status(MOTOR_2, PWM_CH5_BASE);

    return E_OK;
}

ER motor_stop_all(void)
{
    out_w(PWM_CH4_BASE + PWM_CHx_CC, 0U);
    out_w(PWM_CH5_BASE + PWM_CHx_CC, 0U);

    return E_OK;
}

ER motor_set_duty(UINT motor, INT duty_percent)
{
    UW slice_base;
    UW level;
    UW compare_value;

    /*
     * Validated signed duty:
     * -100 through +100 requires eight bits.
     */
    int8_t actual_duty;

    if (g_motor_flags.ready == 0U)
    {
        return E_OBJ;
    }

    /*
     * Validate the original API argument before converting it
     * to the narrower internal representation.
     */
    if ((duty_percent < -MOTOR_DUTY_MAX_PERCENT) ||
        (duty_percent > MOTOR_DUTY_MAX_PERCENT))
    {
        return E_PAR;
    }

    /*
     * Preserve the previously tested electrical direction mapping:
     *
     * Motor 1: actual duty = -requested duty.
     * Motor 2: actual duty = +requested duty.
     */
    switch (motor)
    {
    case MOTOR_1:
        slice_base = PWM_CH4_BASE;
        actual_duty = (int8_t)(-duty_percent);
        break;

    case MOTOR_2:
        slice_base = PWM_CH5_BASE;
        actual_duty = (int8_t)duty_percent;
        break;

    default:
        return E_PAR;
    }

    if (actual_duty >= 0)
    {
        level = motor_calculate_pwm_level((INT)actual_duty);
        compare_value = level;
    }
    else
    {
        level = motor_calculate_pwm_level(-(INT)actual_duty);
        compare_value = level << 16;
    }

    motor_configure_slice(slice_base);
    out_w(slice_base + PWM_CHx_CC, compare_value);
    out_w(slice_base + PWM_CHx_CSR, PWM_CH_CSR_EN);

    // motor_print_pwm_status(motor, slice_base);

    return E_OK;
}