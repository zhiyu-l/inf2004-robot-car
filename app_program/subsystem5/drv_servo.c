/* Buddy 5 servo driver: configures 50 Hz PWM and calibrated scan positions. */
#include <sys/machine.h>
#include <tk/tkernel.h>
#include <bsp/libbsp.h>

#include "drv_servo.h"

#define S5_SERVO_PWM_SLICE        (7U)
#define S5_SERVO_PWM_DIV          (640U)
#define S5_SERVO_PWM_TOP          (62499U)
#define S5_SERVO_RESET_WAIT_LIMIT (100U)
#define S5_SERVO_MIN_PULSE_US     (900U)
#define S5_SERVO_MAX_PULSE_US     (2200U)

#define S5_SERVO_PWM_CSR     (PWM_BASE + PWM_CHx_CSR + (S5_SERVO_PWM_SLICE * 0x14U))
#define S5_SERVO_PWM_DIV_REG (PWM_BASE + PWM_CHx_DIV + (S5_SERVO_PWM_SLICE * 0x14U))
#define S5_SERVO_PWM_CC      (PWM_BASE + PWM_CHx_CC + (S5_SERVO_PWM_SLICE * 0x14U))
#define S5_SERVO_PWM_TOP_REG (PWM_BASE + PWM_CHx_TOP + (S5_SERVO_PWM_SLICE * 0x14U))

ER s5_servo_init(void)
{
    uint8_t attempt;
    ER error;

    clr_w(RESETS_RESET, RESETS_RESET_PWM);
    for (attempt = 0U; attempt < S5_SERVO_RESET_WAIT_LIMIT; attempt++) {
        if ((in_w(RESETS_RESET_DONE) & RESETS_RESET_PWM) != 0U) break;
        tk_dly_tsk(1);
    }
    if ((in_w(RESETS_RESET_DONE) & RESETS_RESET_PWM) == 0U) return E_TMOUT;

    error = pwm_set_pin(S5_SERVO_PIN);
    if (error != E_OK) return error;

    out_w(S5_SERVO_PWM_CSR, 0U);
    out_w(S5_SERVO_PWM_DIV_REG, S5_SERVO_PWM_DIV);
    out_w(S5_SERVO_PWM_TOP_REG, S5_SERVO_PWM_TOP);
    out_w(S5_SERVO_PWM_CC, 0U);
    out_w(S5_SERVO_PWM_CSR, PWM_CH_CSR_EN);

    return s5_servo_set_pulse_us(S5_SERVO_FORWARD_PULSE_US);
}

ER s5_servo_set_pulse_us(uint16_t pulse_us)
{
    UW compare;

    if (pulse_us < S5_SERVO_MIN_PULSE_US ||
        pulse_us > S5_SERVO_MAX_PULSE_US)
    {
        return E_PAR;
    }

    compare = ((UW)pulse_us * (S5_SERVO_PWM_TOP + 1U)) / 20000U;
    return pwm_set_cc(S5_SERVO_PIN, compare);
}
