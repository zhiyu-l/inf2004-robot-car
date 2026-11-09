/* Buddy 5 optional servo calibration task retained for bench testing. */
#include <stdint.h>
#include <sys/machine.h>
#include <tk/tkernel.h>
#include <tm/tmonitor.h>
#include <bsp/libbsp.h>

#include "drv_servo.h"
#include "servo_test.h"

#define S5_SERVO_PIN                 (15U)
#define S5_SERVO_PWM_SLICE           (7U)
#define S5_SERVO_PWM_DIV             (640U)
#define S5_SERVO_PWM_TOP             (62499U)
#define S5_SERVO_RIGHT_US            (S5_SERVO_FORWARD_PULSE_US - 200U)
#define S5_SERVO_LEFT_US             (S5_SERVO_FORWARD_PULSE_US + 200U)
#define S5_SERVO_CENTRE_US           (S5_SERVO_FORWARD_PULSE_US)
#define S5_SERVO_RESET_WAIT_LIMIT    (100U)

#define S5_SERVO_PWM_CSR             (PWM_BASE + PWM_CHx_CSR + (S5_SERVO_PWM_SLICE * 0x14U))
#define S5_SERVO_PWM_DIV_REG         (PWM_BASE + PWM_CHx_DIV + (S5_SERVO_PWM_SLICE * 0x14U))
#define S5_SERVO_PWM_CC              (PWM_BASE + PWM_CHx_CC + (S5_SERVO_PWM_SLICE * 0x14U))
#define S5_SERVO_PWM_TOP_REG         (PWM_BASE + PWM_CHx_TOP + (S5_SERVO_PWM_SLICE * 0x14U))

static void s5_servo_set_pulse(uint16_t pulse_us)
{
    UW compare;

    compare = ((UW)pulse_us * (S5_SERVO_PWM_TOP + 1U)) / 20000U;
    pwm_set_cc(S5_SERVO_PIN, compare);
}

static ER s5_servo_test_init(void)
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
    s5_servo_set_pulse(S5_SERVO_CENTRE_US);
    out_w(S5_SERVO_PWM_CSR, PWM_CH_CSR_EN);

    return E_OK;
}

EXPORT void s5_servo_test_task(INT start_code, void *p_context)
{
    ER error;

    (void)start_code;
    (void)p_context;

    error = s5_servo_test_init();
    if (error != E_OK) {
        tm_printf((UB *)"Buddy 5 servo init failed: %d\n", error);
        tk_ext_tsk();
    }

    tm_printf((UB *)"Buddy 5 servo test started on GP15\n");
    while (1) {
        s5_servo_set_pulse(S5_SERVO_LEFT_US);
        tk_dly_tsk(1500);
        s5_servo_set_pulse(S5_SERVO_RIGHT_US);
        tk_dly_tsk(1500);
        s5_servo_set_pulse(S5_SERVO_CENTRE_US);
        tk_dly_tsk(2000);
    }
}
