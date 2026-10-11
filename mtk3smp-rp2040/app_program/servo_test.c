#include <sys/machine.h>
#include <tk/tkernel.h>
#include <tm/tmonitor.h>
#include <bsp/libbsp.h>

#include "servo_test.h"

#define SERVO_PIN                 (15U)
#define SERVO_PWM_SLICE           (7U)
#define SERVO_PWM_DIV             (640U)
#define SERVO_PWM_TOP             (62499U)
#define SERVO_TEST_LEFT_PULSE_US  (1300U)
#define SERVO_TEST_RIGHT_PULSE_US (1700U)
#define SERVO_CENTRE_PULSE_US     (1500U)
#define SERVO_RESET_WAIT_LIMIT    (100U)

#define SERVO_PWM_CSR             (PWM_BASE + PWM_CHx_CSR + (SERVO_PWM_SLICE * 0x14U))
#define SERVO_PWM_DIV_REG         (PWM_BASE + PWM_CHx_DIV + (SERVO_PWM_SLICE * 0x14U))
#define SERVO_PWM_CC              (PWM_BASE + PWM_CHx_CC + (SERVO_PWM_SLICE * 0x14U))
#define SERVO_PWM_TOP_REG         (PWM_BASE + PWM_CHx_TOP + (SERVO_PWM_SLICE * 0x14U))

static void servo_set_pulse_us(UINT pulse_us)
{
    UW compare;

    compare = ((UW)pulse_us * (SERVO_PWM_TOP + 1U)) / 20000U;
    pwm_set_cc(SERVO_PIN, compare);
}

static ER servo_init(void)
{
    UINT attempt;
    ER error;

    clr_w(RESETS_RESET, RESETS_RESET_PWM);
    for (attempt = 0U; attempt < SERVO_RESET_WAIT_LIMIT; attempt++)
    {
        if ((in_w(RESETS_RESET_DONE) & RESETS_RESET_PWM) != 0U)
        {
            break;
        }

        tk_dly_tsk(1);
    }

    if ((in_w(RESETS_RESET_DONE) & RESETS_RESET_PWM) == 0U)
    {
        return E_TMOUT;
    }

    error = pwm_set_pin(SERVO_PIN);
    if (error != E_OK)
    {
        return error;
    }

    out_w(SERVO_PWM_CSR, 0U);
    out_w(SERVO_PWM_DIV_REG, SERVO_PWM_DIV);
    out_w(SERVO_PWM_TOP_REG, SERVO_PWM_TOP);
    out_w(SERVO_PWM_CC, 0U);
    servo_set_pulse_us(SERVO_CENTRE_PULSE_US);
    out_w(SERVO_PWM_CSR, PWM_CH_CSR_EN);

    return E_OK;
}

EXPORT void servo_test_task(INT start_code, void *p_context)
{
    ER error;

    (void)start_code;
    (void)p_context;

    error = servo_init();
    if (error != E_OK)
    {
        tm_printf((UB *)"servo_init failed: %d\n", error);
        tk_ext_tsk();
    }

    tm_printf((UB *)"servo_test_task started on GP15\n");
    tm_printf((UB *)"Servo commanded to centre: %u us\n",
              SERVO_CENTRE_PULSE_US);

    while (1)
    {
        tm_printf((UB *)"Servo test: 1300 us\n");
        servo_set_pulse_us(SERVO_TEST_LEFT_PULSE_US);
        tk_dly_tsk(1500);

        tm_printf((UB *)"Servo test: 1700 us\n");
        servo_set_pulse_us(SERVO_TEST_RIGHT_PULSE_US);
        tk_dly_tsk(1500);

        tm_printf((UB *)"Servo test: 1500 us centre\n");
        servo_set_pulse_us(SERVO_CENTRE_PULSE_US);
        tk_dly_tsk(2000);
    }
}
