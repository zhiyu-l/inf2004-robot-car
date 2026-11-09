/* Buddy 5 ultrasonic driver: bounded bench timing for one HC-SR04P reading. */
#include <tk/tkernel.h>
#include <tk/syslib.h>
#include <bsp/libbsp.h>
#include <sys/machine.h>
#include <tm/tmonitor.h>

#include "drv_ultrasonic.h"
#if defined(TM_WIFI_CYW43)
#include "drv_ultrasonic_pio.h"
#endif

#define S5_TRIGGER_US       (10U)
/* Some no-target HC-SR04P echo pulses can remain high for about 46 ms. */
#define S5_TIMEOUT_US       (50000U)
#define S5_MIN_DISTANCE_X10 (20U)
#define S5_MAX_DISTANCE_X10 (4000U)
#define S5_MIN_ECHO_US      ((S5_MIN_DISTANCE_X10 * 58U) / 10U)
#if defined(TM_WIFI_CYW43)
#define S5_PIO_LOOP_US      (2U)
#define S5_PIO_OVERHEAD_US  (2U)
#endif

static struct
{
	uint8_t ready : 1;
	uint8_t invalid_reported : 1;
	uint8_t over_range_reported : 1;
} g_s5_ultrasonic_state;

static void s5_report_timeout(const char *phase, uint8_t echo_high)
{
    tm_printf((UB *)"[S5 ULTRA] timeout phase=%s echo=%s limit=%u us\n",
              (UB *)phase,
              echo_high != 0U ? (UB *)"HIGH" : (UB *)"LOW",
              (UINT)S5_TIMEOUT_US);
}

ER s5_ultrasonic_init(void)
{
    ER error;

    error = gpio_set_pin(S5_ULTRASONIC_TRIG_PIN, GPIO_MODE_OUT);
    if (error != E_OK) return error;
    error = gpio_set_val(S5_ULTRASONIC_TRIG_PIN, 0U);
    if (error != E_OK) return error;
    error = gpio_set_pin(S5_ULTRASONIC_ECHO_PIN, GPIO_MODE_IN);
    if (error != E_OK) return error;
    clr_w(GPIO(S5_ULTRASONIC_ECHO_PIN), GPIO_PUE);
    set_w(GPIO(S5_ULTRASONIC_ECHO_PIN), GPIO_PDE);

#if defined(TM_WIFI_CYW43)
    if (!s5_ultrasonic_pio_init(S5_ULTRASONIC_ECHO_PIN)) return E_SYS;
#endif

    g_s5_ultrasonic_state.ready = 1U;
    g_s5_ultrasonic_state.invalid_reported = 0U;
    g_s5_ultrasonic_state.over_range_reported = 0U;
    return E_OK;
}

s5_ultrasonic_status_t s5_ultrasonic_read(s5_ultrasonic_reading_t *reading)
{
    UW elapsed_us;
    UW wait_start_us;
#if !defined(TM_WIFI_CYW43)
    UW echo_start_us;
#else
    uint32_t captured_count;
#endif
    uint16_t distance_cm_x10;

    if (reading == 0) return S5_ULTRASONIC_INVALID;

    reading->distance_cm_x10 = 0U;
    reading->valid = 0U;

    if (g_s5_ultrasonic_state.ready == 0U) return S5_ULTRASONIC_INVALID;

    wait_start_us = in_w(TIMER_TIMERAWL);
    while (gpio_get_val(S5_ULTRASONIC_ECHO_PIN) != 0U)
    {
        if ((UW)(in_w(TIMER_TIMERAWL) - wait_start_us) >= S5_TIMEOUT_US)
        {
            s5_report_timeout("before-trigger-echo-not-low", 1U);
            return S5_ULTRASONIC_TIMEOUT;
        }
    }

    gpio_set_val(S5_ULTRASONIC_TRIG_PIN, 0U);
    WaitUsec(2U);
#if defined(TM_WIFI_CYW43)
    if (!s5_ultrasonic_pio_start()) return S5_ULTRASONIC_INVALID;
#endif
    gpio_set_val(S5_ULTRASONIC_TRIG_PIN, 1U);
    WaitUsec(S5_TRIGGER_US);
    gpio_set_val(S5_ULTRASONIC_TRIG_PIN, 0U);

#if defined(TM_WIFI_CYW43)
    wait_start_us = in_w(TIMER_TIMERAWL);
    while (!s5_ultrasonic_pio_read(&captured_count))
    {
        if ((UW)(in_w(TIMER_TIMERAWL) - wait_start_us) >= S5_TIMEOUT_US)
        {
            s5_ultrasonic_pio_stop();
            s5_report_timeout("pio-no-capture",
                              gpio_get_val(S5_ULTRASONIC_ECHO_PIN));
            return S5_ULTRASONIC_TIMEOUT;
        }
    }

    s5_ultrasonic_pio_stop();
    /* Each high-count iteration takes two 1 us PIO cycles. */
    elapsed_us = ((UW)(UINT32_MAX - captured_count) * S5_PIO_LOOP_US) +
                 S5_PIO_OVERHEAD_US;
#else
    wait_start_us = in_w(TIMER_TIMERAWL);
    while (gpio_get_val(S5_ULTRASONIC_ECHO_PIN) == 0U)
    {
        if ((UW)(in_w(TIMER_TIMERAWL) - wait_start_us) >= S5_TIMEOUT_US)
        {
            s5_report_timeout("echo-did-not-rise", 0U);
            return S5_ULTRASONIC_TIMEOUT;
        }
    }

    echo_start_us = in_w(TIMER_TIMERAWL);
    while (gpio_get_val(S5_ULTRASONIC_ECHO_PIN) != 0U)
    {
        elapsed_us = (UW)(in_w(TIMER_TIMERAWL) - echo_start_us);
        if (elapsed_us >= S5_TIMEOUT_US)
        {
            s5_report_timeout("echo-did-not-fall", 1U);
            return S5_ULTRASONIC_TIMEOUT;
        }
    }

    elapsed_us = (UW)(in_w(TIMER_TIMERAWL) - echo_start_us);
#endif
    distance_cm_x10 = (uint16_t)((elapsed_us * 10U) / 58U);
    if (elapsed_us < S5_MIN_ECHO_US)
    {
        if (g_s5_ultrasonic_state.invalid_reported == 0U)
        {
            g_s5_ultrasonic_state.invalid_reported = 1U;
            tm_printf((UB *)"[S5] diagnostic echo=%u us range=%u.%u cm\n",
                      elapsed_us,
                      (UINT)(distance_cm_x10 / 10U),
                      (UINT)(distance_cm_x10 % 10U));
        }
        return S5_ULTRASONIC_INVALID;
    }

    if (distance_cm_x10 > S5_MAX_DISTANCE_X10)
    {
        if (g_s5_ultrasonic_state.over_range_reported == 0U)
        {
            g_s5_ultrasonic_state.over_range_reported = 1U;
            tm_printf((UB *)"[S5 ULTRA] over-range echo=%u us range>%u.%u cm; "
                      "using max-range bound\n",
                      elapsed_us,
                      (UINT)(S5_MAX_DISTANCE_X10 / 10U),
                      (UINT)(S5_MAX_DISTANCE_X10 % 10U));
        }
        reading->distance_cm_x10 = S5_MAX_DISTANCE_X10;
        reading->valid = 1U;
        return S5_ULTRASONIC_OK;
    }

    reading->distance_cm_x10 = distance_cm_x10;
    reading->valid = 1U;
    return S5_ULTRASONIC_OK;
}
