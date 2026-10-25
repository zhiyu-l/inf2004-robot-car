/* Buddy 5 ultrasonic driver: bounded bench timing for one HC-SR04P reading. */
#include <tk/tkernel.h>
#include <tk/syslib.h>
#include <bsp/libbsp.h>

#include "drv_ultrasonic.h"

#define S5_TRIGGER_US       (10U)
#define S5_TIMEOUT_US       (30000U)
#define S5_MIN_DISTANCE_X10 (20U)
#define S5_MAX_DISTANCE_X10 (4000U)

static struct
{
	uint8_t ready : 1;
} g_s5_ultrasonic_state;

ER s5_ultrasonic_init(void)
{
    ER error;

    error = gpio_set_pin(S5_ULTRASONIC_TRIG_PIN, GPIO_MODE_OUT);
    if (error != E_OK) return error;
    error = gpio_set_val(S5_ULTRASONIC_TRIG_PIN, 0U);
    if (error != E_OK) return error;
    error = gpio_set_pin(S5_ULTRASONIC_ECHO_PIN, GPIO_MODE_IN);
    if (error != E_OK) return error;

    g_s5_ultrasonic_state.ready = 1U;
    return E_OK;
}

s5_ultrasonic_status_t s5_ultrasonic_read(s5_ultrasonic_reading_t *reading)
{
    UW elapsed_us;
    uint16_t distance_cm_x10;

    if (reading == 0) return S5_ULTRASONIC_INVALID;

    reading->distance_cm_x10 = 0U;
    reading->valid = 0U;

    if (g_s5_ultrasonic_state.ready == 0U) return S5_ULTRASONIC_INVALID;

    gpio_set_val(S5_ULTRASONIC_TRIG_PIN, 0U);
    WaitUsec(2U);
    gpio_set_val(S5_ULTRASONIC_TRIG_PIN, 1U);
    WaitUsec(S5_TRIGGER_US);
    gpio_set_val(S5_ULTRASONIC_TRIG_PIN, 0U);

    elapsed_us = 0U;
    while (gpio_get_val(S5_ULTRASONIC_ECHO_PIN) == 0U)
    {
        WaitUsec(1U);
        if (++elapsed_us >= S5_TIMEOUT_US) return S5_ULTRASONIC_TIMEOUT;
    }

    elapsed_us = 0U;
    while (gpio_get_val(S5_ULTRASONIC_ECHO_PIN) != 0U)
    {
        WaitUsec(1U);
        if (++elapsed_us >= S5_TIMEOUT_US) return S5_ULTRASONIC_TIMEOUT;
    }

    distance_cm_x10 = (uint16_t)((elapsed_us * 10U) / 58U);
    if (distance_cm_x10 < S5_MIN_DISTANCE_X10 ||
        distance_cm_x10 > S5_MAX_DISTANCE_X10)
    {
        return S5_ULTRASONIC_INVALID;
    }

    reading->distance_cm_x10 = distance_cm_x10;
    reading->valid = 1U;
    return S5_ULTRASONIC_OK;
}
