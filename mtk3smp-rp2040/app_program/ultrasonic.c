#include <tk/tkernel.h>
#include <bsp/libbsp.h>

#include "ultrasonic.h"

static bool g_ultrasonic_ready = false;

ER ultrasonic_init(void)
{
    ER error;

    error = gpio_set_val(ULTRASONIC_TRIG_PIN, 0U);
    if (error != E_OK)
    {
        return error;
    }

    error = gpio_set_pin(ULTRASONIC_TRIG_PIN, GPIO_MODE_OUT);
    if (error != E_OK)
    {
        return error;
    }

    error = gpio_set_pin(ULTRASONIC_ECHO_PIN, GPIO_MODE_IN);
    if (error != E_OK)
    {
        return error;
    }

    g_ultrasonic_ready = true;
    return E_OK;
}

ultrasonic_status_t ultrasonic_read(ultrasonic_reading_t *reading)
{
    if (reading == 0)
    {
        return ULTRASONIC_INVALID;
    }

    reading->distance_cm = 0.0f;
    reading->valid = false;

    if (!g_ultrasonic_ready)
    {
        return ULTRASONIC_INVALID;
    }

    return ULTRASONIC_TIMEOUT;
}
