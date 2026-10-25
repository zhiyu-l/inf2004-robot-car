/* Buddy 5 HC-SR04P interface: GP6 trigger, GP7 echo, packed readings. */
#ifndef S5_DRV_ULTRASONIC_H
#define S5_DRV_ULTRASONIC_H

#include <stdint.h>
#include <tk/tkernel.h>

#define S5_ULTRASONIC_TRIG_PIN (6U)
#define S5_ULTRASONIC_ECHO_PIN (7U)

typedef uint8_t s5_ultrasonic_status_t;

enum
{
    S5_ULTRASONIC_OK = 0,
    S5_ULTRASONIC_TIMEOUT,
    S5_ULTRASONIC_INVALID,
    S5_ULTRASONIC_SERVO_ERROR
};

typedef struct
{
    uint16_t distance_cm_x10 : 12;
    uint16_t valid : 1;
} s5_ultrasonic_reading_t;

ER s5_ultrasonic_init(void);
s5_ultrasonic_status_t s5_ultrasonic_read(s5_ultrasonic_reading_t *reading);

#endif
