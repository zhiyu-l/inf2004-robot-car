#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include <stdbool.h>
#include <tk/tkernel.h>

#define ULTRASONIC_TRIG_PIN (6U)
#define ULTRASONIC_ECHO_PIN (7U)

typedef enum
{
    ULTRASONIC_OK = 0,
    ULTRASONIC_TIMEOUT,
    ULTRASONIC_INVALID
} ultrasonic_status_t;

typedef struct
{
    float distance_cm;
    bool valid;
} ultrasonic_reading_t;

ER ultrasonic_init(void);
ultrasonic_status_t ultrasonic_read(ultrasonic_reading_t *reading);

#endif /* ULTRASONIC_H */
