#ifndef MOTOR_H
#define MOTOR_H

#include <tk/tkernel.h>

#define MOTOR_1                     (1U)
#define MOTOR_2                     (2U)

/*
 * duty_percent: -100 to 100.
 * Positive and negative select opposite electrical directions.
 * Zero commands braking.
 *
 * Call from one owning task only.
 */
ER motor_init(void);
ER motor_stop_all(void);
ER motor_set_duty(UINT motor, INT duty_percent);

#endif /* MOTOR_H */