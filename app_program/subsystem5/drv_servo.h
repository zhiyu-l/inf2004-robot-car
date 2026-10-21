/* Buddy 5 servo driver: owns the GP15 scan-servo PWM output. */
#ifndef S5_DRV_SERVO_H
#define S5_DRV_SERVO_H

#include <tk/tkernel.h>

#define S5_SERVO_PIN (15U)

ER s5_servo_init(void);
ER s5_servo_set_pulse_us(UINT pulse_us);

#endif
