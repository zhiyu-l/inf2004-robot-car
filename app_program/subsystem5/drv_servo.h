/* Buddy 5 servo driver: owns the GP15 scan-servo PWM output. */
#ifndef S5_DRV_SERVO_H
#define S5_DRV_SERVO_H

#include <stdint.h>
#include <tk/tkernel.h>

#define S5_SERVO_PIN (15U)
/* Provisional chassis-forward reference; confirm with the physical sweep. */
#define S5_SERVO_FORWARD_PULSE_US (1600U)

/* Dense sweep runs only after Buddy 5 has received confirmation that the car stopped. */
#define S5_OBSTACLE_DENSE_SWEEP_ENABLE (1U)

ER s5_servo_init(void);
ER s5_servo_set_pulse_us(uint16_t pulse_us);

#endif
