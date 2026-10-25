/* Buddy 5 servo driver: owns the GP15 scan-servo PWM output. */
#ifndef S5_DRV_SERVO_H
#define S5_DRV_SERVO_H

#include <stdint.h>
#include <tk/tkernel.h>

#define S5_SERVO_PIN (15U)

/*
 * Set from measured servo sweep before enabling geometric profiling.
 * For pulse_delta_us over angle_delta_deg_x10:
 *   value = pulse_delta_us * 100 / angle_delta_deg_x10
 */
#define S5_SERVO_PULSE_US_PER_DEGREE_X10 (100U)
/* Angle convention: negative = left, positive = right. */
#define S5_SERVO_PULSE_TO_ANGLE_SIGN (1)
/* Enable only with motors disconnected or after a stop-before-scan interface. */
#define S5_OBSTACLE_DENSE_SWEEP_ENABLE (0U)

ER s5_servo_init(void);
ER s5_servo_set_pulse_us(uint16_t pulse_us);

#endif
