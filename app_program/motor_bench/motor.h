#ifndef MOTOR_H
#define MOTOR_H

#include <tk/tkernel.h>

/* Valid motor identifiers. */
#define MOTOR_1    (1U)
#define MOTOR_2    (2U)

/*
 * Initialise the motor GPIO and PWM hardware.
 * Must succeed before motor_set_duty() is called.
 *
 * Call from task context.
 * Returns E_OK on success, otherwise a kernel/BSP error code.
 */
ER motor_init(void);

/*
 * Command zero PWM output on both motors.
 *
 * Whether this causes braking or coasting depends on the
 * motor driver's electrical truth table.
 *
 * Returns E_OK on success.
 */
ER motor_stop_all(void);

/*
 * Set one motor's signed duty command.
 *
 * motor:
 *     MOTOR_1 or MOTOR_2.
 *
 * duty_percent:
 *     -100 to +100 inclusive.
 *     Positive and negative select opposite electrical directions.
 *     Zero commands zero PWM output.
 *
 * Call from task context and from one owning task only.
 *
 * Returns:
 *     E_OK  - command applied.
 *     E_OBJ - motor driver is not initialised.
 *     E_PAR - invalid motor identifier or duty command.
 *
 * Representation:
 *     The kernel-compatible argument types are retained at the
 *     API boundary. Compact storage of application data is
 *     handled inside the implementation and motion structures.
 */
ER motor_set_duty(UINT motor, INT duty_percent);

#endif /* MOTOR_H */