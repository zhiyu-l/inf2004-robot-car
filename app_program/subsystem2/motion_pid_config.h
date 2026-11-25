#ifndef MOTION_PID_CONFIG_H
#define MOTION_PID_CONFIG_H
/* Initial, UNCALIBRATED gains, not measured/tuned performance claims.
 * Units: P duty/(mm/s), I duty/mm, D duty*s/(mm/s).
 * Set KD to zero to use PI. Derivative is filtered and taken on measurement.
 */
#define S2_PID_KP 0.08f
#define S2_PID_KI 0.12f
#define S2_PID_KD 0.001f
#define S2_PID_D_FILTER_S 0.10f
#define S2_PID_PERIOD_MS 50U
#define S2_PID_MAX_GAP_MS 250U
#define S2_PID_NO_EDGE_MS 1000U
/* Conservative commissioning cap. Higher requested speeds may be unreachable. */
#define S2_PID_MAX_DUTY 60.0f
#define S2_PID_I_LIMIT 30.0f
#define S2_PID_SPEED_FILTER_S 0.10f
#define S2_PID_WHEEL_CIRCUMFERENCE_UM 232478U
#define S2_PID_LEFT_CPR 630U
#define S2_PID_RIGHT_CPR 630U
#define S2_PID_LEFT_FORWARD_SIGN (-1)
#define S2_PID_RIGHT_FORWARD_SIGN 1
#define S2_PID_FORWARD_LEFT_TRIM 0.0f
#define S2_PID_FORWARD_RIGHT_TRIM 2.0f
#define S2_PID_REVERSE_LEFT_TRIM 0.0f
#define S2_PID_REVERSE_RIGHT_TRIM 16.0f
#endif
