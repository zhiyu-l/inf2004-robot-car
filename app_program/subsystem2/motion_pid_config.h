#ifndef MOTION_PID_CONFIG_H
#define MOTION_PID_CONFIG_H
/* Default is legacy duty control. Opt in only for commissioning builds. */
#ifndef S2_PID_ENABLED
#define S2_PID_ENABLED 0
#endif
#if S2_PID_ENABLED != 0 && S2_PID_ENABLED != 1
#error S2_PID_ENABLED_must_be_0_or_1
#endif
/* Engineering guard, NOT a measured minimum sustainable speed. */
#define S2_PID_MIN_SPEED_MM_S 100U
/* Candidate informed by unloaded endpoint ratios, NOT an identified slope. */
#define S2_PID_FF_DUTY_PER_MM_S 0.11f
/* Starting assistance only, removed on first observed encoder progress or expiry.
 * Values inherited from old duty settings, not measured breakaway thresholds. */
#define S2_PID_STARTUP_MS 200U
#define S2_PID_START_LEFT_DUTY 20.0f
#define S2_PID_START_RIGHT_FORWARD_DUTY 22.0f
#define S2_PID_START_RIGHT_REVERSE_DUTY 36.0f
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
