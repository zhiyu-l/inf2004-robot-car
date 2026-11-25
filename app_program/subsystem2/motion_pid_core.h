#ifndef MOTION_PID_CORE_H
#define MOTION_PID_CORE_H
#include "motion_pid_config.h"
typedef struct { float integral, last_measurement, derivative; int primed; } s2_pid_t;
static inline float s2_limit(float x, float lo, float hi)
{ return x < lo ? lo : (x > hi ? hi : x); }
static inline void s2_pid_reset(s2_pid_t *p)
{ p->integral=0.0f; p->last_measurement=0.0f; p->derivative=0.0f; p->primed=0; }
/* Positive-direction magnitude loop. Caller supplies signed-motion-normalised
 * measurement. Do not reverse a wheel to correct an overspeed error. */
static inline float s2_pid_step(s2_pid_t *p, float target, float measured,
                                float dt, float feedforward)
{
    float error, derivative, candidate, output;
    if (target <= 0.0f) { s2_pid_reset(p); return 0.0f; }
    error=target-measured;
    derivative=p->primed ? -(measured-p->last_measurement)/dt : 0.0f;
    p->derivative += dt/(S2_PID_D_FILTER_S+dt)*(derivative-p->derivative);
    p->last_measurement=measured;
    p->primed=1;
    candidate=s2_limit(p->integral+S2_PID_KI*error*dt,
                       -S2_PID_I_LIMIT, S2_PID_I_LIMIT);
    output=feedforward+S2_PID_KP*error+candidate+S2_PID_KD*p->derivative;
    /* Conditional integration: permit integration only when not driving
     * farther into saturation; still allow it to unwind. */
    if (!((output>S2_PID_MAX_DUTY && error>0.0f) || (output<0.0f && error<0.0f)))
        p->integral=candidate;
    output=feedforward+S2_PID_KP*error+p->integral+S2_PID_KD*p->derivative;
    return s2_limit(output,0.0f,S2_PID_MAX_DUTY);
}
#endif
