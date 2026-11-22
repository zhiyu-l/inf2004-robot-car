#ifndef ROBOT_LIFT_OVERTURN_H
#define ROBOT_LIFT_OVERTURN_H
/* End-of-run inversion detector for the car-side accelerometer.
 * Uses the actual boot-upright gravity vector (no fixed 1g requirement).
 * Detects sustained inversion, NOT a level lift. Boot upright and stationary.
 */
#include <stdbool.h>
#include <stdint.h>
#define ROBOT_OVERTURN_HOLD_MS 350u
#define ROBOT_UPRIGHT_SAMPLES 12u

typedef enum { ROBOT_LIFT_NONE=0, ROBOT_LIFT_MOTION=1,
               ROBOT_LIFT_OVERTURN=2 } ROBOT_LIFT_EVENT;
typedef struct {
    bool latched;
    uint8_t upright_count;
    float gx, gy, gz;
    float baseline_m2;
    uint32_t overturned_at;
    bool overturn_pending;
} ROBOT_LIFT_STATE;

static inline void robot_lift_init(ROBOT_LIFT_STATE *s)
{
    *s = (ROBOT_LIFT_STATE){0};
}

static inline ROBOT_LIFT_EVENT robot_lift_update(ROBOT_LIFT_STATE *s,
                                                  float ax, float ay, float az,
                                                  uint32_t ms)
{
    const float m2 = ax*ax + ay*ay + az*az;
    if (s->latched) return ROBOT_LIFT_NONE;

    /* Ignore implausible transients. The measured stationary magnitude on
     * this car is about 0.78g, so the former 0.9..1.1g boot gate never filled. */
    if (!(m2 > 0.25f && m2 < 2.25f)) {
        s->overturn_pending = false;
        return ROBOT_LIFT_NONE;
    }

    if (s->upright_count < ROBOT_UPRIGHT_SAMPLES) {
        s->gx += ax;
        s->gy += ay;
        s->gz += az;
        ++s->upright_count;
        if (s->upright_count == ROBOT_UPRIGHT_SAMPLES) {
            s->gx /= (float)ROBOT_UPRIGHT_SAMPLES;
            s->gy /= (float)ROBOT_UPRIGHT_SAMPLES;
            s->gz /= (float)ROBOT_UPRIGHT_SAMPLES;
            s->baseline_m2 = s->gx*s->gx + s->gy*s->gy + s->gz*s->gz;
        }
        return ROBOT_LIFT_NONE;
    }

    /* Accept a different inverted magnitude: actual inverted readings on this car
     * are about 1.35g, versus about 0.78g upright. Keep the absolute
     * plausibility gate above and the sustained 120-degree angle test. */
    if (!(m2 > 0.50f*s->baseline_m2)) {
        s->overturn_pending = false;
        return ROBOT_LIFT_NONE;
    }

    /* cos(angle) < -0.5 (i.e. >120 degrees from upright).
     * Squared-dot test avoids libm sqrtf in the firmware build. */
    const float dot = ax*s->gx + ay*s->gy + az*s->gz;
    const bool inverted = (dot < 0.0f) &&
        (dot*dot > 0.25f*m2*s->baseline_m2);
    if (!inverted) {
        s->overturn_pending = false;
        return ROBOT_LIFT_NONE;
    }
    if (!s->overturn_pending) {
        s->overturn_pending = true;
        s->overturned_at = ms;
    } else if ((uint32_t)(ms - s->overturned_at) >= ROBOT_OVERTURN_HOLD_MS) {
        s->latched = true;
        return ROBOT_LIFT_OVERTURN;
    }
    return ROBOT_LIFT_NONE;
}
#endif
