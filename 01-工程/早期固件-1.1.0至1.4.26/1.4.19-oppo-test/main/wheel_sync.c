#include "wheel_sync.h"

#include <math.h>

static float clamp(float value, float low, float high)
{
    return fmaxf(low, fminf(value, high));
}

void wheel_sync_step(wheel_sync_t *s, const car_config_t *c,
                     const int32_t ticks[2], uint8_t valid, float dt, float authority,
                     float ceiling, float duty[2])
{
    int direction = duty[0] > 0 && duty[1] > 0 ? 1 : duty[0] < 0 && duty[1] < 0 ? -1 : 0;
    if (!direction || !authority || direction != s->direction ||
        valid != 3 || !(dt > 0.0f && dt <= 0.050f)) {
        *s = (wheel_sync_t){.ticks = {ticks[0], ticks[1]}, .direction = direction};
        return;
    }

    const float scale[2] = {1000.0f / c->left_ticks_per_m, 1000.0f / c->right_ticks_per_m};
    float speed[2];
    for (unsigned i = 0; i < 2; ++i) {
        int64_t delta = (int64_t)ticks[i] - s->ticks[i];
        speed[i] = direction * delta * scale[i] / dt;
        if (speed[i] < -250.0f || speed[i] > 6500.0f) {
            *s = (wheel_sync_t){.ticks = {ticks[0], ticks[1]}, .direction = direction};
            return;
        }
    }
    for (unsigned i = 0; i < 2; ++i) {
        s->ticks[i] = ticks[i];
        s->speed[i] += (fmaxf(0, speed[i]) - s->speed[i]) * dt / (0.075f + dt);
    }

    float demand = 0;
    float pace = fmaxf(s->speed[0], s->speed[1]);
    if (pace >= 75.0f) {
        float error = (s->speed[1] - s->speed[0]) / fmaxf(200.0f, pace);
        if (fabsf(error) < 0.035f) {
            error = 0;
        }
        unsigned fast = error > 0 ? 1U : 0U;
        float fast_duty = fabsf(duty[fast]);
        /* Freeze integral growth when the faster motor is already at zero. */
        if (error * s->integral < 0 || fabsf(14.0f * error + s->integral) < fast_duty) {
            s->integral = clamp(s->integral + 26.0f * dt * error, -24.0f, 24.0f);
        }
        demand = clamp(14.0f * error + s->integral, -32.0f, 32.0f);
    } else {
        s->integral *= 0.18f / (0.18f + dt);
    }
    float slew = dt * 75.0f;
    s->correction += clamp(demand - s->correction, -slew, slew);
    float correction = authority * s->correction;
    unsigned fast = correction > 0 ? 1U : 0U;
    unsigned slow = fast ^ 1U;
    float reduction = fabsf(correction);
    duty[fast] = direction * fmaxf(0.0f, fabsf(duty[fast]) - reduction);
    float assist = fminf(7.0f, reduction * 0.28f);
    duty[slow] = direction * fminf(ceiling, fabsf(duty[slow]) + assist);
}
