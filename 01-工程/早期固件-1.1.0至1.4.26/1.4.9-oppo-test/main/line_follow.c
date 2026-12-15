#include "line_follow.h"

#include <math.h>

enum { SENSOR_COUNT = 8, REACQUIRE_SAMPLES = 3 };
static const float half_span = (SENSOR_COUNT - 1) * 0.5f;

static float clamp(float x, float low, float high)
{
    return fminf(high, fmaxf(low, x));
}

line_observation_t line_observe(const car_config_t *c, uint8_t mask,
                                float predicted_pitch, bool tracking)
{
    line_observation_t best = {0};
    float best_score = INFINITY, next_score = INFINITY;
    unsigned expected = (unsigned)c->track_width_channels;
    unsigned widest = expected + (unsigned)c->track_width_tolerance;
    if (!mask || mask == UINT8_MAX) {
        return best;
    }
    predicted_pitch = clamp(predicted_pitch, -half_span, half_span);
    for (unsigned i = 0; i < SENSOR_COUNT;) {
        if (!(mask & (1U << i))) {
            ++i;
            continue;
        }
        unsigned first = i;
        do {
            ++i;
        } while (i < SENSOR_COUNT && (mask & (1U << i)));
        unsigned width = i - first;
        if (width > widest) {
            continue;
        }

        float center = (first + i - 1) * 0.5f - half_span;
        bool clipped = width < expected && (first == 0 || i == SENSOR_COUNT);
        if (tracking && clipped) {
            center += copysignf(fminf(0.75f, (expected - width) * 0.5f), center);
        }
        float distance = fabsf(center - predicted_pitch);
        if (tracking && width == 1 && expected > 1 && distance > 2.3f) {
            continue;
        }

        /* Compare contiguous runs without averaging disconnected dark points. */
        float score = distance * (tracking ? 0.70f : 0.85f) +
                      fabsf((float)width - expected) * 0.70f;
        if (score < best_score) {
            next_score = best_score;
            best_score = score;
            best = (line_observation_t){
                .mask = (uint8_t)(((1U << width) - 1U) << first),
                .width = (uint8_t)width,
                .center = center,
            };
        } else if (score < next_score) {
            next_score = score;
        }
    }
    if (next_score - best_score < 0.25f) {
        return (line_observation_t){0};
    }
    return best;
}

bool line_launch_ready(line_observation_t line)
{
    return (line.mask & 0x18U) && fabsf(line.center) <= 1.0f;
}

line_output_t line_follow_at_speed(line_follower_t *f, const car_config_t *c,
                                   uint8_t mask, float dt_s, unsigned straight_duty,
                                   bool differential_only)
{
    float dt = clamp(dt_s, 0.002f, 0.020f);
    /* Recent output is a speed proxy. Keep some history as the chassis slows. */
    f->recent_duty = fmaxf(f->duty, f->recent_duty - dt * 140.0f);
    float fast = clamp((f->recent_duty - 25.0f) / 30.0f, 0.0f, 1.0f);
    float high_setting = clamp(((float)straight_duty - 25.0f) / 30.0f, 0.0f, 1.0f);
    float lookahead = 0.035f + 0.030f * fast;
    float predicted = (f->offset + lookahead * f->derivative) * half_span;
    line_observation_t line = line_observe(c, mask, predicted, f->tracked);
    line_output_t out = {.line = line, .steering = f->steering, .brake = true};
    if (!line.mask) {
        f->tracked = false;
        f->reacquire_samples = 0;
        f->derivative = 0.0f;
        f->duty = 0.0f;
        f->pending_line = (line_observation_t){0};
        return out;
    }

    /* A distant jump at speed needs another observation before it can change steering.
       Brake on that sample. A missing or ambiguous line is handled above. */
    if (fast > 0.0f && f->tracked &&
        fabsf(line.center - f->previous_line.center) > 1.5f) {
        if (!f->pending_line.mask || fabsf(line.center - f->pending_line.center) > 0.75f) {
            f->pending_line = line;
            f->duty = 0.0f;
            return out;
        }
    }
    f->pending_line = (line_observation_t){0};
    f->previous_line = line;

    float measurement = clamp(line.center / half_span, -1.0f, 1.0f);
    if (!f->tracked) {
        if (!f->reacquire_samples || fabsf(line.center - f->reacquire_center) > 1.25f) {
            f->reacquire_samples = 0;
        }
        f->reacquire_center = line.center;
        if (++f->reacquire_samples < REACQUIRE_SAMPLES) {
            return out;
        }
        f->tracked = true;
        f->offset = f->previous_measurement = measurement;
    }

    float smoothing = 0.001f * c->track_filter_ms * (1.0f - 0.4f * fast);
    f->offset += dt / (smoothing + dt) * (measurement - f->offset);
    float slope = clamp((measurement - f->previous_measurement) / dt, -18.0f, 18.0f);
    f->previous_measurement = measurement;
    f->derivative += dt / (0.040f + dt) * (slope - f->derivative);
    float limit = c->track_steer_limit_pct * 0.01f;
    float center_deadband = 0.08f * fast;
    float error = copysignf(fmaxf(0.0f, fabsf(f->offset) - center_deadband), f->offset);
    float target = clamp(error * (0.001f * c->steer_kp_milli) +
                         f->derivative * (0.001f * c->steer_kd_ms), -limit, limit);
    float step = dt * c->track_steer_rate * 0.01f;
    f->steering += clamp(target - f->steering, -step, step);

    /* Slow for the upcoming turn even while the steering servo is still moving. */
    float turn = clamp(fmaxf(fabsf(measurement), fabsf(target / limit)), 0.0f, 1.0f);
    float projected = measurement + lookahead * f->derivative;
    float edge = clamp(fmaxf(fabsf(measurement), fabsf(projected)), 0.0f, 1.0f);
    /* Tighten the speed curve as the requested straight duty rises. */
    turn = fmaxf(turn, clamp(edge * 2.0f * high_setting, 0.0f, 1.0f));
    float straight = straight_duty;
    float corner = fminf(straight, c->track_corner_duty);
    float duty_target = differential_only ? straight : straight - turn * (straight - corner);
    f->duty = fminf(duty_target, f->duty + dt * c->track_accel_pct_s);
    float mix = c->wheel_mix_pct * 0.01f * (f->steering / limit);
    out.steering = f->steering;
    out.left_duty = f->duty * (1.0f + fminf(0.0f, mix));
    out.right_duty = f->duty * (1.0f - fmaxf(0.0f, mix));
    out.brake = false;
    return out;
}
