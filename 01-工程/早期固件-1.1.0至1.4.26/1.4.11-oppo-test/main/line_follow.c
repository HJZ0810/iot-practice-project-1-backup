#include "line_follow.h"

#include <math.h>

enum { SENSOR_COUNT = 8, REACQUIRE_SAMPLES = 3 };
static const float short_gap_s = 0.045f;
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
    /* A thin line can straddle two adjacent sensors. */
    unsigned widest = (expected > 1 ? expected : 2) + (unsigned)c->track_width_tolerance;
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
        /* One and two adjacent hits are both strong candidates for a thin line. */
        float width_error = fabsf((float)width - expected);
        if (expected == 1 && width == 2) {
            width_error *= 0.35f;
        }
        /* Compare contiguous runs without averaging disconnected dark points. */
        float score = distance * (tracking ? 0.70f : 0.85f) + width_error * 0.70f;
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
    float step = dt * c->track_steer_rate * 0.01f;
    if (!line.mask) {
        f->missing_s += dt;
        f->reacquire_samples = 0;
        f->duty = 0.0f;
        f->pending_line = (line_observation_t){0};
        if (f->tracked && f->missing_s <= short_gap_s) {
            f->derivative *= 0.025f / (0.025f + dt);
            if (f->edge_steering != 0.0f) {
                float catch_step = step * (1.6f + 0.4f * fast);
                f->steering += clamp(f->edge_steering - f->steering, -catch_step, catch_step);
                out.steering = f->steering;
            }
        } else {
            f->tracked = false;
            f->derivative = 0.0f;
            f->edge_steering = 0.0f;
        }
        return out;
    }

    float jump = fabsf(line.center - f->previous_line.center);
    /* Confirm distant readings or sudden reversals, with a tighter gate at speed. */
    bool reversal = line.center * f->previous_line.center < -2.0f;
    if ((reversal || jump > 2.75f || (fast > 0.0f && jump > 1.5f)) &&
        f->tracked && f->missing_s == 0.0f &&
        (!f->pending_line.mask || fabsf(line.center - f->pending_line.center) > 0.75f)) {
        f->pending_line = line;
        f->duty = 0.0f;
        return out;
    }
    f->pending_line = (line_observation_t){0};

    float measurement = clamp(line.center / half_span, -1.0f, 1.0f);
    /* A singleton on either middle sensor estimates the line within half a pitch. */
    if (line.width == 1 && (line.mask & 0x18U)) {
        measurement *= 0.65f;
    }
    if (!f->tracked || f->missing_s > 0.0f) {
        unsigned required = f->tracked && jump <= 1.25f ? 2 : REACQUIRE_SAMPLES;
        if (!f->reacquire_samples || fabsf(line.center - f->reacquire_center) > 1.25f) {
            f->reacquire_samples = 0;
        }
        f->reacquire_center = line.center;
        if (++f->reacquire_samples < required) {
            return out;
        }
        if (required == REACQUIRE_SAMPLES) {
            f->offset = measurement;
            f->derivative = 0.0f;
        }
        f->tracked = true;
        f->missing_s = 0.0f;
    }
    f->previous_line = line;

    float smoothing = 0.001f * c->track_filter_ms * (1.0f - 0.4f * fast);
    float change = dt / (smoothing + dt) * (measurement - f->offset);
    f->offset += change;
    float slope = clamp(change / dt, -18.0f, 18.0f);
    f->derivative += dt / (0.040f + dt) * (slope - f->derivative);
    float limit = c->track_steer_limit_pct * 0.01f;
    float tight_limit = c->track_tight_steer_pct * 0.01f;
    float center_deadband = 0.045f * fast;
    float error = copysignf(fmaxf(0.0f, fabsf(f->offset) - center_deadband), f->offset);
    float target = clamp(error * (0.001f * c->steer_kp_milli) +
                         f->derivative * (0.001f * c->steer_kd_ms), -limit, limit);

    /* Use the calibrated travel progressively when the line moves to the end of the bar.
       Limit trend assistance to outward motion on the side we just observed. */
    float direction = copysignf(1.0f, line.center);
    float position = fabsf(line.center);
    float outward = fmaxf(0.0f, direction * f->derivative);
    float edge_lookahead = clamp(outward * lookahead * half_span, 0.0f, 0.65f);
    float urgency = clamp((position - 2.15f + edge_lookahead * fast) / 1.20f, 0.0f, 1.0f);
    target += urgency * (direction * tight_limit - target);
    f->edge_steering = (line.mask & 0x81U) ? target : 0.0f;
    step *= 1.0f + urgency * (0.70f + 0.45f * fast);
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
    float mix = c->wheel_mix_pct * 0.01f * clamp(f->steering / limit, -1.0f, 1.0f);
    out.steering = f->steering;
    out.left_duty = f->duty * (1.0f + fminf(0.0f, mix));
    out.right_duty = f->duty * (1.0f - fmaxf(0.0f, mix));
    out.brake = false;
    return out;
}
