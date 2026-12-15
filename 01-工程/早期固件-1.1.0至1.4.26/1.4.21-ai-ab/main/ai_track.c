#include "ai_track.h"
#include "ai_policy_weights.h"

#include <math.h>
#include <string.h>

static float clamp(float value, float low, float high)
{
    return fminf(high, fmaxf(low, value));
}

void ai_policy_predict(float position, float motion, float speed, float *steer, float *differential)
{
    int input[3] = {lroundf(clamp(position, -1, 1) * 64),
                    lroundf(clamp(motion, -1, 1) * 64),
                    lroundf(clamp(speed, 0, 1) * 64)};
    int hidden[POLICY_HIDDEN];
    for (unsigned i = 0; i < POLICY_HIDDEN; ++i) {
        int value = policy_b0[i];
        for (unsigned j = 0; j < 3; ++j) {
            value += input[j] * policy_w0[i * 3 + j];
        }
        value = (value + 64) / 128;
        hidden[i] = value < 0 ? 0 : value > 127 ? 127 : value;
    }
    float *const output[] = {steer, differential};
    for (unsigned i = 0; i < 2; ++i) {
        int value = policy_b1[i];
        for (unsigned j = 0; j < POLICY_HIDDEN; ++j) {
            value += hidden[j] * policy_w1[i * POLICY_HIDDEN + j];
        }
        *output[i] = value / 8192.0f;
    }
}

ai_track_result_t ai_track_update(ai_track_t *s, const car_config_t *c,
                                  const uint8_t *raw, size_t count, uint8_t observed,
                                  float dt, unsigned speed, bool differential_only)
{
    ai_track_result_t result = {.output.brake = true};
    dt = clamp(dt, 0.002f, 0.020f);
    if (count > sizeof(s->history)) {
        raw += count - sizeof(s->history);
        count = sizeof(s->history);
    }
    if (count) {
        memmove(s->history, s->history + count, sizeof(s->history) - count);
        memcpy(s->history + sizeof(s->history) - count, raw, count);
        if (s->samples < sizeof(s->history)) {
            s->samples += count;
        }
    }
    if (s->samples < sizeof(s->history)) {
        return result;
    }

    gray_observation_t estimate = gray_model_predict(s->history);
    result.margin = estimate.mask_margin_q8;
    bool present = observed && observed != UINT8_MAX &&
                   estimate.visibility == GRAY_VISIBLE && (observed & estimate.mask) &&
                   estimate.mask_margin_q8 >= 96;
    float turn = s->steer;
    float differential = s->differential;
    float target = speed;
    if (present) {
        float position = estimate.center_half_pitch / 7.0f;
        float motion = s->seen ? clamp((position - s->center) * 0.055f / dt, -1, 1) : 0;
        s->motion += (motion - s->motion) * dt / (0.020f + dt);
        s->center = position;
        s->seen = true;
        s->missing = 0;
        float trend = estimate.trend_margin_q8 >= 160 ? estimate.trend * 0.30f : 0;
        ai_policy_predict(position, clamp(s->motion + trend, -1, 1), speed * 0.01f,
                          &turn, &differential);
        result.output.line = (line_observation_t){
            .mask = estimate.mask, .width = __builtin_popcount(estimate.mask),
            .center = estimate.center_half_pitch * 0.5f};
    } else {
        s->missing += dt;
        if (!s->seen || s->missing >= 0.18f) {
            s->duty = s->steer = s->differential = s->motion = 0;
            s->seen = false;
            return result;
        }
        target = fminf(s->duty, speed * 0.55f);
        result.output.recovering = true;
    }

    result.steer_request = turn;
    result.diff_request = differential;
    float limit = c->track_steer_limit_pct * 0.01f;
    if (speed > 50) {
        float blend = (speed - 50) * 0.02f;
        float fast_limit = c->track_tight_steer_pct * c->track_fast_steer_pct * 0.0001f;
        limit += blend * (fast_limit - limit);
    }
    float max_diff = c->wheel_mix_pct * 0.01f;
    turn = clamp(turn, -limit, limit);
    differential = clamp(differential, -1, 1) * max_diff;
    float step = c->track_steer_rate * 0.01f * dt;
    s->steer += clamp(turn - s->steer, -step, step);
    s->differential += (differential - s->differential) * dt / (0.026f + dt);
    if (!differential_only) {
        target *= 1 - fminf(0.45f, fabsf(s->differential) * 1.1f);
    }
    s->duty = fminf(speed, drive_slew_duty(s->duty, target, c, dt));
    result.output.steering = s->steer;
    result.output.left_duty = s->duty * (1 + fminf(0, s->differential));
    result.output.right_duty = s->duty * (1 - fmaxf(0, s->differential));
    result.output.brake = speed == 0;
    result.diff_applied = s->differential;
    return result;
}
