#include "line_follow.h"

#include <math.h>

enum { SENSOR_COUNT = 8, REACQUIRE_SAMPLES = 3, RECOVERY_SAMPLES = 6,
       OPPOSITE_REACQUIRE_SAMPLES = 10 };
static const float short_gap_s = 0.045f;
static const float sweep_valid_s = 0.090f;
static const float recovery_step_s = 0.110f;
static const float half_span = (SENSOR_COUNT - 1) * 0.5f;

static float clamp(float x, float low, float high)
{
    return fminf(high, fmaxf(low, x));
}

float drive_ramp_duty(float current, float target, float rate, float dt)
{
    /* Ease through the first few duty points, then use the configured slope. */
    float launch_scale = 0.45f + 0.55f * clamp(current / 5.0f, 0.0f, 1.0f);
    return fminf(target, current + dt * rate * launch_scale);
}

float drive_trim_duty(float duty, float trim, float ceiling)
{
    float magnitude = fabsf(duty);
    /* Ease into breakaway assistance and fade it before higher-speed tracking. */
    float onset = clamp(magnitude / 12.0f, 0.0f, 1.0f);
    float fade = clamp((48.0f - magnitude) / 22.0f, 0.0f, 1.0f);
    float extra = trim * onset * fade;
    return copysignf(fminf(ceiling, magnitude + extra), duty);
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
    return line.mask != 0;
}

static void record_sweep(line_follower_t *f, line_observation_t raw)
{
    if (raw.mask && fabsf(raw.center) <= 0.55f) {
        f->sweep_pitch = 0;
        f->sweep_confirmed = false;
    } else if (raw.mask && fabsf(raw.center) >= 1.5f && f->tracked && f->loss_s == 0.0f) {
        float direction = copysignf(1.0f, raw.center);
        float prior = direction * f->last_raw_pitch;
        float now = fabsf(raw.center);
        bool same_side = direction * f->previous_line.center >= 1.20f;
        bool swept_outward = prior >= 0.45f && now >= prior && now - prior <= 1.75f;
        f->sweep_confirmed = same_side || swept_outward ||
            (direction * f->sweep_pitch > 0 && f->sweep_confirmed && f->sweep_age <= sweep_valid_s);
        f->sweep_pitch = raw.center;
        f->sweep_age = 0;
    }
    f->last_raw_pitch = raw.center;
}

static void set_wheels(line_output_t *out, const car_config_t *c, float duty, float steering)
{
    float limit = c->track_steer_limit_pct * 0.01f;
    float mix = c->wheel_mix_pct * 0.01f * clamp(steering / limit, -1.0f, 1.0f);
    out->left_duty = duty * (1.0f + fminf(0.0f, mix));
    out->right_duty = duty * (1.0f - fmaxf(0.0f, mix));
}

static line_output_t recover_line(line_follower_t *f, const car_config_t *c,
                                  line_output_t out, float dt, unsigned straight_duty,
                                  bool differential_only)
{
    if (f->loss_s == 0.0f) {
        f->reacquire_samples = 0;
        f->recovery_steer = 0;
        f->recovery_can_move = false;
        f->recovery_duty = f->duty;
        bool have_sweep = f->sweep_pitch != 0 && f->sweep_age <= sweep_valid_s;
        if (have_sweep) {
            float limit = c->track_tight_steer_pct * 0.01f;
            float amount = f->sweep_confirmed ? 1.0f : 0.45f;
            f->recovery_steer = copysignf(limit * amount, f->sweep_pitch);
            f->recovery_can_move = f->sweep_confirmed;
        }
        f->straight_s = 0;
    }
    f->loss_s += dt;
    float preceding_duty = f->duty;
    f->duty = 0;
    out.recovering = f->recovery_can_move;
    if (f->loss_s >= TRACK_LOSS_STOP_MS * 0.001f) {
        out.exhausted = true;
        return out;
    }

    /* Hold a single direction per loss. Progressively add steering, then blend
       it back as consecutive observations establish the line again. */
    float progress = clamp(f->loss_s / (2 * recovery_step_s), 0.0f, 1.0f);
    float target = f->recovery_can_move ? f->recovery_steer * (0.75f + 0.25f * progress)
                                        : f->recovery_steer;
    bool contradicts = out.line.mask && out.line.center * copysignf(1, target) < -0.75f;
    if (out.line.mask && !contradicts && f->reacquire_samples >= 2) {
        float blend = clamp((float)(f->reacquire_samples - 1) / (RECOVERY_SAMPLES - 1), 0, 1);
        float limit = c->track_steer_limit_pct * 0.01f;
        float follow = clamp(out.line.center / half_span, -1, 1) * limit;
        target += blend * (follow - target);
    }
    float rate = c->track_steer_rate * 0.01f * (out.line.mask ? 1.4f : 2.8f);
    f->steering += clamp(target - f->steering, -dt * rate, dt * rate);
    out.steering = f->steering;
    if (f->recovery_can_move && !contradicts) {
        float ceiling = fminf(f->recovery_duty, straight_duty);
        if (!differential_only) {
            ceiling = fminf(ceiling, c->track_corner_duty);
        }
        if (f->loss_s >= c->track_loss_ms * 0.001f) {
            ceiling = fminf(ceiling, fminf(c->track_corner_duty, 18.0f));
        }
        f->duty = drive_ramp_duty(preceding_duty, ceiling, c->track_accel_pct_s, dt);
        if (f->duty > 0) {
            float direction = copysignf(1.0f, target);
            float compensation = direction * fmaxf(direction * f->steering, fabsf(target) * 0.55f);
            set_wheels(&out, c, f->duty, compensation);
            out.brake = false;
        }
    }
    return out;
}

line_output_t line_follow_at_speed(line_follower_t *f, const car_config_t *c,
                                   uint8_t mask, const uint8_t *raw_masks, size_t raw_count,
                                   float dt_s, unsigned straight_duty,
                                   bool differential_only)
{
    float dt = clamp(dt_s, 0.002f, 0.020f);
    /* Recent output is a speed proxy. Keep some history as the chassis slows. */
    f->recent_duty = fmaxf(f->duty, f->recent_duty - dt * 140.0f);
    float fast = clamp((f->recent_duty - 25.0f) / 30.0f, 0.0f, 1.0f);
    float high_setting = clamp(((float)straight_duty - 25.0f) / 30.0f, 0.0f, 1.0f);
    float prepared = clamp((f->straight_s - 0.35f) / 0.85f, 0.0f, 1.0f);
    float early = prepared * fmaxf(fast, 0.45f * high_setting);
    float lookahead = 0.035f + 0.030f * fast + 0.025f * early;
    float predicted = (f->offset + lookahead * f->derivative) * half_span;
    line_observation_t line = line_observe(c, mask, predicted, f->tracked);
    f->sweep_age += dt;
    for (size_t i = 0; i < raw_count; ++i) {
        line_observation_t raw = line_observe(c, raw_masks[i], predicted, false);
        record_sweep(f, raw.mask == raw_masks[i] ? raw : (line_observation_t){0});
    }
    line_output_t out = {.line = line, .steering = f->steering, .brake = true};
    if (!line.mask) {
        line_output_t lost = recover_line(f, c, out, dt_s, straight_duty, differential_only);
        f->missing_s += dt;
        f->reacquire_samples = 0;
        f->pending_line = (line_observation_t){0};
        f->derivative *= 0.025f / (0.025f + dt);
        if (f->missing_s > short_gap_s) {
            f->tracked = false;
            f->derivative = 0;
        }
        return lost;
    }

    float jump = fabsf(line.center - f->previous_line.center);
    /* Confirm distant readings or sudden reversals, with a tighter gate at speed. */
    bool reversal = line.center * f->previous_line.center < -2.0f;
    bool trusted_sweep = !reversal && f->sweep_confirmed && f->sweep_age == 0 &&
                         f->sweep_pitch * line.center > 0;
    if (!trusted_sweep && (reversal || jump > 2.75f || (fast > 0.0f && jump > 1.5f)) &&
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
    if (!f->tracked || f->loss_s > 0.0f) {
        unsigned required = f->tracked && jump <= 1.25f ? 2 : REACQUIRE_SAMPLES;
        if (f->recovery_can_move) {
            bool opposite = line.center * copysignf(1.0f, f->recovery_steer) < -0.75f;
            required = opposite ? OPPOSITE_REACQUIRE_SAMPLES : RECOVERY_SAMPLES;
        }
        if (!f->reacquire_samples || fabsf(line.center - f->reacquire_center) > 1.25f) {
            f->reacquire_samples = 0;
        }
        f->reacquire_center = line.center;
        if (++f->reacquire_samples < required) {
            return f->loss_s > 0.0f ?
                recover_line(f, c, out, dt_s, straight_duty, differential_only) : out;
        }
        if (required >= REACQUIRE_SAMPLES) {
            f->offset = measurement;
            f->derivative = 0.0f;
        }
        f->tracked = true;
        f->missing_s = 0;
        f->loss_s = 0;
        f->recovery_can_move = false;
    }
    if (fabsf(line.center) <= 0.55f && fabsf(f->steering) < 0.13f && f->recent_duty >= 20.0f) {
        f->straight_s = fminf(1.2f, f->straight_s + dt);
    } else {
        f->straight_s = fmaxf(0.0f, f->straight_s - 3.0f * dt);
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
    float cue = line.center;
    bool fresh_sweep = f->sweep_confirmed && f->sweep_age == 0;
    if (early > 0 && fresh_sweep && (trusted_sweep || fabsf(cue) <= 0.55f) &&
        fabsf(f->sweep_pitch) > fabsf(cue)) {
        cue += early * (f->sweep_pitch - cue);
    }
    float direction = copysignf(1.0f, cue);
    float position = fabsf(cue);
    float outward = fmaxf(0.0f, direction * f->derivative);
    float edge_lookahead = clamp(outward * lookahead * half_span, 0.0f, 0.65f);
    float lead = edge_lookahead * fast + early * clamp(position - 0.55f, 0.0f, 0.75f);
    float urgency = clamp((position - 2.15f + lead) / 1.20f, 0.0f, 1.0f);
    target += urgency * (direction * tight_limit - target);
    float step = dt * c->track_steer_rate * 0.01f;
    step *= 1.0f + urgency * (0.70f + 0.45f * fast + 0.45f * early);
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
    f->duty = drive_ramp_duty(f->duty, duty_target, c->track_accel_pct_s, dt);
    out.steering = f->steering;
    float wheel_steering = f->steering + urgency * fast * 0.50f * (target - f->steering);
    set_wheels(&out, c, f->duty, wheel_steering);
    out.brake = false;
    return out;
}
