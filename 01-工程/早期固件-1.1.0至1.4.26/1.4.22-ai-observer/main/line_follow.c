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

float drive_slew_duty(float current, float target, const car_config_t *c, float dt)
{
    if (current > target) {
        return fmaxf(target, current - dt * c->track_decel_pct_s);
    }
    return drive_ramp_duty(current, target, c->track_accel_pct_s, dt);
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
        f->sweep_outward_edges = 0;
        f->sweep_confirmed = false;
    } else if (raw.mask && fabsf(raw.center) >= 1.5f && f->tracked && f->loss_s == 0.0f) {
        float direction = copysignf(1.0f, raw.center);
        float prior = direction * f->last_raw_pitch;
        float now = fabsf(raw.center);
        bool same_side = direction * f->previous_line.center >= 1.20f;
        bool swept_outward = prior >= 0.45f && now >= prior && now - prior <= 1.75f;
        if (direction * f->sweep_pitch < 0 || f->sweep_age > sweep_valid_s) {
            f->sweep_outward_edges = 0;
        }
        if (swept_outward && now - prior >= 0.50f && f->sweep_outward_edges < 3) {
            ++f->sweep_outward_edges;
        }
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
            float fast = clamp((f->recent_duty - 52.0f) / 32.0f, 0.0f, 1.0f);
            float amount = f->sweep_confirmed ? 1.0f - 0.34f * fast : 0.45f;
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
        if (differential_only && c->track_preview_cm > 0 && (f->preview_active || f->preview_turn)) {
            ceiling = fminf(ceiling, straight_duty * c->track_preview_pct * 0.01f);
        }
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

line_output_t line_follow_with_sweep(line_follower_t *f, const car_config_t *c,
                                    uint8_t mask, const uint8_t *raw_masks, size_t raw_count,
                                    float dt_s, unsigned straight_duty, bool differential_only,
                                    float traveled_mm, uint8_t sweep_mask, bool *sweep_used)
{
    float dt = clamp(dt_s, 0.002f, 0.020f);
    /* Recent output is a speed proxy. Keep some history as the chassis slows. */
    f->recent_duty = fmaxf(f->duty, f->recent_duty - dt * 140.0f);
    float fast = clamp((f->recent_duty - 25.0f) / 30.0f, 0.0f, 1.0f);
    float high_speed = clamp((f->recent_duty - 40.0f) / 18.0f, 0.0f, 1.0f);
    float high_setting = clamp(((float)straight_duty - 25.0f) / 44.0f, 0.0f, 1.0f);
    float prepared = clamp((f->straight_s - 0.35f) / 0.85f, 0.0f, 1.0f);
    float early = fmaxf(prepared * fmaxf(fast, 0.45f * high_setting), f->preview_active ? 1.0f : 0.0f);
    float lookahead = 0.035f + 0.025f * fast + 0.015f * early;
    float predicted = (f->offset + lookahead * f->derivative) * half_span;
    line_observation_t line = line_observe(c, mask, predicted, f->tracked);
    if (sweep_used) *sweep_used = false;
    if (sweep_mask && f->tracked && !f->loss_s && high_speed >= 0.55f &&
        raw_count && raw_masks[raw_count - 1] == sweep_mask) {
        line_observation_t evidence = line_observe(c, sweep_mask, predicted, true);
        float direction = copysignf(1.0f, evidence.center);
        float previous = direction * f->previous_line.center;
        float current = direction * line.center;
        float candidate = direction * evidence.center;
        /* Advance a lagging observation on the same side. Still run the existing
           confirmation, steering, differential, and recovery logic. */
        if (evidence.mask && line.mask && current >= 0.55f && previous >= 0.55f &&
            candidate - current >= 0.45f && candidate - current <= 1.25f &&
            candidate - previous <= 1.5f) {
            line = evidence;
            if (sweep_used) *sweep_used = true;
        }
    }
    f->sweep_age += dt;
    for (size_t i = 0; i < raw_count; ++i) {
        line_observation_t raw = line_observe(c, raw_masks[i], predicted, false);
        record_sweep(f, raw.mask == raw_masks[i] ? raw : (line_observation_t){0});
    }
    line_output_t out = {.line = line, .steering = f->steering, .brake = true};
    if (!line.mask) {
        /* A brief hole without a directional sweep is weaker evidence than the last accepted line. */
        bool sweep = f->sweep_confirmed && f->sweep_age <= sweep_valid_s;
        if (high_speed > 0 && f->tracked && !sweep && f->loss_s == 0 && f->missing_s < 0.025f) {
            f->missing_s += dt;
            f->derivative *= 0.040f / (0.040f + dt);
            set_wheels(&out, c, fminf(f->duty, straight_duty), f->wheel_steering);
            out.brake = straight_duty == 0;
            return out;
        }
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
    bool reversal = line.center * f->previous_line.center < -1.10f;
    bool trusted_sweep = !reversal && f->sweep_confirmed && f->sweep_age == 0 &&
                         f->sweep_pitch * line.center > 0;
    bool jump_suspect = reversal || jump > 2.75f || (fast > 0.0f && jump > 1.5f);
    if (!trusted_sweep && jump_suspect && f->tracked && f->loss_s == 0) {
        if (!f->pending_line.mask || fabsf(line.center - f->pending_line.center) > 0.85f) {
            f->pending_samples = 0;
        }
        f->pending_line = line;
        unsigned required = reversal && high_speed > 0 ? 5 : 2;
        if (++f->pending_samples < required) {
            f->derivative *= 0.045f / (0.045f + dt);
            set_wheels(&out, c, fminf(f->duty, straight_duty), f->wheel_steering);
            out.brake = straight_duty == 0;
            return out;
        }
        if (reversal) {
            /* Avoid carrying derivative from the previous side into the new turn. */
            f->derivative = 0;
        }
    }
    f->pending_line = (line_observation_t){0};
    f->pending_samples = 0;
    if (f->loss_s == 0) {
        f->missing_s = 0;
    }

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

    bool straight_seen = fabsf(line.center) <= 1.05f && fabsf(f->steering) < 0.28f;
    if (straight_seen) {
        f->preview_exit_s += dt;
        if (f->preview_exit_s >= 0.12f) {
            f->preview_turn = false;
        }
        f->turn_age = 0;
        if (c->track_preview_cm > 0) {
            f->straight_mm = fminf(10000.0f, f->straight_mm + traveled_mm);
        }
        if (c->track_preview_cm > 0 && f->straight_mm >= 10.0f * c->track_preview_cm) {
            f->preview_active = true;
        }
    } else if (fabsf(line.center) >= 1.60f) {
        f->preview_exit_s = 0;
        f->turn_age += dt;
        if (f->turn_age >= 0.065f) {
            f->straight_mm = 0;
            f->preview_turn |= f->preview_active;
            f->preview_active = false;
        }
    } else {
        f->preview_exit_s = 0;
        f->turn_age = fmaxf(0, f->turn_age - dt);
    }

    float smoothing = 0.001f * c->track_filter_ms * (1.0f - 0.23f * fast - 0.72f * high_speed);
    float change = dt / (smoothing + dt) * (measurement - f->offset);
    f->offset += change;
    float slope = clamp(change / dt, -27.0f, 27.0f);
    if (high_speed > 0 && fabsf(line.center) <= 0.55f) {
        slope *= 1.0f - high_speed;
    }
    f->derivative += dt / (0.040f - 0.0105f * high_speed + dt) * (slope - f->derivative);
    float limit = c->track_steer_limit_pct * 0.01f;
    float tight_limit = c->track_tight_steer_pct * 0.01f;
    float center_deadband = 0.045f * fast + 0.015f * high_speed;
    float error = copysignf(fmaxf(0.0f, fabsf(f->offset) - center_deadband), f->offset);
    float kp = 0.001f * c->steer_kp_milli * (1.0f - 0.45f * high_speed);
    float kd = 0.001f * c->steer_kd_ms * (1.0f + 0.62f * high_speed);
    float target = clamp(kp * error + kd * f->derivative, -limit, limit);

    float cue = line.center;
    bool fresh_sweep = f->sweep_confirmed && f->sweep_age == 0;
    bool strong_sweep = f->sweep_outward_edges >= 2;
    if ((high_speed < 0.45f || fabsf(cue) >= 1.45f || strong_sweep) && early > 0 &&
        fresh_sweep && (trusted_sweep || fabsf(cue) <= 0.55f) &&
        fabsf(f->sweep_pitch) > fabsf(cue)) {
        cue += early * (f->sweep_pitch - cue);
    }
    float direction = copysignf(1.0f, cue);
    float position = fabsf(cue);
    float outward = fmaxf(0.0f, direction * f->derivative);
    float lead = fast * clamp(outward * lookahead * half_span, 0.0f, 0.55f) +
                 early * clamp(position - 0.55f, 0.0f, 0.60f);
    float edge_filter = high_speed * (strong_sweep && early > 0.55f ? 0.35f : 0.40f);
    float edge_position = position * (1.0f - edge_filter) + fabsf(f->offset) * half_span * edge_filter;
    float edge_threshold = 2.15f - 0.60f * high_speed;
    float urgency = clamp((edge_position - edge_threshold + lead) / 1.20f, 0.0f, 1.0f);
    /* At speed the filtered edge estimate still builds a turn, with a lower
       saturation angle to keep the chassis from snapping across the line. */
    float fast_limit = tight_limit * (1.0f - (1.0f - c->track_fast_steer_pct * 0.01f) * high_speed);
    target += urgency * (direction * fast_limit - target);
    target = clamp(target, -fast_limit, fast_limit);

    /* On a fast return, unwind the same turn first. Demand a sustained
       observation past the central two sensors before steering the other way. */
    bool unwinding = f->steering * target < 0;
    if (high_speed > 0 && unwinding && fabsf(line.center) <= 0.55f) {
        target = 0;
    }
    float step = dt * c->track_steer_rate * 0.01f;
    step *= 1.0f + 0.70f * high_speed + urgency * (0.70f + 0.45f * fast + 0.25f * early);
    f->steering += clamp(target - f->steering, -step, step);

    /* Arm each reduction tier only after sustained displacement. Release
       through the same tiers with a lower threshold and longer hold. */
    const float enter[3] = {1.30f, 1.90f, 2.70f};
    const float leave[3] = {0.85f, 1.35f, 2.05f};
    const float hold[3] = {0.050f, 0.070f, 0.090f};
    const float ratio[4] = {1.0f, 0.70f, 0.50f, 0.30f};
    unsigned level = 0;
    float deviation = fabsf(line.center);
    for (unsigned i = 0; i < 3; ++i) {
        float threshold = f->slowdown_level > i ? leave[i] : enter[i];
        if (deviation >= threshold) {
            f->turn_evidence[i] = fminf(hold[i] * 2.5f, f->turn_evidence[i] + dt);
        } else {
            f->turn_evidence[i] = fmaxf(0.0f, f->turn_evidence[i] - dt);
        }
        if (f->turn_evidence[i] >= (f->slowdown_level > i ? 0.001f : hold[i])) {
            level = i + 1;
        }
    }
    f->slowdown_level = level;
    float straight = straight_duty;
    float duty_target = straight;
    if (!differential_only) {
        float corner = fminf(straight, c->track_corner_duty);
        duty_target = fmaxf(corner, straight * ratio[level]);
    } else if (c->track_preview_cm > 0 && (f->preview_active || f->preview_turn)) {
        duty_target = straight * c->track_preview_pct * 0.01f;
    }
    f->duty = fminf(straight, drive_slew_duty(f->duty, duty_target, c, dt));
    out.steering = f->steering;
    float wheel_target = f->steering + urgency * fast * 0.26f * (target - f->steering);
    f->wheel_steering += (wheel_target - f->wheel_steering) * dt / (0.056f * high_speed + dt);
    set_wheels(&out, c, f->duty, f->wheel_steering);
    out.brake = straight_duty == 0;
    return out;
}

line_output_t line_follow_at_speed(line_follower_t *f, const car_config_t *c,
                                   uint8_t mask, const uint8_t *raw_masks, size_t raw_count,
                                   float dt_s, unsigned straight_duty,
                                   bool differential_only, float traveled_mm)
{
    return line_follow_with_sweep(f, c, mask, raw_masks, raw_count, dt_s, straight_duty,
                                  differential_only, traveled_mm, 0, NULL);
}
