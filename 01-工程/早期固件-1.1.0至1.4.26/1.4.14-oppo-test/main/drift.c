#include "drift.h"

#include <math.h>

static float clamp(float value, float low, float high)
{
    return fmaxf(low, fminf(value, high));
}

static float smoothstep(float value)
{
    float x = clamp(value, 0, 1);
    return x * x * (3.0f - 2.0f * x);
}

void drift_start(drift_run_t *r, const car_config_t *c, const int32_t ticks[2])
{
    *r = (drift_run_t){.previous_ticks = {ticks[0], ticks[1]}};
    const float straights[4] = {c->drift_straight_1_mm, c->drift_straight_2_mm,
                               c->drift_straight_3_mm, c->drift_straight_4_mm};
    const float radii[4] = {c->drift_radius_1_mm, c->drift_radius_2_mm,
                            c->drift_radius_3_mm, c->drift_radius_4_mm};
    float end = 0;
    for (unsigned i = 0; i < 4; ++i) {
        end += straights[i];
        r->end_mm[2 * i] = end;
        end += 1.57079633f * radii[i];
        r->end_mm[2 * i + 1] = end;
    }
}

static void set_phase(drift_run_t *r, drift_phase_t phase)
{
    r->phase = phase;
    r->phase_s = 0;
    r->evidence_s = 0;
}

static void update_phase(drift_run_t *r, float speed, float excess, float into,
                         float remaining, bool centered, float dt)
{
    r->phase_s += dt;
    if (r->phase == DRIFT_ROTATE) {
        bool stable = speed >= 230.0f && excess > 0.14f;
        r->evidence_s = stable ? r->evidence_s + dt : 0;
        if (r->phase_s >= 0.16f && r->evidence_s >= 0.045f && remaining > 270.0f) {
            set_phase(r, DRIFT_COUNTER);
        } else if (r->phase_s >= 0.32f || into >= 210.0f || remaining <= 230.0f) {
            set_phase(r, DRIFT_RECENTER);
        }
    } else if (r->phase == DRIFT_COUNTER) {
        bool settled = excess < 0.055f || (centered && excess < 0.10f);
        r->evidence_s = settled ? r->evidence_s + dt : 0;
        if ((r->phase_s >= 0.13f && r->evidence_s >= 0.040f) ||
            r->phase_s >= 0.24f || remaining <= 200.0f) {
            set_phase(r, DRIFT_RECENTER);
        }
    }
}

drift_output_t drift_update(drift_run_t *r, const car_config_t *c,
                           const int32_t ticks[2], uint8_t mask, float dt)
{
    drift_output_t out = {0};
    r->seconds += dt;
    float wheel_mm[2];
    const float ticks_per_m[2] = {c->left_ticks_per_m, c->right_ticks_per_m};
    for (unsigned i = 0; i < 2; ++i) {
        int64_t delta = (int64_t)ticks[i] - r->previous_ticks[i];
        r->previous_ticks[i] = ticks[i];
        wheel_mm[i] = delta * (1000.0f / ticks_per_m[i]);
        if (fabsf(wheel_mm[i]) > 6.0f * dt * 1000.0f + 2.0f * 1000.0f / ticks_per_m[i]) {
            out.stop = "drift_encoder";
            return out;
        }
        float measured = wheel_mm[i] / dt;
        r->wheel_mm_s[i] += (measured - r->wheel_mm_s[i]) * (dt / (0.035f + dt));
        out.wheel_mm_s[i] = r->wheel_mm_s[i];
    }
    float low = fminf(r->wheel_mm_s[0], r->wheel_mm_s[1]);
    float high = fmaxf(r->wheel_mm_s[0], r->wheel_mm_s[1]);
    bool incompatible = high > 170.0f && (low < -70.0f ||
        (!(r->segment & 1) && fabsf(r->steer) < 0.12f && r->duty >= 14.0f && low < 35.0f));
    r->bad_encoder_s = incompatible ? r->bad_encoder_s + dt : 0;
    if (r->bad_encoder_s >= 0.40f) {
        out.stop = "drift_encoder";
        return out;
    }

    float direction = c->drift_right ? 1.0f : -1.0f;
    unsigned inner = c->drift_right ? 1U : 0U;
    unsigned outer = inner ^ 1U;
    float speed = (r->wheel_mm_s[inner] + r->wheel_mm_s[outer]) * 0.5f;
    float spread = (r->wheel_mm_s[outer] - r->wheel_mm_s[inner]) / fmaxf(speed, 180.0f);
    float distance = fmaxf(0, (wheel_mm[0] + wheel_mm[1]) * 0.5f);
    r->distance_mm += distance;
    /* Discount some apparent motion when the outside wheel surges in the drift. */
    bool sliding_phase = r->phase == DRIFT_ROTATE || r->phase == DRIFT_COUNTER;
    float discount = sliding_phase ? clamp((spread - 0.26f) * 0.35f, 0, 0.18f) : 0;
    r->segment_mm += distance * (1.0f - discount);
    if (r->distance_mm - r->last_motion_mm >= 12.0f) {
        r->last_motion_mm = r->distance_mm;
        r->last_motion_s = r->seconds;
    }
    if (r->seconds >= 60) {
        out.stop = "drift_timeout";
        return out;
    }
    if (r->seconds - r->last_motion_s >= 1.4f && (r->duty >= fminf(16, c->drift_duty) ||
                                                  r->seconds >= 7)) {
        out.stop = "drift_stall";
        return out;
    }

    out.line = line_observe(c, mask, r->correction * 7.0f, true);
    /* Limit optical corrections, and decay their influence when the line disappears. */
    float correction = out.line.mask ? clamp(out.line.center * 0.080f, -0.24f, 0.24f) : 0;
    float tau = out.line.mask ? 0.050f : 0.20f;
    r->correction += (correction - r->correction) * (dt / (tau + dt));

    /* Within an approach window, a sustained inward shift can advance turn-in.
       A line elsewhere on the course cannot jump the planned segment. */
    if (r->segment < 8 && !(r->segment & 1) &&
        r->end_mm[r->segment] - r->segment_mm <= 160.0f &&
        out.line.mask && direction * out.line.center >= 1.5f) {
        r->inward_s += dt;
        if (r->inward_s >= 0.050f) {
            r->segment_mm = fmaxf(r->segment_mm, r->end_mm[r->segment]);
        }
    } else {
        r->inward_s = 0;
    }
    while (r->segment < 8 && r->segment_mm >= r->end_mm[r->segment]) {
        ++r->segment;
        bool corner = (r->segment & 1U) != 0;
        r->entry_speed = corner ? speed : 0;
        set_phase(r, corner ? (speed >= 230.0f ? DRIFT_ROTATE : DRIFT_RECENTER) : DRIFT_CRUISE);
        r->inward_s = 0;
    }
    if (r->segment == 8) {
        out.stop = "drift_done";
        return out;
    }
    out.segment = r->segment + 1;
    out.remaining_mm = r->end_mm[r->segment] - r->segment_mm;

    unsigned arc = r->segment | 1U;
    float arc_length = r->end_mm[arc] - r->end_mm[arc - 1];
    float radius = arc_length / 1.57079633f;
    float geometry = clamp(atanf(155.0f / radius) / 0.52f, 0.12f, 0.85f);
    float limit = c->track_tight_steer_pct * 0.01f;
    float target = r->correction;
    float desired_split = 0;
    float torque_cut = 0;
    if (r->segment & 1) {
        float into = arc_length - out.remaining_mm;
        float release = smoothstep(out.remaining_mm / fminf(230.0f, arc_length * 0.38f));
        float bend = release * (0.43f + 0.57f * smoothstep(into / 95.0f));
        /* Expected speed spread for an approximately 140 mm rear track. This is
           a wheel-speed reference, not a measurement of yaw or body slip angle. */
        float expected = clamp(140.0f / radius, 0.07f, 0.50f);
        float excess = spread - expected;
        bool centered = out.line.mask && fabsf(out.line.center) <= 0.55f;
        update_phase(r, speed, excess, into, out.remaining_mm, centered, dt);
        float trim = r->correction;
        float curvature = geometry * bend;
        float requested_spread = expected * release;
        float kick = 0;
        if (r->phase == DRIFT_ROTATE) {
            float flick = smoothstep(r->phase_s / 0.090f);
            curvature += geometry * 0.65f * flick;
            requested_spread += 0.36f * flick;
            kick = 0.15f * flick;
            trim = clamp(trim, -0.09f, 0.09f);
        } else if (r->phase == DRIFT_COUNTER) {
            /* Keep the rear torque split on the original turn side while the
               front wheels briefly oppose it. Ease the catch as the surge drops. */
            float catch_amount = clamp(0.24f + 0.95f * excess, 0.20f, 0.70f);
            curvature = -geometry * catch_amount;
            requested_spread *= 0.42f;
            trim = clamp(trim, -0.030f, 0.030f);
        } else {
            if (r->phase_s < 0.12f) {
                curvature *= 0.40f + 0.60f * smoothstep(r->phase_s / 0.12f);
            }
            if (centered && out.remaining_mm <= 230.0f && fabsf(excess) < 0.10f) {
                curvature *= 0.70f;
            }
        }
        target = direction * curvature + trim;
        float base_split = c->wheel_mix_pct * 0.01f * bend;
        if (r->phase == DRIFT_COUNTER) {
            base_split *= 0.40f;
        }
        /* Filtered wheel-speed feedback closes the rear differential loop. */
        desired_split = clamp(base_split + kick + 0.70f * (requested_spread - spread), 0, 0.68f);
        if (r->phase == DRIFT_ROTATE || r->phase == DRIFT_COUNTER) {
            float outer_limit = r->entry_speed * (1.18f + 0.50f * requested_spread);
            torque_cut = clamp((r->wheel_mm_s[outer] - outer_limit) /
                               fmaxf(r->entry_speed, 230.0f) * 0.60f, 0, 0.33f);
        }
    } else {
        float lead = clamp(65.0f + fmaxf(0, speed) * 0.16f, 70.0f, 235.0f);
        float approach = smoothstep(1.0f - out.remaining_mm / lead);
        target += direction * geometry * 0.43f * approach;
        desired_split = c->wheel_mix_pct * 0.01f * 0.30f * approach;
    }
    out.phase = r->phase;
    target = clamp(target, -limit, limit);
    float steering_rate = c->track_steer_rate * 0.01f;
    if (r->phase == DRIFT_COUNTER) {
        steering_rate = clamp(steering_rate * 2.2f, 3.5f, 11.0f);
    }
    float step = dt * steering_rate;
    r->steer += clamp(target - r->steer, -step, step);
    r->split += clamp(desired_split - r->split, -dt * 5.0f, dt * 4.0f);
    r->torque_cut += clamp(torque_cut - r->torque_cut, -dt * 0.9f, dt * 3.0f);

    float target_duty = c->drift_duty;
    if (r->segment == 7) {
        float exit_duty = fminf(target_duty, 14.0f);
        target_duty = exit_duty + (target_duty - exit_duty) * smoothstep(out.remaining_mm / 300.0f);
    }
    r->duty = drive_ramp_duty(r->duty, target_duty, c->track_accel_pct_s, dt);
    out.steer = r->steer;
    float duty = r->duty * (1.0f - r->torque_cut);
    out.left = duty * (inner == 0 ? 1.0f - r->split : 1.0f);
    out.right = duty * (inner == 1 ? 1.0f - r->split : 1.0f);
    return out;
}
