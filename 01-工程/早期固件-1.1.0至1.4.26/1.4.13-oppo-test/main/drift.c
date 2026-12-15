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
    }
    float distance = fmaxf(0, (wheel_mm[0] + wheel_mm[1]) * 0.5f);
    r->distance_mm += distance;
    r->segment_mm += distance;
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

    float direction = c->drift_right ? 1.0f : -1.0f;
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
    float bend = 0;
    float entry = 0;
    if (r->segment & 1) {
        float into = arc_length - out.remaining_mm;
        float release = smoothstep(out.remaining_mm / fminf(200.0f, arc_length * 0.36f));
        bend = release * (0.43f + 0.57f * smoothstep(into / 95.0f));
        entry = release * smoothstep(into / 75.0f) * (1.0f - smoothstep((into - 40.0f) / 240.0f));
    } else {
        float lead = 70.0f + 2.5f * r->duty;
        bend = 0.43f * smoothstep(1.0f - out.remaining_mm / lead);
    }
    float limit = c->track_tight_steer_pct * 0.01f;
    float target = clamp(direction * geometry * (bend + 0.18f * entry) + r->correction,
                         -limit, limit);
    if (r->segment & 1 && bend >= 0.43f) {
        /* Keep the planned turn direction when a noisy line appears opposite. */
        target = direction * fmaxf(direction * target, geometry * bend * 0.30f);
    }
    float step = dt * c->track_steer_rate * 0.01f;
    r->steer += clamp(target - r->steer, -step, step);

    float target_duty = c->drift_duty;
    if (r->segment == 7) {
        float exit_duty = fminf(target_duty, 14.0f);
        target_duty = exit_duty + (target_duty - exit_duty) * smoothstep(out.remaining_mm / 300.0f);
    }
    r->duty = drive_ramp_duty(r->duty, target_duty, c->track_accel_pct_s, dt);
    /* Use calibrated-track differential plus a smooth, short torque split at entry. */
    float turn = clamp(r->steer / limit + direction * 0.40f * entry, -1, 1);
    float split = clamp(c->wheel_mix_pct * 0.01f + 0.24f * entry, 0, 0.65f);
    out.steer = r->steer;
    out.left = r->duty * (1.0f + split * fminf(0, turn));
    out.right = r->duty * (1.0f - split * fmaxf(0, turn));
    return out;
}
