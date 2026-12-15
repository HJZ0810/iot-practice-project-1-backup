#include "mission.h"
#include "turn_control.h"

#include <math.h>
#include <string.h>

enum {
    CENTER_STABLE_MS = 20,
    CENTER_LOOKBACK_MS = 40,
    CENTER_LOOKBACK_MM = 36,
    BAR_EDGE_MS = 10,
    CENTER_RECOVER_MM = 75,
    CENTER_RECOVER_MS = 750,
    IR_HOLD_MS = 135,
    IR_INTERVAL_MS = 300
};

static float bound(float x, float min, float max)
{
    return fminf(max, fmaxf(min, x));
}

uint8_t mission_track_order(uint8_t bits, const car_config_t *config)
{
    if (!config->reverse_sensors) {
        return bits;
    }
    uint8_t reversed = 0;
    for (unsigned i = 0; i < 8; ++i) {
        reversed |= ((bits >> i) & 1U) << (7U - i);
    }
    return reversed;
}

uint8_t mission_track_normalize(uint8_t raw, const car_config_t *config)
{
    return mission_track_order(config->dark_high ? raw : (uint8_t)~raw, config);
}

bool mission_track_wide(uint8_t mask, const car_config_t *config)
{
    unsigned width = __builtin_popcount((unsigned)mask);
    unsigned nominal = config->track_width_channels;
    return (mask & 0x03) && (mask & 0xC0) && (mask & 0x18) &&
           width >= (unsigned)config->bar_dark_bits && width >= nominal + 2;
}

static bool centered_mark(uint8_t mask, bool wide)
{
    return (mask & 0x18) && !wide;
}

bool mission_can_start(uint8_t mask, const car_config_t *config)
{
    return (mask == 0 && config->lap_source == 0 && config->launch_on_white) ||
           centered_mark(mask, mission_track_wide(mask, config));
}

const char *mission_phase_name(mission_phase_t phase)
{
    switch (phase) {
        case CAR_FOLLOW: return "follow";
        case CAR_APPROACH: return "approach";
        case CAR_BRAKE: return "brake";
        case CAR_AIM: return "aim";
        case CAR_IR_HOLD: return "ir_hold";
        case CAR_RECENTER: return "recenter";
        case CAR_FINISHED: return "finished";
        case CAR_PARTIAL: return "partial";
        case CAR_FAULT: return "fault";
    }
    return "fault";
}

static void enter(mission_t *m, mission_phase_t phase, uint32_t now)
{
    m->phase = phase;
    m->phase_ms = now;
}

void mission_reset(mission_t *m)
{
    memset(m, 0, sizeof(*m));
    for (int i=0;i<3;i++) m->patch_mm[i]=-1;
    m->finish_mm=-1;
    m->target_laps=1;
    m->phase = CAR_FOLLOW;
}

void mission_abort(mission_t *m, uint32_t ms, const char *reason)
{
    m->fault = reason;
    enter(m, CAR_FAULT, ms);
}

/* Prefer the plausible main-line cluster over a stray isolated detector. */
static float line_position(uint8_t mask, float predicted)
{
    float best_score = 10.0f;
    float best = predicted;
    for (unsigned i = 0; i < 8;) {
        if (!(mask & (1U << i))) {
            ++i;
            continue;
        }
        unsigned first = i;
        do {
            ++i;
        } while (i < 8 && (mask & (1U << i)));
        unsigned width = i - first;
        float centroid = ((float)(first + i - 1) - 7.0f) / 7.0f;
        float score = fabsf(centroid - predicted) - 0.09f * (float)width;
        if (width == 1) {
            score += 0.12f;
        }
        if (score < best_score) {
            best_score = score;
            best = centroid;
        }
    }
    return best;
}

static bool update_center(mission_t *m, mission_input_t in, bool wide)
{
    bool narrow = in.track != 0 && !wide;
    float offset = narrow ? fabsf(line_position(in.track, m->error)) : 1.0f;
    if (narrow && offset <= 0.74f) {
        m->last_narrow_ms = in.ms;
        m->had_narrow = true;
    }
    bool centered = centered_mark(in.track, wide) && offset <= 0.44f;
    if (centered) {
        if (!m->center_visible) {
            m->centered_since_ms = in.ms;
        }
    }
    m->center_visible = centered;
    bool stable = centered && in.ms - m->centered_since_ms >= CENTER_STABLE_MS;
    if (stable) {
        m->stable_center_ms = in.ms;
        m->stable_center_mm = in.distance_mm;
        m->has_stable_center = true;
    }
    return stable;
}

static void reset_patch(patch_tracker_t *p, float rearm_from)
{
    *p = (patch_tracker_t){.allow_from_mm = rearm_from};
}

static unsigned patch_update(mission_t *m, const car_config_t *c, mission_input_t in,
                             bool wide)
{
    patch_tracker_t *p = &m->patch;
    float distance = in.distance_mm;
    if (distance < p->allow_from_mm) {
        return 0;
    }
    if (wide) {
        p->evidence = 0;
        p->leaving = false;
        if (p->on_bar) {
            return 0;
        }
        if (p->bars >= 2 || (p->bars == 1 && distance - p->last_end_mm > c->pair_gap_mm)) {
            /* Another wide region inside the release margin makes the marker ambiguous. */
            reset_patch(p, distance + c->patch_rearm_mm);
            return 0;
        }
        if (p->bars || (m->had_narrow && in.ms - m->last_narrow_ms <= 140)) {
            p->on_bar = true;
            if (!p->bars) p->first_mm=distance;
            p->begin_mm = distance;
        }
        return 0;
    }

    // Count consecutive samples from the trailing edge, not just the last one.
    if (p->on_bar || p->bars) {
        unsigned count = __builtin_popcount((unsigned)in.track);
        bool narrow = (in.track & 0x3c) && !(in.track & 0x81) &&
                      count <= (unsigned)(c->track_width_channels + c->track_width_tolerance) &&
                      (unsigned)__builtin_popcount((unsigned)(in.track & ~(in.track << 1))) == 1;
        unsigned candidate = !in.track ? 2 : narrow ? 1 : 0;
        if (candidate != p->evidence) {
            p->evidence = candidate;
            p->evidence_ms = in.ms;
        }
    }
    if (p->on_bar) {
        if (!p->leaving) {
            p->leaving = true;
            p->leaving_ms = in.ms;
            p->leaving_mm = distance;
        }
        if (in.ms - p->leaving_ms < BAR_EDGE_MS) {
            return 0;
        }
        p->on_bar = p->leaving = false;
        float width = p->leaving_mm - p->begin_mm;
        if (width > c->bar_max_mm) {
            reset_patch(p, distance + c->patch_rearm_mm);
            return 0;
        }
        if (width >= c->bar_min_mm) {
            p->last_end_mm = p->leaving_mm;
            ++p->bars;
        }
    }

    if (p->bars == 0) {
        return 0;
    }
    if (p->bars == 2) {
        bool already_sent = p->announced_b;
        m->b_verified = true;
        m->patch_mm[1] = lroundf(.5f * (p->first_mm + p->last_end_mm));
        reset_patch(p, distance + c->patch_rearm_mm);
        return already_sent ? 0 : 2;
    }
    float gap = distance - p->last_end_mm;
    if (gap > c->pair_gap_mm) {
        reset_patch(p, distance + c->patch_rearm_mm);
        return 0;
    }
    if (p->announced_b || !p->evidence || in.ms - p->evidence_ms < BAR_EDGE_MS ||
        gap < (p->evidence == 2 ? 4.0f : 2.0f)) return 0;
    unsigned kind = p->evidence;
    if (m->patch_mm[kind-1] < 0)
        m->patch_mm[kind-1] = lroundf(.5f * (p->first_mm + p->last_end_mm));
    if (kind == 2) p->announced_b = true;
    else reset_patch(p, distance + c->patch_rearm_mm);
    return kind;
}

static bool record_lap(mission_t *m, const car_config_t *c, uint32_t now, float mark_mm)
{
    m->lap.lap_origin_mm = mark_mm;
    unsigned index = m->lap_count;
    m->lap_ms[index] = now;
    ++m->lap_count;
    bool done=m->lap_count >= (c->mode ? m->target_laps : (unsigned)c->race_laps);
    if (c->mode && !done) {
        m->seen_targets=0;
        m->last_patch=0;
        m->b_verified=false;
        for (int i=0;i<3;i++) m->patch_mm[i]=-1;
        reset_patch(&m->patch, mark_mm+20);
        m->crossing_gap=m->pending_gap=false;
    }
    return done;
}

static bool lap_update(mission_t *m, const car_config_t *c, mission_input_t in,
                       bool wide, bool was_centered, bool center_stable)
{
    lap_tracker_t *lap = &m->lap;
    float progress = in.distance_mm - lap->lap_origin_mm;
    if (c->mode && c->lap_source == 1) {
        return progress >= c->lap_length_mm &&
               record_lap(m, c, in.ms, lap->lap_origin_mm + c->lap_length_mm);
    }

    if (lap->phase == LAP_CLEAR && !in.track && was_centered &&
        !m->patch.bars && !m->patch.on_bar &&
        fabsf(progress - c->lap_length_mm) <= c->lap_window_mm) {
        lap->phase = LAP_WHITE;
        lap->gap_start_mm = in.distance_mm;
        lap->gap_start_ms = in.ms;
    }
    if (lap->phase == LAP_WHITE) {
        float width = in.distance_mm - lap->gap_start_mm;
        if (width > c->gate_max_mm) {
            lap->phase = LAP_CLEAR;
        } else if (in.track) {
            lap->phase = width >= c->gate_min_mm && !wide ? LAP_REACQUIRE : LAP_CLEAR;
            lap->exit_ms = in.ms;
            lap->gap_end_mm = in.distance_mm;
        }
    }
    if (lap->phase == LAP_REACQUIRE) {
        if (wide || in.distance_mm - lap->gap_end_mm > CENTER_RECOVER_MM ||
            in.ms - lap->exit_ms > CENTER_RECOVER_MS) {
            lap->phase = LAP_CLEAR;
        } else if (center_stable) {
            lap->phase = LAP_CLEAR;
            m->finish_mm=lroundf(lap->gap_start_mm);
            return record_lap(m, c, lap->gap_start_ms, lap->gap_start_mm);
        } else if (!in.track && in.ms - lap->exit_ms <= BAR_EDGE_MS) {
            /* One early dark read can come from a printed mark in the white zone. */
            lap->phase = LAP_WHITE;
        }
    }
    if (c->mode && progress>=c->lap_length_mm && lap->phase==LAP_CLEAR) {
        return record_lap(m,c,in.ms,lap->lap_origin_mm+c->lap_length_mm);
    }
    if (progress > c->lap_length_mm + c->lap_window_mm + c->gate_max_mm +
        CENTER_RECOVER_MM) {
        /* Missing finish paint is not a lap. Reopen the next distance window. */
        lap->lap_origin_mm += c->lap_length_mm;
        lap->phase = LAP_CLEAR;
    }
    return false;
}

static void park_at_white(mission_t *m,const car_config_t *c,mission_input_t in)
{
    const lap_tracker_t *lap=&m->lap;
    m->finish_mm=lroundf(lap->gap_start_mm);
    m->parking=true;
    m->park_start_ms=in.ms;
    m->parking_mm=c->tail_offset_mm-c->brake_coast_mm+
        (m->race_through ? lap->gap_end_mm+c->tail_clear_mm : lap->gap_start_mm);
    m->lap.phase=LAP_CLEAR;
}

static void parking_update(mission_t *m,const car_config_t *c,mission_input_t in)
{
    if (in.distance_mm>=m->parking_mm) {
        enter(m,CAR_FINISHED,in.ms);
    } else if (in.ms-m->park_start_ms>4500 ||
               (m->race_through && !in.track && in.distance_mm-m->lap.gap_end_mm>c->loss_limit_mm)) {
        mission_abort(m,in.ms,"line_lost");
    }
}

void mission_count_race_lap(mission_t *m, const car_config_t *c, mission_input_t in)
{
    if (m->phase==CAR_FINISHED || m->phase==CAR_FAULT) return;
    if (m->parking) {parking_update(m,c,in); return;}
    lap_tracker_t *lap=&m->lap;
    if (!m->race_origin_set) {
        m->race_origin_set=true;
        m->lap_heading=in.course_turn_deg;
        m->lap_wheel_heading=in.wheel_turn_deg;
    }
    bool wide=mission_track_wide(in.track,c);
    bool approach=m->had_narrow && in.ms-m->last_narrow_ms<=35 && (m->last_line&0x3c) &&
        !(m->last_line&0x81);
    if (in.track) m->last_line=in.track;
    bool centered=update_center(m,in,wide);
    float progress=in.distance_mm-lap->lap_origin_mm;
    float turn=fabsf(in.course_turn_deg-m->lap_heading);
    float wheel_turn=fabsf(in.wheel_turn_deg-m->lap_wheel_heading);
    float period=c->lap_length_mm;
    // Independent lap clock. A randomly placed white strip is never a lap
    // marker. A plausible wheel arc can back up a dropped gyro stream.
    bool gyro_closed=(in.imu_ok || in.imu_recovering) && fabsf(turn-360)<=62;
    bool wheel_closed=in.encoders_ok && fabsf(wheel_turn-360)<=50;
    bool closed=gyro_closed || (wheel_closed && ((!in.imu_ok && !in.imu_recovering) || turn>=235));
    bool last=m->lap_count+1>=(unsigned)c->race_laps;
    uint32_t previous=m->lap_count ? m->lap_ms[m->lap_count-1] : 0;
    if (in.ms-previous>=(uint32_t)c->max_run_s*1000) {
        mission_abort(m,in.ms,"run_timeout"); return;
    }
    // A shoulder disappearing while yawing strongly away from the line
    // is a recovery event. Do not commit to 600 mm of blind straight travel.
    // At speed the bar can sweep through center for one sample just
    // before going blank. Keep the edge evidence until a settled return.
    if (!wide && (in.track&0x81) && !(in.track&0x18)) {
        m->race_edge_ms=in.ms;
        m->race_edge_recent=true;
    } else if (centered || in.ms-m->race_edge_ms>75) {
        m->race_edge_recent=false;
    }
    bool recent_sweep=m->race_edge_recent && in.imu_ok && fabsf(in.yaw_dps)>=30 && !in.map_bridge;
    bool sweeping_away=in.imu_ok && !in.map_bridge &&
        (((m->last_line&0xf0) && !(m->last_line&0x0f) && in.yaw_dps < -50) ||
         ((m->last_line&0x0f) && !(m->last_line&0xf0) && in.yaw_dps > 50));
    if (in.track) m->gap_rejected=false;
    else if ((recent_sweep || sweeping_away || in.drift_edge_loss) && lap->phase==LAP_CLEAR) m->gap_rejected=true;
    if (lap->phase==LAP_CLEAR && !in.track && !m->gap_rejected && (approach || in.map_bridge ||
        (closed && m->had_narrow && in.ms-m->last_narrow_ms<65))) {
        m->gate_candidate=!m->ignore_white && (last || m->first_white);
        lap->phase=LAP_WHITE;
        lap->gap_start_mm=in.distance_mm;
        lap->gap_start_ms=in.ms;
        m->bridge_wheel_delta_mm=in.wheel_delta_mm;
    }
    if (progress>=period && m->lap_count<(unsigned)c->race_laps) {
        if (closed) {
            m->lap_heading=in.course_turn_deg;
            m->lap_wheel_heading=in.wheel_turn_deg;
            record_lap(m,c,in.ms,lap->lap_origin_mm+period);
        } else if (progress>period+fminf(c->lap_window_mm,.12f*period)) {
            mission_abort(m,in.ms,"gate_missing"); return;
        }
    }
    // Preserve the entry decision across a lap boundary, even when the
    // near and far edges straddle the finish. Never wait for a future strip.
    bool done=m->lap_count>=(unsigned)c->race_laps;
    if (done && (!m->gate_candidate || lap->phase==LAP_CLEAR)) {
        enter(m,CAR_FINISHED,in.ms); return;
    }
    if (lap->phase==LAP_WHITE) {
        float width=in.distance_mm-lap->gap_start_mm;
        if (width>c->gate_max_mm || in.ms-lap->gap_start_ms>4800) {
            mission_abort(m,in.ms,"line_lost"); return;
        }
        float confirm=fmaxf(c->gate_min_mm,fminf(135,.25f*c->gate_max_mm));
        if (!in.track && m->gate_candidate && !m->race_through &&
            width>=fminf(confirm,c->tail_offset_mm-c->brake_coast_mm)) {
            park_at_white(m,c,in);
            parking_update(m,c,in); return;
        }
        if (in.track) {
            lap->phase=!wide && width>=confirm && m->gate_candidate ? LAP_REACQUIRE : LAP_CLEAR;
            lap->exit_ms=in.ms; lap->gap_end_mm=in.distance_mm;
        }
    }
    if (lap->phase==LAP_REACQUIRE) {
        bool stable_shoulder=m->last_narrow_ms==in.ms && in.ms-lap->exit_ms>=25 &&
                             in.distance_mm-lap->gap_end_mm>=5;
        if (centered || stable_shoulder) {
            park_at_white(m,c,in);
            if (m->parking) parking_update(m,c,in);
            return;
        }
        if (!in.track && in.ms-lap->exit_ms<=BAR_EDGE_MS) lap->phase=LAP_WHITE;
        else if (wide || in.distance_mm-lap->gap_end_mm>120 || in.ms-lap->exit_ms>750)
            lap->phase=LAP_CLEAR;
    }
    if (done && lap->phase==LAP_CLEAR) enter(m,CAR_FINISHED,in.ms);
}

static float lost_speed(mission_t *m, const car_config_t *c, mission_input_t in, float cruise)
{
    if (!m->line_lost) {
        m->line_lost = true;
        m->lost_from_mm = in.distance_mm;
        m->lost_from_ms = in.ms;
        m->lost_steering = m->steering;
    }
    float limit_mm = c->loss_limit_mm;
    uint32_t limit_ms = c->loss_limit_ms;
    bool bridge = in.map_bridge || m->patch.bars || m->patch.on_bar || m->lap.phase != LAP_CLEAR || m->crossing_gap;
    if (!m->seen_line) {
        limit_mm = c->gate_max_mm;
        limit_ms = c->launch_on_white ? 4800 : 950;
    } else if (c->mode && bridge) {
        limit_mm=c->gate_max_mm;
        limit_ms=4800;
    } else if (bridge) {
        float length = m->patch.bars || m->patch.on_bar ? c->pair_gap_mm + CENTER_RECOVER_MM :
                                                        c->gate_max_mm + CENTER_RECOVER_MM;
        limit_mm = fmaxf(limit_mm, length);
        float pace = c->mode ? fminf(c->crawl_mm_s,.5f*cruise) : c->crawl_mm_s;
        uint32_t needed = (uint32_t)(1000.0f * length / pace) + 180U;
        if (limit_ms < needed) {
            limit_ms = needed > 4500U ? 4500U : needed;
        }
    }
    uint32_t elapsed = in.ms - m->lost_from_ms;
    if (in.distance_mm - m->lost_from_mm > limit_mm || elapsed > limit_ms) {
        mission_abort(m, in.ms, m->seen_line ? "line_lost" : "start_line_missing");
        return 0.0f;
    }
    m->filtered_derivative = 0.0f;
    m->last_ms = in.ms;
    float steer = bound(m->lost_steering, -0.38f, 0.38f);
    if (in.map_bridge) {
        m->steering=in.gap_steer;
    } else if (bridge || !m->seen_line) {
        float heading_error = bridge ? (in.wheel_delta_mm - m->bridge_wheel_delta_mm) * 0.012f : 0;
        m->steering = bound(0.24f * steer - heading_error, -0.23f, 0.23f);
    } else {
        float recovery = bound(((float)elapsed - 90.0f) / 200.0f, 0.0f, 1.0f);
        float bias = fabsf(m->error) > 0.16f ? copysignf(0.38f, m->error) : steer;
        m->steering = steer + recovery * (bias - steer);
    }
    if (c->mode && m->crossing_gap) return fminf(cruise, fmaxf(c->crawl_mm_s, .65f*cruise));
    if (c->mode && (m->patch.bars || m->patch.on_bar))
        return fminf(cruise,fmaxf(c->crawl_mm_s,.5f*cruise));
    return fminf(cruise, c->crawl_mm_s);
}

static float tracking_speed(mission_t *m, const car_config_t *c, mission_input_t in, bool wide)
{
    float cruise = c->mode ? c->target_mm_s : c->race_mm_s;
    if (wide) {
        if (!m->on_wide_mark) {
            m->wide_start_mm = in.distance_mm;
            m->wide_start_ms = in.ms;
            m->on_wide_mark = true;
        }
        float width_limit = c->bar_max_mm + 50.0f;
        float pace = c->mode ? fminf(c->crawl_mm_s,.5f*cruise) : c->crawl_mm_s;
        uint32_t time_limit = (uint32_t)(1000.0f * width_limit / pace) + 250U;
        if (in.distance_mm - m->wide_start_mm > width_limit ||
            in.ms - m->wide_start_ms > time_limit) {
            mission_abort(m, in.ms, "wide_stuck");
            return 0.0f;
        }
        m->line_lost = false;
        m->filtered_derivative = 0.0f;
        float heading_error = (in.wheel_delta_mm - m->bridge_wheel_delta_mm) * 0.012f;
        m->steering = bound(-heading_error, -0.23f, 0.23f);
        m->last_ms = in.ms;
        return c->mode ? .5f*cruise : fminf(cruise, c->crawl_mm_s);
    }

    bool from_wide = m->on_wide_mark;
    m->on_wide_mark = false;
    if (!in.track) {
        return lost_speed(m, c, in, cruise);
    }

    float dt = bound((in.ms - m->last_ms) / 1000.0f, 0.003f, 0.030f);
    float predicted = bound(m->error + 0.020f * m->filtered_derivative, -1.0f, 1.0f);
    float measurement = line_position(in.track, predicted);
    bool reacquired = m->line_lost || !m->seen_line || from_wide;
    float derivative = reacquired ? 0.0f : (measurement - m->last_measurement) / dt;
    m->last_measurement = measurement;
    m->error += dt / (0.020f + dt) * (measurement - m->error);
    m->filtered_derivative += dt / (0.030f + dt) *
                              (bound(derivative, -25.0f, 25.0f) - m->filtered_derivative);
    float steer = bound(m->error * c->steer_kp_milli / 1000.0f +
                        m->filtered_derivative * c->steer_kd_ms / 1000.0f, -1.0f, 1.0f);
    m->steering += bound(steer - m->steering, -12.0f * dt, 12.0f * dt);
    m->seen_line = true;
    m->line_lost = false;
    m->last_ms = in.ms;

    float bend = bound(fmaxf(fabsf(m->steering), fabsf(measurement)) * 1.4f, 0.0f, 1.0f);
    float target = cruise + (fminf(cruise, c->corner_mm_s) - cruise) * bend;
    if (c->mode && (m->patch.bars || m->patch.on_bar)) return fminf(target,.5f*cruise);
    if (m->patch.bars || m->lap.phase != LAP_CLEAR) {
        target = fminf(target, c->crawl_mm_s);
    }
    return target;
}

static void aim_step(mission_t *m, const car_config_t *c, mission_input_t in, mission_output_t *out)
{
    if (m->phase == CAR_AIM || m->phase == CAR_IR_HOLD) {
        out->pan_us = m->target_side < 0 ? c->pan_left_us : c->pan_right_us;
        out->speed_mm_s = fminf(out->speed_mm_s, .5f*c->target_mm_s);
        if (m->pause_at_patch && in.distance_mm>=m->send_after_mm) {
            out->brake=true;
            out->speed_mm_s=0;
            if (m->phase==CAR_AIM && !in.wheels_still && in.ms-m->phase_ms>1100U+(uint32_t)c->aim_settle_ms) {
                mission_abort(m,in.ms,"stop_unsettled"); return;
            }
        }
    }
    uint32_t elapsed = in.ms - m->phase_ms;
    switch (m->phase) {
        case CAR_AIM:
            if ((!m->pause_at_patch || in.wheels_still) && elapsed >= (uint32_t)c->aim_settle_ms && in.distance_mm >= m->send_after_mm &&
                (!m->shot_count || in.ms - m->last_shot_ms >= IR_INTERVAL_MS)) {
                out->fire_addr = m->target_side < 0 ? c->left_addr : c->right_addr;
                m->last_shot_ms = in.ms;
                ++m->shot_count;
                enter(m, CAR_IR_HOLD, in.ms);
            }
            break;
        case CAR_IR_HOLD:
            if (elapsed >= IR_HOLD_MS) {
                enter(m, CAR_RECENTER, in.ms);
            }
            break;
        case CAR_RECENTER:
            if (elapsed >= (uint32_t)c->pan_return_ms) {
                enter(m, CAR_FOLLOW, in.ms);
            }
            break;
        default:
            break;
    }
}

// The module is centered on the nose. Angles are relative to the
// settled chassis, in the continuous, clockwise-positive gyro frame.
bool mission_pivoting(const mission_t *m)
{
    return m->fixed_ir && m->phase>=CAR_BRAKE && m->phase<=CAR_RECENTER;
}

// An Ackermann chassis cannot spin about its centre without tyre slip.
// Travel along two arcs, then replay their measured lengths in reverse order.
static void arc_begin(mission_t *m,arc_leg_t leg,mission_input_t in)
{
    arc_motion_t *a=&m->arc;
    *a=(arc_motion_t){.leg=leg,.origin={in.pivot_left_mm,in.pivot_right_mm},
        .start_yaw=in.yaw_deg,.since_ms=in.ms,.steer_ms=in.ms,.sample_ms=in.ms,.progress_ms=in.ms,
        .first_mm=a->first_mm,.first_yaw=a->first_yaw,.reverse_mm=a->reverse_mm,
        .target_mm=a->target_mm,.brake_roll_mm=a->brake_roll_mm};
}

static void arc_home(mission_t *m,mission_input_t in)
{
    m->last_ms=in.ms;
    m->filtered_derivative=m->steering=m->error=m->last_measurement=0;
    m->line_lost=m->on_wide_mark=m->has_stable_center=m->center_visible=false;
    m->turn_error=0;
    m->return_drift=m->pose_x;
    m->rejoining=true;
    m->return_gap=!m->parked_line && m->target_side>0 && m->patch.announced_b;
    m->rejoin_mm=m->park_mm;
    m->rejoin_heading_delta=0;
    m->rejoin_line=0;
    m->rejoin_ms=in.ms;
    m->on_line_ms=0;
    m->bridge_wheel_delta_mm=in.wheel_delta_mm;
    enter(m,CAR_FOLLOW,in.ms);
}

// Stop with the previous steering command. A wheel pulse or yaw disturbance
// restarts the quiet interval instead of consuming any of the next leg.
static bool arc_settled(mission_t *m,const car_config_t *c,mission_input_t in)
{
    arc_motion_t *a=&m->arc;
    if (!a->stop_ms) a->stop_ms=in.ms;
    if (!in.wheels_still || fabsf(in.yaw_dps)>=4) a->settled_ms=0;
    else if (!a->settled_ms || fabsf(in.yaw_deg-a->rest_yaw)>.5f ||
             fabsf(in.pivot_left_mm-a->rest_wheel[0])>.5f ||
             fabsf(in.pivot_right_mm-a->rest_wheel[1])>.5f) {
        a->settled_ms=in.ms;
        a->rest_wheel[0]=in.pivot_left_mm;
        a->rest_wheel[1]=in.pivot_right_mm;
        a->rest_yaw=in.yaw_deg;
    }
    if (a->settled_ms && in.ms-a->settled_ms>=(uint32_t)c->arc_rest_ms) return true;
    // The timeout covers failure to settle, not the requested dwell time.
    if (c->arc_wait_ms && in.ms-a->stop_ms>(uint32_t)c->arc_wait_ms+(uint32_t)c->arc_rest_ms)
        mission_abort(m,in.ms,"stop_unsettled");
    return false;
}

static mission_output_t pivot_step(mission_t *m,const car_config_t *c,mission_input_t in)
{
    mission_output_t o={.pan_us=c->pan_center_us,.brake=true};
    arc_motion_t *a=&m->arc;
    int side=m->target_side;
    if (!in.imu_ok || !isfinite(in.yaw_deg) || !isfinite(in.yaw_dps)) {
        mission_abort(m,in.ms,"imu_lost"); return o;
    }
    if (!in.encoders_ok || !isfinite(in.pivot_left_mm) || !isfinite(in.pivot_right_mm) ||
        !isfinite(in.pivot_drift_mm)) {
        mission_abort(m,in.ms,"competition_encoder"); return o;
    }
    // Integrate signed travel in the line's frame, including initial roll.
    float step=in.pivot_drift_mm-m->pose_mm;
    float mid=(.5f*(m->pose_yaw+in.yaw_deg)-m->entry_deg)*.017453293f;
    m->pose_x+=step*cosf(mid); m->pose_y+=step*sinf(mid);
    m->pose_mm=in.pivot_drift_mm; m->pose_yaw=in.yaw_deg;
    if (m->phase==CAR_BRAKE) {
        if (!arc_settled(m,c,in)) return o;
        m->stopped_yaw=in.yaw_deg;
        a->brake_roll_mm=in.pivot_drift_mm;
        arc_begin(m,ARC_OUT,in);
        enter(m,CAR_AIM,in.ms);
        return o;
    }
    if (m->phase==CAR_IR_HOLD) {
        if (arc_settled(m,c,in) && in.ms-m->phase_ms>=(uint32_t)c->arc_hold_ms) {
            enter(m,CAR_RECENTER,in.ms);
            arc_begin(m,ARC_TARGET_BACK,in);
        }
        return o;
    }

    bool first=a->leg==ARC_OUT;
    bool reverse=a->leg==ARC_REVERSE;
    bool approach=a->leg==ARC_TARGET;
    bool retreat=a->leg==ARC_TARGET_BACK;
    bool retrace=a->leg==ARC_RETRACE;
    bool home=a->leg==ARC_HOME;
    bool origin=a->leg==ARC_ORIGIN;
    bool straight=approach || retreat || origin;
    int drive=origin ? a->origin_dir : (first || approach || retrace ? 1 : -1);
    int steer=(first || home) ? side : reverse || retrace ? -side : 0;
    int yaw_sign=drive*steer;
    o.steering=steer;
    float l=drive*(in.pivot_left_mm-a->origin[0]),r=drive*(in.pivot_right_mm-a->origin[1]);
    float ds=.5f*(l+r);
    float angle=yaw_sign*(in.yaw_deg-a->start_yaw);
    float goal=retrace ? a->first_yaw : home ? m->stopped_yaw : origin ? m->entry_deg : m->aim_deg;
    float error=goal-in.yaw_deg;
    float left_deg=yaw_sign*error;
    m->turn_error=error;
    float length=first ? (side<0 ? c->aim_advance_mm : c->right_aim_advance_mm) :
        reverse ? 100+9*fabsf(m->aim_deg-m->entry_deg) :
        approach ? (side<0 ? c->target_advance_mm : c->right_target_advance_mm) :
        retreat ? a->target_mm : retrace ? a->reverse_mm :
        home ? a->first_mm : a->origin_length;
    float rem=length-ds;
    float dt=fminf(.025f,(in.ms-a->sample_ms)*.001f);
    if (dt>0) a->speed+=((ds-a->last_mm)-dt*a->speed)/(.04f+dt);
    a->last_mm=ds; a->sample_ms=in.ms;
    a->peak[0]=fmaxf(a->peak[0],l); a->peak[1]=fmaxf(a->peak[1],r);
    if (l<a->peak[0]-2 || r<a->peak[1]-2 ||
        (fmaxf(l,r)>18 && fminf(l,r)<1) ||
        angle < -4 || (first && ds>50 && angle<1.5f) || (straight && fabsf(error)>6)) {
        mission_abort(m,in.ms,"pivot_stall"); return o;
    }
    // Check progress repeatedly, including a wheel that jams mid-arc.
    float dl=l-a->checkpoint[0],dr=r-a->checkpoint[1];
    if (dl+dr>=42) {
        if (fminf(dl,dr)<1 || (reverse && angle-a->checkpoint_yaw<.8f)) {
            mission_abort(m,in.ms,"pivot_stall"); return o;
        }
        a->checkpoint[0]=l; a->checkpoint[1]=r; a->checkpoint_yaw=angle;
    }
    if (rem < -10 || fabsf(in.pivot_drift_mm-.5f*(in.pivot_left_mm+in.pivot_right_mm))>1 ||
        (!straight && left_deg < (home || retrace ? -5.f : -2.f))) {
        mission_abort(m,in.ms,"pivot_limit"); return o;
    }
    if (a->paused) {
        if (!arc_settled(m,c,in)) return o;
        a->paused=false; a->moving=false;
        a->steer_ms=a->progress_ms=in.ms; a->power=0;
        a->settled_ms=a->stop_ms=0;
    }
    if (ds>a->progress+1) {a->progress=ds; a->progress_ms=in.ms;}
    // Check for renewed wheel or gyro motion while the servo changes direction.
    if (!a->moving) {
        bool ready=arc_settled(m,c,in);
        if (in.ms-a->steer_ms<(uint32_t)c->arc_steer_ms || !ready) return o;
        a->moving=true;
        a->progress_ms=in.ms;
        a->settled_ms=a->stop_ms=0;
    }
    float toward=yaw_sign*in.yaw_dps;
    float braking_mm=bound(.032f*a->speed,0,6);
    bool angle_stop=(first || reverse) && left_deg<=bound(.032f*toward,0,1.5f);
    if (angle_stop || rem<=braking_mm ||
        ((retrace || home) && left_deg<=0 && rem<5)) a->stopping=true;
    if (a->stopping) {
        a->power=0;
        o.steering=a->last_steer;
        if (!arc_settled(m,c,in)) return o;
        // Include rolling after the brake in both recorded distances.
        if (reverse) {
            if (left_deg>0) {
                if (rem<=0) {mission_abort(m,in.ms,"pivot_limit");return o;}
                a->stopping=false; a->settled_ms=a->stop_ms=0; a->progress_ms=in.ms;
                return o;
            }
            if (fabsf(left_deg)>4) {
                mission_abort(m,in.ms,"pivot_limit"); return o;
            }
        }
        if (first) {
            a->first_mm=ds; a->first_yaw=in.yaw_deg;
            arc_begin(m,ARC_REVERSE,in);
            return o;
        }
        if (reverse) {
            a->reverse_mm=ds;
            arc_begin(m,ARC_TARGET,in);
            return o;
        }
        if (approach) {
            if (fabsf(error)>2 || fabsf(rem)>8) {
                mission_abort(m,in.ms,"pivot_limit"); return o;
            }
            a->target_mm=ds;
            if (m->shot_count && in.ms-m->last_shot_ms<IR_INTERVAL_MS) return o;
            o.fire_addr=side<0 ? c->left_addr : c->right_addr;
            m->last_shot_ms=in.ms; ++m->shot_count;
            enter(m,CAR_IR_HOLD,in.ms);
            return o;
        }
        if (fabsf(error)>4 || fabsf(rem)>8) {
            mission_abort(m,in.ms,"pivot_limit");return o;
        }
        if (retreat) { arc_begin(m,ARC_RETRACE,in); return o; }
        if (retrace) { arc_begin(m,ARC_HOME,in); return o; }
        if (home) {
            // Remove initial roll and residual longitudinal error with a
            // straight leg, rather than extending the last steering arc.
            float correction=c->arc_home_offset_mm-m->pose_x;
            arc_begin(m,ARC_ORIGIN,in);
            a->origin_dir=correction>=0 ? 1 : -1;
            a->origin_length=fabsf(correction)<1 ? 0 : fabsf(correction);
        } else if (origin) {
            if (fabsf(m->pose_x-c->arc_home_offset_mm)>10 || fabsf(m->pose_y)>18)
                mission_abort(m,in.ms,"pivot_drift");
            else {o.steering=0; arc_home(m,in);}
        }
        return o;
    }
    if (in.ms-a->progress_ms>1150) {mission_abort(m,in.ms,"pivot_stall"); return o;}
    // Slow down before every reversal. Use the same steering sign when
    // undoing an arc; only the longitudinal direction changes.
    float lock=1;
    if (retrace || home) {
        if (length>1) {
            float planned=(goal-a->start_yaw)*bound(ds/length,0,1);
            float ahead=yaw_sign*(in.yaw_deg-a->start_yaw-planned);
            lock=bound(1-.14f*ahead,.4f,1);
        }
        if (left_deg<=0) lock=0;
    }
    if (straight) {
        o.steering=drive*bound(.08f*error-.004f*in.yaw_dps,-.45f,.45f);
    } else o.steering=steer*lock;
    a->last_steer=o.steering;
    float pace=fminf(120,c->crawl_mm_s);
    pace=fminf(pace,48+2.4f*fmaxf(0,rem));
    if (first || reverse) pace=fminf(pace,42+6*fmaxf(0,left_deg));
    if (straight) pace=fminf(pace,85);
    float ceiling=in.cruise_duty ? in.cruise_duty : c->max_duty_pct;
    float demand=c->breakaway_pct+.001f*(c->wheel_ff*pace+c->wheel_kp*(pace-a->speed));
    a->power=bound(a->power+85*dt,0,bound(demand,0,ceiling));
    // Inner rear wheel follows the shorter arc, even when both reverse.
    float split=straight ? 0 : bound(.03f*c->wheel_mix_pct,0,.65f)*lock;
    float outer=a->power, inner=outer-split*fmaxf(0,outer-.65f*c->breakaway_pct);
    o.turn_left_pct=drive*(steer<0 ? inner : outer);
    o.turn_right_pct=drive*(steer>0 ? inner : outer);
    o.brake=outer<=0;
    return o;
}

// Recover lateral position at crawl speed. A genuine B gap keeps its
// existing pair detector and distance budget. Never invent a C or lap on
// a short blank caused by tyre slip during the turn.
static bool rejoin_step(mission_t *m,const car_config_t *c,mission_input_t in,mission_output_t *o)
{
    float dx=in.distance_mm-m->rejoin_mm;
    float err=m->entry_deg+m->rejoin_heading_delta-in.yaw_deg;
    bool wide=mission_track_wide(in.track,c);
    bool single=in.track && !wide &&
        __builtin_popcount((unsigned)(in.track&~(in.track<<1)))==1 &&
        __builtin_popcount((unsigned)in.track)<=c->track_width_channels+c->track_width_tolerance;
    float pos=single ? line_position(in.track,0) : 0;
    bool center=single && fabsf(pos)<=.15f;
    m->turn_error=err;
    if (!in.imu_ok || !in.encoders_ok || !isfinite(err) || !isfinite(in.yaw_dps) || !isfinite(dx)) {
        o->brake=true;
        if (!in.encoders_ok || !isfinite(dx)) mission_abort(m,in.ms,"competition_encoder");
        else if (!in.imu_recovering) mission_abort(m,in.ms,"imu_lost");
        m->on_line_ms=0;
        return true;
    }
    // Let normal patch tracking process the second bar, but cap speed.
    if (m->return_gap && (wide || m->patch.on_bar || m->patch.announced_b)) {
        if (dx>c->gate_max_mm || in.ms-m->rejoin_ms>4800) {
            o->brake=true; mission_abort(m,in.ms,"pivot_offline"); return true;
        }
        return false;
    }
    if (m->return_gap) {
        m->return_gap=false; m->rejoin_mm=in.distance_mm; m->rejoin_ms=in.ms; dx=0;
        // A mapped bend can change the local tangent across the white section.
        m->rejoin_heading_delta=in.yaw_deg-m->entry_deg;
        m->turn_error=err=0;
    }
    float blind_limit=m->target_side ? fminf(85,c->loss_limit_mm) : 55;
    uint32_t elapsed=in.ms-m->rejoin_ms;
    if (dx>185 || (!single && (dx>blind_limit || elapsed>1200)) || elapsed>2400 || fabsf(err)>18) {
        o->brake=true; mission_abort(m,in.ms,"pivot_offline"); return true;
    }
    if (!center || fabsf(err)>14 || fabsf(in.yaw_dps)>12) m->on_line_ms=0;
    else if (!m->on_line_ms) m->on_line_ms=in.ms;
    else if (in.ms-m->on_line_ms>=40) {
        m->rejoining=false;
        m->turn_error=0;
        m->line_lost=false;
        m->last_measurement=m->error=pos;
        m->filtered_derivative=m->steering=0;
        m->last_ms=in.ms;
        return false;
    }
    // Edge sensors guide recovery. A bar or split mask cannot select a side.
    // On an empty mask, search opposite the preceding turn with yaw feedback.
    float rate=.004f*in.yaw_dps;
    float steer=bound(.04f*err-rate,-.23f,.23f);
    if (single) {
        m->rejoin_line=in.track;
        float optical=center ? 0 : bound(1.35f*pos,-.78f,.78f);
        steer=optical+(center ? .040f : .014f)*err-rate;
    } else if (!in.track) {
        // After seeing the line, a dropout must not restart the initial turn.
        float hint=m->rejoin_line ? line_position(m->rejoin_line,0) : -m->target_side;
        steer=.074f*(err+11.5f*hint)-rate;
    }
    o->steering=bound(steer,-.78f,.78f);
    o->speed_mm_s=fminf(110,c->crawl_mm_s);
    return true;
}

mission_output_t mission_update(mission_t *m, const car_config_t *c, mission_input_t in)
{
    mission_output_t out = {.pan_us = c->pan_center_us};
    if (m->phase == CAR_FINISHED || m->phase == CAR_PARTIAL || m->phase == CAR_FAULT) {
        return out;
    }
    uint32_t lap_start = c->mode && m->lap_count ? m->lap_ms[m->lap_count-1] : 0;
    if (in.ms-lap_start >= (uint32_t)c->max_run_s * 1000U) {
        mission_abort(m, in.ms, "run_timeout");
        out.brake=true;
        return out;
    }

    if (c->mode && m->fixed_ir && !in.imu_ok) {
        if (!in.imu_recovering) {
            mission_abort(m,in.ms,"imu_lost"); out.brake=true; return out;
        }
        // Follow optical guidance through short gaps. Hold still if a
        // stationary manoeuvre is pending. Never signal on stale yaw.
        if (mission_pivoting(m) || m->phase==CAR_APPROACH) {
            // The wheels were braked during the dropout. Require rest and
            // a new ramp instead of resuming the previous drive level.
            m->arc.power=0;
            m->arc.paused=true;
            m->arc.settled_ms=0; out.brake=true; return out;
        }
    }
    if (mission_pivoting(m)) return pivot_step(m,c,in);
    if (m->rejoining && rejoin_step(m,c,in,&out)) return out;
    bool wide = mission_track_wide(in.track, c);
    bool was_centered = m->has_stable_center &&
                        in.ms - m->stable_center_ms <= CENTER_LOOKBACK_MS &&
                        in.distance_mm - m->stable_center_mm <= CENTER_LOOKBACK_MM;
    bool centered = update_center(m, in, wide);
    if (in.track && !wide && !m->crossing_gap && !m->on_wide_mark && !m->patch.bars && !m->patch.on_bar && m->lap.phase == LAP_CLEAR) {
        m->bridge_wheel_delta_mm = in.wheel_delta_mm;
    }
    if (lap_update(m, c, in, wide, was_centered, centered)) {
        enter(m, c->mode && m->shot_count != 2*m->target_laps ? CAR_PARTIAL : CAR_FINISHED, in.ms);
        return out;
    }
    if (m->phase == CAR_FAULT) {
        return out;
    }
    // A straight blank has no transverse bar. Hold the entry heading and
    // confirm only after recovering a continuous center outside the finish gate.
    if (c->mode) {
        if (wide || m->patch.bars || m->patch.on_bar) {
            m->crossing_gap=m->pending_gap=false;
        } else if (!in.track && !m->line_lost) {
            m->pending_gap=false;
            m->gap_mapped=in.map_bridge;
            // The bar rearm distance only suppresses a second bar event.
            // A white strip may immediately follow a bar or a shoulder.
            bool shoulder=m->had_narrow && in.ms-m->last_narrow_ms<=35 &&
                fabsf(m->last_measurement)<=.44f && fabsf(m->steering)<.55f;
            m->crossing_gap=m->seen_line && (in.map_bridge || shoulder || (was_centered &&
                fabsf(m->steering)<.32f && fabsf(m->last_measurement)<.44f));
        } else if (in.track && m->crossing_gap) {
            m->crossing_gap=false;
            m->gap_exit_mm=in.distance_mm;
            m->pending_gap=m->lost_from_mm>=m->patch.allow_from_mm &&
                in.distance_mm-m->lost_from_mm>=65 &&
                (m->gap_mapped || fabsf(in.wheel_delta_mm-m->bridge_wheel_delta_mm)<32);
        }
        if (m->pending_gap && in.distance_mm-m->gap_exit_mm>CENTER_RECOVER_MM) m->pending_gap=false;
        if (m->pending_gap && centered && m->lap.phase==LAP_CLEAR) {
            m->pending_gap=false;
            if (m->patch_mm[2]<0) {
                m->patch_mm[2]=lroundf(.5f*(m->lost_from_mm+m->gap_exit_mm));
                m->last_patch=3;
            }
        }
    }
    if (m->lap.phase == LAP_CLEAR) {
        unsigned patch = patch_update(m, c, in, wide);
        if (patch) {
            m->last_patch = patch;
            unsigned bit = 1U << (patch - 1);
            if (c->mode && !(m->seen_targets & bit)) {
                m->seen_targets |= bit;
                m->target_side = patch == 1 ? -1 : 1;
                int advance = patch == 1 ? c->aim_advance_mm : c->right_aim_advance_mm;
                m->send_after_mm = in.distance_mm + advance;
                if (m->fixed_ir) {
                    m->entry_deg=in.yaw_deg;
                    m->aim_deg=in.yaw_deg+(patch==1 ? c->pivot_left_deg : c->pivot_right_deg);
                    m->park_mm=in.distance_mm;
                    m->parked_line=in.track;
                    m->arc=(arc_motion_t){0};
                    m->pose_x=m->pose_y=m->pose_mm=0;
                    m->pose_yaw=in.yaw_deg;
                    arc_begin(m,ARC_OUT,in);
                    enter(m,CAR_BRAKE,in.ms);
                    if (!in.imu_ok) {out.brake=true; return out;}
                    return pivot_step(m,c,in);
                } else enter(m, CAR_AIM, in.ms);
            }
        }
    }

    out.speed_mm_s = tracking_speed(m, c, in, wide);
    if (c->mode && !m->fixed_ir) aim_step(m, c, in, &out);
    if (m->rejoining && m->return_gap && !in.map_bridge && !in.track) {
        float bias=bound(.04f*m->turn_error-.002f*in.yaw_dps,-.20f,.20f);
        m->steering=bound(.55f*m->steering+bias,-.28f,.28f);
    }
    if (m->rejoining) out.speed_mm_s=fminf(out.speed_mm_s,c->crawl_mm_s);
    out.steering = m->steering;
    return out;
}
