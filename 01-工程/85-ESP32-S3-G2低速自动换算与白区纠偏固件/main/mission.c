#include "mission.h"
#include "turn_control.h"
#include "pan_servo.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

enum {
    CENTER_STABLE_MS = 20,
    CENTER_LOOKBACK_MS = 40,
    CENTER_LOOKBACK_MM = 36,
    BAR_EDGE_MS = 10,
    CENTER_RECOVER_MM = 75,
    CENTER_RECOVER_MS = 750,
    IR_HOLD_MS = 135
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

// Every race command, including older clients, uses the distance/turn clock.
// The line controller handles short obscured sections independently.
void mission_race_start(mission_t *m)
{
    m->ignore_white=m->continuous_line=true;
    m->first_white=m->race_through=m->parking=m->gate_candidate=false;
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
            // White after the first stripe is only a candidate. Confirm the
            // second stripe with encoder travel before committing the car.
            if (m->fixed_ir && p->bars==1 && p->announced_b &&
                distance-p->begin_mm>=c->bar_min_mm && distance-p->begin_mm<=c->bar_max_mm) {
                m->b_verified=true;
                m->patch_mm[1]=lroundf(.5f*(p->first_mm+p->begin_mm));
                reset_patch(p,distance+c->patch_rearm_mm);
                return 2;
            }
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
        bool already_sent = p->announced_b && !m->fixed_ir;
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
    if (m->fixed_ir && kind==2) {
        p->announced_b=true;
        return 0;
    }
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
    // Keep CAR_FOLLOW and normal line feedback until the extra encoder travel
    // is complete. Never count an additional lap, even for an eight-lap run.
    if (m->finish_target_mm>0) {
        uint32_t elapsed=in.ms-m->lap_ms[m->lap_count-1];
        if (!in.encoders_ok) mission_abort(m,in.ms,"competition_encoder");
        else if (elapsed>=(uint32_t)c->max_run_s*1000) mission_abort(m,in.ms,"run_timeout");
        else if (in.distance_mm>=m->finish_target_mm) enter(m,CAR_FINISHED,in.ms);
        return;
    }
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
    if (!m->continuous_line && lap->phase==LAP_CLEAR && !in.track && !m->gap_rejected && (approach || in.map_bridge ||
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
            bool final=record_lap(m,c,in.ms,lap->lap_origin_mm+period);
            if (final && !c->mode && m->continuous_line && c->finish_extra_cm>0) {
                if (!in.encoders_ok) {mission_abort(m,in.ms,"competition_encoder"); return;}
                m->finish_target_mm=in.distance_mm+10.0f*c->finish_extra_cm;
                return;
            }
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

// Capture the incoming tangent once. No stored steering bias on white.
// Use wheel increments during IMU gaps, without snapping to a new yaw origin.
static void white_heading(mission_t *m,const car_config_t *c,mission_input_t in)
{
    bool valid=c->imu_gain_pct && in.imu_ok && isfinite(in.yaw_deg) && isfinite(in.yaw_dps);
    float dt=bound(.001f*(in.ms-m->last_ms),.002f,.025f);
    float step=valid && m->white.imu ? in.yaw_deg-m->white.yaw :
        .36965f*(in.wheel_delta_mm-m->white.delta);
    m->white.imu=valid;
    m->white.delta=in.wheel_delta_mm;
    m->white.yaw=in.yaw_deg;
    m->white.error=bound(m->white.error+bound(step,-300*dt,300*dt),-28,28);
    float rate=valid ? in.yaw_dps : step/dt;
    m->white.rate+=dt/(.024f+dt)*(bound(rate,-150,150)-m->white.rate);
    // Approximate accumulated lateral drift in degrees * metres.
    if (!m->white.returned) {
        float ds=bound(in.distance_mm-m->white.first_mm,0,35);
        m->white.first_mm=in.distance_mm;
        m->white.bias=bound(m->white.bias+.001f*ds*m->white.error,-1.8f,1.8f);
    }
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
    float lost_mm=in.distance_mm-m->lost_from_mm;
    // A brief dropout is recoverable. Keep the known white-strip ceiling;
    // for an unexpected loss let the slow search finish before giving up.
    if(c->mode && m->seen_line && !bridge && (lost_mm>limit_mm || elapsed>limit_ms)) {
        m->recovering_line=true;
        // Only a confirmed edge sweep with continuing IMU and encoder
        // evidence can use a second recovery margin. The loss origin is
        // never renewed. Ordinary losses retain the original hard bounds.
        limit_mm+=CENTER_RECOVER_MM;
        if (in.turn_search && in.encoders_ok && in.imu_ok && elapsed<=400 &&
            c->loss_limit_mm>=130 && !m->white.active && !m->rejoining)
            limit_mm=fmaxf(limit_mm,fminf(300,c->gate_max_mm));
        limit_ms+=CENTER_RECOVER_MS;
    }
    if (lost_mm > limit_mm || elapsed > limit_ms) {
        mission_abort(m, in.ms, m->seen_line ? "line_lost" : "start_line_missing");
        return 0.0f;
    }
    m->filtered_derivative = 0.0f;
    m->last_ms = in.ms;
    float steer = bound(m->lost_steering, -0.38f, 0.38f);
    if (m->white.active && m->white.straight && !m->white.returned) {
        // At high speed compensate the yaw still in flight during servo lag.
        if (m->white.remembered)
            m->steering=bound(-.051f*m->white.error-.0046f*m->white.rate-.078f*m->white.bias,-.30f,.30f);
        else m->steering=bound(-.061f*m->white.error-.0035f*m->white.rate-.055f*m->white.bias,-.30f,.30f);
    } else if (m->white.active && m->white.returned) {
        // Short second loss after an edge hit. Search toward the last
        // observed line, never authorize a second full-width white gap.
        float aim=bound(.46f*m->white.last_line-.0028f*m->white.rate,-.43f,.43f);
        m->steering=m->white.last_steer+bound(aim-m->white.last_steer,-.055f,.055f);
    } else if (in.map_bridge) {
        m->steering=in.gap_steer;
    } else if (bridge || !m->seen_line) {
        float heading_error = bridge ? (in.wheel_delta_mm - m->bridge_wheel_delta_mm) * 0.012f : 0;
        m->steering = bound(0.24f * steer - heading_error, -0.23f, 0.23f);
    } else {
        float recovery = bound(((float)elapsed - 90.0f) / 200.0f, 0.0f, 1.0f);
        float bias = fabsf(m->error) > 0.16f ? copysignf(0.38f, m->error) : steer;
        m->steering = steer + recovery * (bias - steer);
    }
    if (m->white.active) m->white.last_steer=m->steering;
    if (c->mode && bridge && m->seen_line) return cruise;
    return fminf(cruise, c->crawl_mm_s);
}

static float tracking_speed(mission_t *m, const car_config_t *c, mission_input_t in, bool wide)
{
    float cruise = c->mode ? c->target_mm_s : c->race_mm_s;
    // Keep just the observations for target/white recognition. Never run
    // the mission PID, wide-stuck timer or distance loss abort in race mode.
    if (in.race_lane && c->mode && in.cruise_duty) {
        m->on_wide_mark=wide;
        if (!in.track && !m->line_lost) {
            m->lost_from_mm=in.distance_mm;
            m->lost_from_ms=in.ms;
        }
        m->line_lost=!in.track;
        if (in.track && !wide) {
            m->last_measurement=line_position(in.track,m->last_measurement);
            m->seen_line=true;
        }
        m->last_ms=in.ms;
        return cruise;
    }
    if (wide) {
        if (!m->on_wide_mark) {
            m->wide_start_mm = in.distance_mm;
            m->wide_start_ms = in.ms;
            m->on_wide_mark = true;
        }
        float width_limit = c->bar_max_mm + 50.0f;
        float pace = c->mode ? fminf(c->crawl_mm_s,.5f*cruise) : c->crawl_mm_s;
        uint32_t time_limit = (uint32_t)(1000.0f * width_limit / pace) + 250U;
        float width=in.distance_mm-m->wide_start_mm;
        uint32_t age=in.ms-m->wide_start_ms;
        if (c->mode && (width>width_limit || age>time_limit)) {
            // An oblique stripe can be wide for longer than a legal marker.
            // Suppress reclassification while looking for its trailing edge.
            m->recovering_line=true;
            reset_patch(&m->patch,in.distance_mm+c->patch_rearm_mm);
            width_limit+=c->loss_limit_mm;
            time_limit+=c->loss_limit_ms+CENTER_RECOVER_MS;
        }
        if (width > width_limit || age > time_limit) {
            mission_abort(m, in.ms, "wide_stuck");
            return 0.0f;
        }
        m->line_lost = false;
        m->filtered_derivative = 0.0f;
        float heading_error = (in.wheel_delta_mm - m->bridge_wheel_delta_mm) * 0.012f;
        m->steering = bound(-heading_error, -0.23f, 0.23f);
        m->last_ms = in.ms;
        return c->mode ? (in.map_fast_target ? cruise : .5f*cruise) :
                       fminf(cruise, c->crawl_mm_s);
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
    if (c->mode && (m->patch.bars || m->patch.on_bar) && !in.map_fast_target)
        return fminf(target,.5f*cruise);
    if ((m->patch.bars || m->lap.phase != LAP_CLEAR) &&
        !(in.map_fast_target && m->lap.phase == LAP_CLEAR)) {
        target = fminf(target, c->crawl_mm_s);
    }
    return target;
}

// This state machine owns only the movable IR head. Never transmit
// during servo travel. Keep accepting the preceding ACK while slewing.
static void pan_sequence(mission_t *m,const car_config_t *c,mission_input_t in,mission_output_t *out)
{
    uint32_t elapsed=in.ms-m->phase_ms;
    uint32_t wait=(uint32_t)bound(c->ir_repeat_ms,180,600);
    if (m->ir_acked || (m->phase==CAR_IR_HOLD && elapsed>=wait && m->pan_frames>=3)) {
        bool last=m->lap_count+1>=m->target_laps && (m->seen_targets&3)==3;
        m->prepan_side=(m->prepan && !m->prepan_deferred && !last) ?
            -m->target_side : 0;
        m->pan_in_place_ms=0;
        m->ir_active=false;
        out->pan_us=pan_attempt_us(c,m->prepan_side,0);
        enter(m,CAR_FOLLOW,in.ms);
        return;
    }
    out->brake=true;
    out->speed_mm_s=0;
    if (m->phase==CAR_IR_HOLD && elapsed>=wait) {
        m->pan_in_place_ms=0;
        enter(m,CAR_AIM,in.ms);
        elapsed=0;
    }
    unsigned index=m->pan_frames-(m->phase==CAR_IR_HOLD && m->pan_frames ? 1U : 0U);
    out->pan_us=pan_attempt_us(c,m->target_side,index);
    if (m->phase!=CAR_AIM) return;
    if (!in.wheels_still && elapsed>1100U+(uint32_t)c->aim_settle_ms) {
        mission_abort(m,in.ms,"stop_unsettled");
        return;
    }
    if (in.pan_command_us!=out->pan_us || !in.wheels_still) m->pan_in_place_ms=0;
    else if (!m->pan_in_place_ms) m->pan_in_place_ms=in.ms;
    else if (in.ms-m->pan_in_place_ms>=3U*CAR_SERVO_PERIOD_US/1000U &&
             (index || m->prealigned || elapsed>=(uint32_t)c->aim_settle_ms)) {
        m->ir_active=true;
        enter(m,CAR_IR_HOLD,in.ms);
    }
}

// Right-positive body yaw. Offset the emitter in the opposite direction,
// predicting one PWM period. The pulse monitor has no shaft-angle feedback.
static int stabilized_pan(const car_config_t *c,int side,mission_input_t in)
{
    if(!in.axis_valid || !in.imu_ok || !isfinite(in.aim_axis) ||
       !isfinite(in.yaw_deg) || !isfinite(in.yaw_dps)) return pan_goal_us(c,side);
    float error=in.yaw_deg-in.aim_axis;
    float lead=bound(in.yaw_dps*.020f,-3.f,3.f);
    float trim=bound(error+lead,-10.f,10.f);
    int deg=side<0 ? c->pan_left_deg : c->pan_right_deg;
    float corrected=bound(deg-side*trim,0,135);
    int span=(side<0?c->pan_left_us:c->pan_right_us)-c->pan_center_us;
    return (int)bound(c->pan_center_us+lroundf(span*corrected/45.f),500,2500);
}

static void aim_step(mission_t *m, const car_config_t *c, mission_input_t in, mission_output_t *out)
{
    if (m->ir_repeat && (m->phase==CAR_AIM || m->phase==CAR_IR_HOLD)) {
        pan_sequence(m,c,in,out);
        return;
    }
    if (m->prepan_side) out->pan_us=pan_attempt_us(c,m->prepan_side,m->ir_repeat?0:1);
    if (m->phase==CAR_AIM) m->ir_active=true;
    if (m->phase == CAR_AIM || m->phase == CAR_IR_HOLD) {
        out->pan_us = in.exit_shot ? stabilized_pan(c,m->target_side,in) : pan_goal_us(c,m->target_side);
        if (!in.map_fast_target)
            out->speed_mm_s = fminf(out->speed_mm_s, .5f*c->target_mm_s);
        if (m->pause_at_patch) {
            out->brake=true;
            out->speed_mm_s=0;
            if (m->phase==CAR_AIM && !in.wheels_still && in.ms-m->phase_ms>1100U+(uint32_t)c->aim_settle_ms) {
                mission_abort(m,in.ms,"stop_unsettled"); return;
            }
        }
    }
    uint32_t elapsed = in.ms - m->phase_ms;
    // When a slow slew is selected the configured timer alone can expire
    // before the pulse gets to its destination. Allow two PWM periods after.
    bool pan_ready = in.pan_command_us == out->pan_us;
    // Preview moves the emitter only. Do not change the driving state,
    // mark a target as seen, or submit IR before the confirmed distance.
    if(in.exit_shot && m->phase==CAR_FOLLOW){
        if(in.exit_preview_side) out->pan_us=stabilized_pan(c,in.exit_preview_side,in);
        else m->fast_side=0;
    }
    int fast=0;
    if(in.exit_shot && !m->pause_at_patch){
        if(m->phase==CAR_FOLLOW) fast=in.exit_preview_side;
        if(m->phase==CAR_AIM && (elapsed ? m->fast_side!=0 : in.cruise_duty>=EXIT_PREVIEW_DUTY))
            fast=m->target_side;
    }
    if(fast){
        if(m->fast_side!=fast || in.ms-m->fast_track_ms>20){
            m->fast_start_ms=in.ms;
            m->pan_in_place_ms=0;
            m->fast_side=fast;
            m->aim_last_us=out->pan_us;
        }
        m->fast_track_ms=in.ms;
        pan_ready=abs(in.pan_command_us-m->aim_last_us)<=3;
        m->aim_last_us=out->pan_us;
        if(m->phase==CAR_AIM && !elapsed){
            // Reference the previous 5,000 us/s ramp plus two PWM frames.
            // Convert 40 mm to time from filtered encoder speed once per shot.
            float speed=bound(in.exit_speed_mm_s,650,1800);
            unsigned nominal=(unsigned)ceilf(abs(pan_goal_us(c,fast)-c->pan_center_us)
                                              *1000.f/pan_rate(c,true));
            unsigned credit=(unsigned)lroundf(40000.f/speed)+in.exit_lag_ms;
            unsigned original=nominal+2U*CAR_SERVO_PERIOD_US/1000U;
            m->aim_slew_ms=original>credit?original-credit:0;
            m->aim_release_mm=0;
            if(in.cruise_duty>=EXIT_PREVIEW_DUTY && in.cruise_duty<90 &&
               in.encoders_ok && isfinite(in.exit_speed_mm_s) && in.exit_speed_mm_s>0){
                // Keep each bend's configured geometric gate. Convert the
                // post-gate dwell at 100% to encoder travel, once per bend.
                // Bound the extrapolation across slip and transient corrections.
                float local=in.exit_speed_mm_s;
                float ref=bound(local*100.f/in.cruise_duty,850.f,1200.f);
                float advance=(ref*original-local*in.exit_lag_ms)*.001f-40.f;
                m->aim_release_mm=in.distance_mm+fmaxf(0,advance);
                m->aim_slew_ms=0;
            }
        }
    } else if(in.exit_shot && m->phase==CAR_AIM){
        // Track the preceding requested pulse as the goal is moving. Never
        // reset dwell just because a new 5 ms correction arrived.
        if(!elapsed){
            m->aim_slew_ms=(unsigned)ceilf(abs(pan_goal_us(c,m->target_side)-in.pan_command_us)
                                           *1000.f/pan_rate(c,true));
            pan_ready=false;
        } else {
            pan_ready=abs(in.pan_command_us-m->aim_last_us)<=3;
        }
        m->aim_last_us=out->pan_us;
    }
    if (!pan_ready) m->pan_in_place_ms=0;
    else if (!m->pan_in_place_ms) m->pan_in_place_ms=in.ms;
    bool at_position = pan_ready && in.ms-m->pan_in_place_ms>=2U*CAR_SERVO_PERIOD_US/1000U;
    switch (m->phase) {
        case CAR_AIM:
            if(fast){
                // Require two actual command periods, including preview time.
                if(in.distance_mm<m->aim_release_mm || elapsed<m->aim_slew_ms || in.ms-m->fast_start_ms<2U*CAR_SERVO_PERIOD_US/1000U) break;
            } else if(in.exit_shot && elapsed<m->aim_slew_ms+2U*CAR_SERVO_PERIOD_US/1000U) break;
            if (at_position && (!m->pause_at_patch ||
                    (in.wheels_still && (m->prealigned || elapsed >= (uint32_t)c->aim_settle_ms)))) {
                enter(m, CAR_IR_HOLD, in.ms);
            }
            break;
        case CAR_IR_HOLD:
            if (elapsed >= IR_HOLD_MS) {
                // Issue the next goal directly. Keep the previous frame address
                // only through the return to neutral, never past it.
                bool last=m->lap_count+1>=m->target_laps && (m->seen_targets&3)==3;
                m->prepan_side=(m->prepan && !m->prepan_deferred && !last) ?
                    -m->target_side : 0;
                m->pan_in_place_ms=0;
                if (m->prepan_side) out->pan_us=pan_goal_us(c,m->prepan_side);
                else if (m->prepan_deferred) out->pan_us=c->pan_center_us;
                enter(m, CAR_RECENTER, in.ms);
            }
            break;
        case CAR_RECENTER:
            if (m->prepan_deferred && !m->prepan_side) out->pan_us=c->pan_center_us;
            if ((m->prepan_deferred && !m->prepan_side && in.pan_command_us==c->pan_center_us) ||
                pan_ready || (m->prepan_side &&
                (in.pan_command_us-c->pan_center_us)*(pan_goal_us(c,m->target_side)-c->pan_center_us)<=0))
                m->ir_active=false;
            if ((m->prepan_side && !m->ir_active) ||
                (at_position && (!m->pause_at_patch || elapsed >= (uint32_t)c->pan_return_ms))) {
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

// Distance-controlled three-part manoeuvres. All lengths are measured
// after settling, using the outside rear encoder for that steering lock.
static float quarter_mm(const car_config_t *c, bool right_wheel)
{
    float ticks=right_wheel ? c->right_ticks_rev : c->left_ticks_rev;
    return 250.f*ticks/(right_wheel ? c->right_ticks_per_m : c->left_ticks_per_m);
}

static void arc_begin(mission_t *m, arc_leg_t leg, mission_input_t in)
{
    arc_motion_t *a=&m->arc;
    uint32_t start=a->presteer_ms ? a->presteer_ms : in.ms;
    float from=a->presteer_ms ? a->presteer_from : a->last_steer;
    *a=(arc_motion_t){.leg=leg,.origin={in.pivot_left_mm,in.pivot_right_mm},
        .start_yaw=in.yaw_deg,.steer_ms=start,.sample_ms=in.ms,.progress_ms=in.ms,
        .from_steer=from,.last_steer=a->last_steer};
}

// Run the servo ramp during braking. Keep the next encoder origin at rest.
static float arc_steer(arc_motion_t *a,int slew_ms,uint32_t now,float goal)
{
    if(!a->presteer_ms) {
        a->presteer_ms=now;
        a->presteer_from=a->last_steer;
    }
    float span=goal-a->presteer_from;
    float duration=fabsf(span)*slew_ms;
    float u=duration>0 ? fminf(1,(now-a->presteer_ms)/duration) : 1;
    return a->last_steer=a->presteer_from+span*u;
}

// A tilted stripe may cover only the center of the array on the way out.
static bool pair_bar_mask(unsigned mask,const car_config_t *c)
{
    unsigned dark=__builtin_popcount(mask);
    return dark>=4 && dark>(unsigned)c->track_width_channels &&
           (dark>=5 || (mask & (mask>>1) & (mask>>2)));
}

// Only sample the third leg while actually reversing. A tilted bar can
// cover one side or have holes (observed 0xf9 -> 0x03 -> 0x00).
static bool pair_bar_exit(arc_motion_t *a,const car_config_t *c,mission_input_t in,float ds)
{
    if(ds<2) return false;
    size_t n=in.return_samples ? in.return_count : 1;
    for(size_t k=0;k<n;k++) {
        unsigned mask=in.return_samples ? in.return_samples[k] : in.track;
        unsigned dark=__builtin_popcount(mask);
        if(pair_bar_mask(mask,c)) {
            if(!a->bar_hits)a->bar_start_mm=ds;
            if(a->bar_hits<2)++a->bar_hits;
            if(dark>a->bar_peak)a->bar_peak=dark;
            a->bar_clear=0;
        } else if(a->bar_hits<2) {
            a->bar_hits=a->bar_peak=0;
        } else if(dark<=3 && dark*2<=a->bar_peak) {
            if(a->bar_clear<2)++a->bar_clear;
            if(a->bar_clear>=2 && ds-a->bar_start_mm>=2) return true;
        } else a->bar_clear=0;
    }
    return false;
}

static void arc_home(mission_t *m,mission_input_t in)
{
    m->last_ms=in.ms;
    m->filtered_derivative=m->steering=m->error=m->last_measurement=0;
    m->line_lost=m->on_wide_mark=m->has_stable_center=m->center_visible=false;
    m->turn_error=0;
    m->return_drift=m->pose_x;
    m->rejoining=true;
    m->recovering_line=false;
    m->rejoin_mm=in.distance_mm+fmaxf(0,m->return_drift);
    m->patch.allow_from_mm+=fmaxf(0,m->return_drift);
    m->rejoin_heading_delta=in.yaw_deg-m->entry_deg;
    m->pose_mm=in.distance_mm+fmaxf(0,m->return_drift);
    m->rejoin_line=0;
    m->rejoin_ms=in.ms;
    m->on_line_ms=0;
    m->bridge_wheel_delta_mm=in.wheel_delta_mm;
    enter(m,CAR_FOLLOW,in.ms);
}

// A wheel pulse or yaw disturbance restarts the quiet interval.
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
    uint32_t rest=m->target_side>0 ? c->pair_rest_ms : c->arc_rest_ms;
    if (a->settled_ms && in.ms-a->settled_ms>=rest) return true;
    // The timeout covers failure to settle, not the requested dwell time.
    if (c->arc_wait_ms && in.ms-a->stop_ms>(uint32_t)c->arc_wait_ms+rest)
        mission_abort(m,in.ms,"stop_unsettled");
    return false;
}

static mission_output_t pivot_step(mission_t *m,const car_config_t *c,mission_input_t in)
{
    arc_motion_t *a=&m->arc;
    mission_output_t o={.pan_us=c->pan_center_us,.brake=true,.steering=a->last_steer};
    bool pair=m->target_side>0;
    if (!in.imu_ok || !isfinite(in.yaw_deg) || !isfinite(in.yaw_dps)) {
        mission_abort(m,in.ms,"imu_lost");return o;
    }
    if (!in.encoders_ok || !isfinite(in.pivot_left_mm) || !isfinite(in.pivot_right_mm) ||
        !isfinite(in.pivot_drift_mm)) {
        mission_abort(m,in.ms,"competition_encoder");return o;
    }
    float mid=(.5f*(m->pose_yaw+in.yaw_deg)-m->entry_deg)*.017453293f;
    m->pose_x+=(in.pivot_drift_mm-m->pose_mm)*cosf(mid);
    m->pose_y+=(in.pivot_drift_mm-m->pose_mm)*sinf(mid);
    m->pose_mm=in.pivot_drift_mm;m->pose_yaw=in.yaw_deg;
    int side=m->target_side;
    int slew=pair ? c->pair_steer_ms : c->arc_steer_ms;
    if (m->phase==CAR_BRAKE) {
        o.steering=arc_steer(a,slew,in.ms,side);
        if(o.steering*side>0)m->ir_active=true;
        if (!arc_settled(m,c,in)) return o;
        arc_begin(m,ARC_OUT,in);
        enter(m,CAR_AIM,in.ms);
        return o;
    }
    if (m->phase==CAR_IR_HOLD) {
        o.steering=arc_steer(a,slew,in.ms,side);
        uint32_t hold=pair ? c->pair_hold_ms : c->arc_hold_ms;
        if (arc_settled(m,c,in) && in.ms-m->phase_ms>=hold) {
            arc_begin(m,ARC_RETURN,in);
            enter(m,CAR_RECENTER,in.ms);
        }
        return o;
    }
    bool first=a->leg==ARC_OUT,back=a->leg==ARC_REVERSE,returning=a->leg==ARC_RETURN;
    // The physical outer wheel follows the steering lock, even in reverse.
    int drive=first ? 1 : -1;
    int steer=a->leg==ARC_CENTER ? 0 : (back ? -side : side);
    if (a->paused) {
        if (!arc_settled(m,c,in) || in.ms-a->settled_ms<250U) return o;
        a->paused=false; a->moving=false;
        a->steer_ms=a->progress_ms=in.ms; a->power=0;
        a->from_steer=a->last_steer;
        a->settled_ms=a->stop_ms=0;
    }
    if (!a->moving) {
        float diff=steer-a->from_steer;
        float duration=fabsf(diff)*slew;
        float fraction=duration>0 ? fminf(1,(in.ms-a->steer_ms)/duration) : 1;
        o.steering=a->last_steer=a->from_steer+diff*fraction;
        if (first && fraction>0) m->ir_active=true;
        bool settled=arc_settled(m,c,in);
        if (!settled || in.ms-a->steer_ms<duration+(diff!=0?20.f:0.f)) return o;
        if (!steer) {
            arc_home(m,in);return o;
        }
        a->moving=true;
        a->progress_ms=a->sample_ms=in.ms;
        a->settled_ms=a->stop_ms=0;
    }
    float l=drive*(in.pivot_left_mm-a->origin[0]), r=drive*(in.pivot_right_mm-a->origin[1]);
    float ds=steer>0?l:r; // left wheel on a right turn, right wheel on a left turn
    float angle=drive*steer*(in.yaw_deg-a->start_yaw);
    float quarters=first ? (pair?Q_VALUE(c,pair_forward_q):Q_VALUE(c,cross_forward_q)) :
                   back ? (pair?Q_VALUE(c,pair_reverse_q):Q_VALUE(c,cross_reverse_q)) :
                          (pair?Q_VALUE(c,pair_search_q):Q_VALUE(c,cross_search_q));
    float length=quarters*quarter_mm(c,steer<0);
    float rem=length-ds;
    float dt=fminf(.025f,(in.ms-a->sample_ms)*.001f);
    if(dt>0)a->speed+=((ds-a->last_mm)-dt*a->speed)/(.008f+dt);
    a->last_mm=ds;a->sample_ms=in.ms;
    a->peak[0]=fmaxf(a->peak[0],l);a->peak[1]=fmaxf(a->peak[1],r);
    if (l<a->peak[0]-2 || r<a->peak[1]-2) {
        mission_abort(m,in.ms,"pivot_wheel_reverse");return o;
    }
    if (angle < -4) {
        mission_abort(m,in.ms,"pivot_yaw_reverse");return o;
    }
    if (fmaxf(l,r)>18 && fminf(l,r)<1) {
        mission_abort(m,in.ms,"pivot_stall");return o;
    }
    if (fabsf(in.pivot_drift_mm-.5f*(in.pivot_left_mm+in.pivot_right_mm))>1) {
        mission_abort(m,in.ms,"competition_encoder");return o;
    }
    // The commanded stroke is complete at zero remaining travel. Never
    // command more reverse to compensate for braking coast. A large run-on
    // still indicates loss of control, not a rounding error.
    if (rem < -fmaxf(10,c->brake_coast_mm)) {
        mission_abort(m,in.ms,"pivot_limit");return o;
    }
    float dl=l-a->checkpoint[0],dr=r-a->checkpoint[1];
    if(dl+dr>=50) {
        // Short lock changes can produce almost zero yaw while both
        // encoders advance. Use wheel travel for progress on every leg.
        if (fminf(dl,dr)<1) {
            mission_abort(m,in.ms,"pivot_stall");return o;
        }
        a->checkpoint[0]=l;a->checkpoint[1]=r;
    }
    if (ds>a->progress+1) {a->progress=ds;a->progress_ms=in.ms;}
    // The cross turns more sharply to the left. Measure the first arc instead of
    // assuming equal left/right curvature. The reverse assist consumes only the
    // remaining angle, up to its own encoder allowance. B keeps its chosen stroke.
    float yaw=side*(in.yaw_deg-m->entry_deg);
    bool assist=back && !pair;
    float missing=returning ? yaw : 45.f-yaw;
    float closing=(returning ? -side : side)*in.yaw_dps;
    float speed=fmaxf(0,a->speed);
    if(returning && pair && !a->stopping && pair_bar_exit(a,c,in,ds))a->crossed_bar=true;
    // Even a clean bar exit is only useful very near the original heading.
    // Use measured angular velocity to anticipate coast, independently per leg.
    float coast=bound(.055f*closing,0,3);
    bool at_yaw=(returning || assist) && missing<=fmaxf(coast,
                       returning && a->crossed_bar ? 2.f : .75f);
    float lead=fminf(6,.055f*speed);
    if(returning || assist) lead=fmaxf(lead,fminf(8,1.5f+.095f*speed));
    if (rem<=lead || at_yaw)a->stopping=true;
    if(a->stopping) {
        a->power=0;
        if(first || returning) {
            bool skip=first && !pair && (Q_VALUE(c,cross_reverse_q)==0 || yaw>=44.25f);
            o.steering=arc_steer(a,slew,in.ms,returning ? 0 : skip ? side : -side);
        }
        if (!arc_settled(m,c,in))return o;
        if(returning) {
            arc_begin(m,ARC_CENTER,in);
        } else if (!assist && rem>9) {
            mission_abort(m,in.ms,"pivot_limit");
        } else if (first && (pair || (Q_VALUE(c,cross_reverse_q)>0 && yaw<44.25f))) {
            arc_begin(m,ARC_REVERSE,in);
        } else {
            a->presteer_ms=0;
            enter(m,CAR_IR_HOLD,in.ms);
        }
        return o;
    }
    if (in.ms-a->progress_ms>1150) {mission_abort(m,in.ms,"pivot_no_progress");return o;}
    if(rem>6 && rem<=((returning || assist)?.12f:.095f)*speed) {
        a->approaching=true;
        a->power=0;
        return o;
    }
    if (in.cruise_duty) {
        a->power=fminf(in.cruise_duty,a->power+1300*dt);
    } else {
        float pace=fminf(returning?100:145,c->crawl_mm_s);
        pace=fminf(pace,48+2.4f*fmaxf(0,rem));
        float ceiling=in.cruise_duty ? in.cruise_duty : c->max_duty_pct;
        float demand=c->breakaway_pct+.001f*(c->wheel_ff*pace+c->wheel_kp*(pace-a->speed));
        a->power=bound(a->power+85*dt,0,bound(demand,0,ceiling));
    }
    if(a->approaching)
        a->power=fminf(a->power,c->breakaway_pct+3+.32f*rem);
    if ((returning || assist) && missing<9.f)
        a->power=fminf(a->power,c->breakaway_pct+4+2.5f*fmaxf(0,missing));
    // Maximum existing differential, with both wheels rolling in the same direction.
    float outer=a->power,inner=outer-.65f*fmaxf(0,outer-.65f*c->breakaway_pct);
    o.turn_left_pct=drive*(steer<0 ? inner : outer);
    o.turn_right_pct=drive*(steer>0 ? inner : outer);
    o.brake=outer<=0;
    return o;
}

// Confirm the line again under slow forward motion before releasing cruise.
static bool rejoin_step(mission_t *m,const car_config_t *c,mission_input_t in,mission_output_t *o)
{
    float dx=in.distance_mm-m->rejoin_mm;
    float err=m->entry_deg-in.yaw_deg;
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
    if ((m->target_side>0 && m->b_verified) || (m->target_side<0 && m->arc.leg==ARC_CENTER)) {
        // The same white patch and trailing bar are still under the nose.
        // Do not feed either back to the marker or lap detector.
        float limit=m->target_side>0 ? fmaxf(c->gate_max_mm,c->pair_gap_mm)+c->bar_max_mm+CENTER_RECOVER_MM :
                     fminf(c->gate_max_mm+CENTER_RECOVER_MM,445.f+fmaxf(0,-m->return_drift));
        // Use the recorded entry yaw, never re-zero on the return. A residual
        // angle at the wheel limit is allowed to shrink, not to grow further.
        float departure=bound(fabsf(m->rejoin_heading_delta)+2,18,35);
        float time_limit=1000.f*limit/60.f+800.f;
        uint32_t elapsed=in.ms-m->rejoin_ms;
        bool past=dx>limit || elapsed>time_limit || fabsf(err)>departure;
        bool usable=single && !pair_bar_mask(in.track,c) && !(in.track&0x81);
        // A normal two-sensor line one channel off center (0x0c or 0x30)
        // belongs to the line follower. Do not demand exact centering by the
        // heading controller, especially when the track is already curving.
        bool aligned=center && fabsf(err)<=6;
        bool near_end=dx>=limit-CENTER_RECOVER_MM || elapsed>=time_limit;
        bool shoulder=fabsf(pos)<=.44f && fabsf(err)<=(near_end ? 12.f : 6.f);
        bool candidate=usable && dx>=3 && (aligned || shoulder ||
            (past && fabsf(err)<=12 && fabsf(pos)<=.72f));
        m->recovering_line=past;
        if(!candidate) m->on_line_ms=0;
        else if(!m->on_line_ms) m->on_line_ms=in.ms;
        // Give fresh optical evidence priority over the soft travel boundary.
        bool acquired=candidate && in.ms-m->on_line_ms>=(aligned ? CENTER_STABLE_MS : 60U);
        // A fresh narrow stripe may arrive on the very tick the search expires.
        // Finish its debounce before deciding it is lost.
        if (fabsf(err)>fminf(40,departure+10) ||
            (!candidate && (dx>limit+c->loss_limit_mm ||
                            elapsed>time_limit+c->loss_limit_ms+CENTER_RECOVER_MS))) {
            o->brake=true; mission_abort(m,in.ms,"pivot_offline");return true;
        }
        float ds=in.distance_mm-m->pose_mm;
        m->pose_y+=ds*sinf((.5f*(m->pose_yaw+in.yaw_deg)-m->entry_deg)*.017453293f);
        m->pose_mm=in.distance_mm; m->pose_yaw=in.yaw_deg;
        if (acquired) {
            m->rejoining=m->ir_active=m->line_lost=m->pending_gap=m->crossing_gap=false;
            m->recovering_line=false;
            m->seen_line=true;
            m->on_wide_mark=false;
            m->last_measurement=m->error=pos;
            m->turn_error=m->filtered_derivative=m->steering=0;
            m->last_ms=in.ms;
            m->bridge_wheel_delta_mm=in.wheel_delta_mm;
            reset_patch(&m->patch,in.distance_mm+c->patch_rearm_mm);
            return false;
        }
        // Estimate lateral displacement from wheel travel. Ignore stripe
        // fragments and edge bits. Blend back to optics only on a narrow line.
        float aim=bound(-.22f*m->pose_y,-14,14);
        if(usable)aim=bound(17*pos,-12,12);
        o->steering=bound(.066f*(err+aim)-.003f*in.yaw_dps,-.72f,.72f);
        o->speed_mm_s=past ? fminf(c->crawl_mm_s,c->target_mm_s) : c->target_mm_s;
        return true;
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

static mission_output_t body_start(mission_t *m,const car_config_t *c,mission_input_t in)
{
    if(m->phase!=CAR_APPROACH)m->entry_deg=in.yaw_deg;
    m->bridge_wheel_delta_mm=in.wheel_delta_mm;
    m->arc=(arc_motion_t){0};
    m->pose_x=m->pose_y=m->pose_mm=0;
    m->pose_yaw=in.yaw_deg;
    arc_begin(m,ARC_OUT,in);
    enter(m,CAR_BRAKE,in.ms);
    if (!in.imu_ok) return (mission_output_t){.brake=true,.pan_us=c->pan_center_us};
    return pivot_step(m,c,in);
}

static mission_output_t cross_approach(mission_t *m,const car_config_t *c,mission_input_t in)
{
    if(!in.encoders_ok || !isfinite(in.distance_mm)) {
        mission_abort(m,in.ms,"competition_encoder");
        return (mission_output_t){.brake=true,.pan_us=c->pan_center_us};
    }
    float remaining=m->approach_end_mm-in.distance_mm;
    if (remaining<=0) return body_start(m,c,in);
    float speed=tracking_speed(m,c,in,mission_track_wide(in.track,c));
    return (mission_output_t){.speed_mm_s=fminf(speed,fminf(c->crawl_mm_s,65+2*remaining)),
        .steering=bound(m->steering,-.24f,.24f),.pan_us=c->pan_center_us,.brake=m->phase==CAR_FAULT};
}

static mission_output_t mission_step(mission_t *m, const car_config_t *c, mission_input_t in)
{
    mission_output_t out = {.pan_us = c->pan_center_us};
    if (m->phase == CAR_FINISHED || m->phase == CAR_PARTIAL || m->phase == CAR_FAULT) {
        return out;
    }
    uint32_t lap_start = c->mode && m->lap_count ? m->lap_ms[m->lap_count-1] : 0;
    if (!in.race_lane && in.ms-lap_start >= (uint32_t)c->max_run_s * 1000U) {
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
            m->arc.settled_ms=0; out.steering=m->arc.last_steer; out.brake=true; return out;
        }
    }
    m->recovering_line=false;
    if (m->fixed_ir && m->phase==CAR_APPROACH) return cross_approach(m,c,in);
    if (mission_pivoting(m)) return pivot_step(m,c,in);
    if (m->rejoining && rejoin_step(m,c,in,&out)) return out;
    bool wide = mission_track_wide(in.track, c);
    // Estimate the straight tangent while the optics still corroborate it.
    // Never accumulate a reference on a bend, a stripe, or stale IMU data.
    if (!in.ai_patches && in.track && in.straight_entry && !in.opposite && !wide && (in.track&0x3c) && !(in.track&0x81) &&
        __builtin_popcount((unsigned)in.track)<=4 && c->imu_gain_pct && in.imu_ok &&
        in.encoders_ok && isfinite(in.yaw_deg) && fabsf(in.yaw_dps)<32 && fabsf(m->steering)<.36f) {
        // Smoothed optical displacement is independent of gyro yaw.
        // Do not mistake a parallel but offset entry for a centred one.
        float lateral=bound(line_position(in.track,0),-.43f,.43f);
        float ds=in.distance_mm-m->approach_heading.mm;
        if (!m->approach_heading.valid || in.ms-m->approach_heading.ms>35 ||
            !(ds>=0 && ds<38) || fabsf(in.yaw_deg-m->approach_heading.yaw)>4) {
            m->approach_heading.span=0;
            m->approach_heading.lateral=0;
            m->approach_heading.yaw=in.yaw_deg;
        } else {
            m->approach_heading.span+=ds;
            m->approach_heading.lateral+=ds/(45.f+ds)*(lateral-m->approach_heading.lateral);
            m->approach_heading.yaw+=ds/(85.f+ds)*(in.yaw_deg-m->approach_heading.yaw);
        }
        m->approach_heading.mm=in.distance_mm;
        m->approach_heading.ms=in.ms;
        m->approach_heading.valid=true;
    } else if (!in.straight_entry || wide || in.ms-m->approach_heading.ms>35) {
        m->approach_heading.valid=false;
    }
    if (m->white.active) {
        if (wide || m->phase!=CAR_FOLLOW || m->patch.on_bar || m->patch.bars ||
            (m->white.returned && (in.distance_mm-m->white.first_mm>340 ||
                                    in.ms-m->white.first_ms>850))) {
            m->white.active=false;
        } else {
            white_heading(m,c,in);
            if (m->white.returned) in.map_bridge=false;
        }
    }
    bool was_centered = m->has_stable_center &&
                        in.ms - m->stable_center_ms <= CENTER_LOOKBACK_MS &&
                        in.distance_mm - m->stable_center_mm <= CENTER_LOOKBACK_MM;
    bool centered = update_center(m, in, wide);
    if (in.track && !wide && !m->crossing_gap && !m->on_wide_mark && !m->patch.bars && !m->patch.on_bar && m->lap.phase == LAP_CLEAR) {
        m->bridge_wheel_delta_mm = in.wheel_delta_mm;
    }
    bool extension=c->mode && m->finish_target_mm>0;
    if (!extension && lap_update(m,c,in,wide,was_centered,centered)) {
        if (c->mode && c->finish_extra_cm>0) {
            // White-line timing refers to the leading edge, even though
            // the lap was confirmed later. Credit the travel since then.
            float origin=m->finish_mm>=0 && m->lap.lap_origin_mm==m->lap.gap_start_mm ?
                m->lap.lap_origin_mm : in.distance_mm;
            m->finish_target_mm=origin+10.f*c->finish_extra_cm;
            extension=true;
            enter(m,CAR_FOLLOW,in.ms);
            m->ir_active=false;
            reset_patch(&m->patch,in.distance_mm);
            m->lap.phase=LAP_CLEAR;
        } else {
            enter(m,c->mode && m->shot_count!=2*m->target_laps ? CAR_PARTIAL : CAR_FINISHED,in.ms);
            return out;
        }
    }
    if (extension) {
        // The final lap time and completion result are frozen. The
        // extension is line following only, even over further markers.
        if (!in.encoders_ok || !isfinite(in.distance_mm)) {
            mission_abort(m,in.ms,"competition_encoder");
            out.brake=true;
            return out;
        }
        if (in.distance_mm>=m->finish_target_mm) {
            enter(m,m->shot_count!=2*m->target_laps ? CAR_PARTIAL : CAR_FINISHED,in.ms);
            out.brake=true;
            return out;
        }
        out.speed_mm_s=tracking_speed(m,c,in,wide);
        out.steering=m->steering;
        return out;
    }
    if (m->phase == CAR_FAULT) {
        return out;
    }
    // A straight blank has no transverse bar. Hold the entry heading and
    // confirm only after recovering a continuous center outside the finish gate.
    if (in.ai_patches) {
        if (in.ai_white_ms) {
            m->last_patch=3;
            m->patch_mm[2]=lroundf(in.ai_position);
        }
        if (in.ai_pair) {
            m->b_verified=true;
            m->patch_mm[1]=lroundf(in.ai_position);
        }
    } else if (c->mode) {
        if (wide || m->patch.bars || m->patch.on_bar) {
            m->crossing_gap=m->pending_gap=false;
        } else if (m->white.active && m->white.returned) {
            m->crossing_gap=false;
            if (in.track) m->white.last_line=line_position(in.track,m->white.last_line);
        } else if (!in.track && !m->line_lost) {
            m->pending_gap=false;
            m->gap_mapped=in.map_bridge;
            // The bar rearm distance only suppresses a second bar event.
            // A white strip may immediately follow a bar or a shoulder.
            bool shoulder=m->had_narrow && in.ms-m->last_narrow_ms<=35 &&
                fabsf(m->last_measurement)<=.44f && fabsf(m->steering)<.55f;
            bool reverse=in.opposite && in.straight_entry && in.imu_ok && c->imu_gain_pct &&
                m->had_narrow && in.ms-m->last_narrow_ms<=35 &&
                fabsf(m->last_measurement)<=.65f && fabsf(m->steering)<.6f;
            m->crossing_gap=m->seen_line && (reverse || in.map_bridge || (!in.away_from_white && (shoulder || (was_centered &&
                fabsf(m->steering)<.32f && fabsf(m->last_measurement)<.44f))));
            if (m->crossing_gap && m->phase==CAR_FOLLOW && m->lap.phase==LAP_CLEAR) {
                m->white.active=true;
                m->white.returned=false;
                m->white.first_mm=in.distance_mm;
                m->white.straight=in.map_bridge ? in.straight_bridge :
                    was_centered && fabsf(m->steering)<.32f && (!in.imu_ok || fabsf(in.yaw_dps)<38);
                m->white.rate=m->white.bias=m->white.error=0;
                m->white.delta=m->bridge_wheel_delta_mm;
                m->white.imu=false;
                m->white.remembered=m->white.straight && !in.opposite &&
                    in.straight_entry && m->approach_heading.valid && m->approach_heading.span>=75 &&
                    in.imu_ok && isfinite(in.yaw_deg) && isfinite(in.yaw_dps) && c->imu_gain_pct &&
                    in.distance_mm-m->approach_heading.mm<=38 && in.ms-m->approach_heading.ms<=35;
                if (m->white.remembered) {
                    m->white.error=bound(in.yaw_deg-m->approach_heading.yaw,-3,3);
                    m->white.rate=bound(in.yaw_dps,-65,65);
                    // Only bias the straight controller for a persistent same-side
                    // hit. A centred or reversing approach gets no offset.
                    float side=m->approach_heading.lateral;
                    if (fabsf(side)>.09f && side*m->last_measurement>0)
                        m->white.bias=bound(-1.55f*side,-.55f,.55f);
                    m->white.imu=true;
                    m->white.yaw=in.yaw_deg;
                }
                if (reverse) {
                    m->white.straight=m->white.remembered=m->white.imu=true;
                    m->white.yaw=in.yaw_deg;
                    m->white.error=in.opposite_deg;
                    m->white.rate=in.yaw_dps;
                    m->white.bias=bound(-1.55f*m->last_measurement,-.55f,.55f);
                }
                m->approach_heading.valid=false;
                white_heading(m,c,in);
            }
        } else if (in.track && m->crossing_gap) {
            if (m->white.active && in.distance_mm-m->lost_from_mm>=65) {
                m->white.returned=true;
                m->white.first_ms=in.ms;
                m->white.first_mm=in.distance_mm;
                m->white.last_line=line_position(in.track,0);
            } else m->white.active=false;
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
        float front=m->patch.first_mm;
        unsigned patch=in.ai_patches ? in.ai_event : patch_update(m,c,in,wide);
        if (in.ai_patches && patch && patch<=2 && m->patch_mm[patch-1]<0)
            m->patch_mm[patch-1]=lroundf(in.ai_position);
        // In distance mode, retain the observed patch location for the UI.
        // Only the odometry event may start a shot, even when the bar comes first.
        if (in.exit_shot) patch=in.exit_target;
        // A validated, settled head can use the first stripe itself.
        // B must see the black-to-white edge. Pure white never fires.
        if (!in.exit_shot && !in.ai_patches && in.mark_side && m->prepan_deferred && !m->pause_at_patch &&
            !m->ir_repeat && !m->fixed_ir && m->phase==CAR_FOLLOW &&
            m->prepan_side==in.mark_side && m->pan_in_place_ms &&
            in.ms-m->pan_in_place_ms>=2U*CAR_SERVO_PERIOD_US/1000U &&
            in.pan_command_us==pan_goal_us(c,in.mark_side) && m->patch.on_bar &&
            !m->patch.bars && m->seen_line && in.encoders_ok && in.imu_ok) {
            float width=in.distance_mm-m->patch.begin_mm;
            if (width>=c->bar_min_mm && width<=c->bar_max_mm) {
                // Allow one encoder count of quantization at 7575 ticks/m.
                // Do not push an observed 9.97 mm edge back an entire tick.
                if (in.mark_side<0 && width>=9.87f && (wide || (in.track&0x18))) {
                    patch=1;
                    m->patch_mm[0]=lroundf(m->patch.begin_mm+width*.5f);
                    reset_patch(&m->patch,in.distance_mm+c->patch_rearm_mm);
                } else if (in.mark_side>0 && !in.track && !m->patch.announced_b) {
                    patch=2;
                    m->patch.announced_b=true;
                    m->patch_mm[1]=lroundf(m->patch.begin_mm+width*.5f);
                }
            }
        }
        if (patch) {
            m->last_patch = patch;
            unsigned bit = 1U << (patch - 1);
            if (c->mode && !(m->seen_targets & bit)) {
                m->seen_targets |= bit;
                m->target_side = patch == 1 ? -1 : 1;
                m->prealigned=m->prepan_side==m->target_side &&
                    in.pan_command_us==pan_attempt_us(c,m->target_side,m->ir_repeat?0:1) && m->pan_in_place_ms &&
                    in.ms-m->pan_in_place_ms>=2U*CAR_SERVO_PERIOD_US/1000U;
                m->prepan_side=0;
                if(!m->prealigned && !(in.exit_shot && in.cruise_duty>=EXIT_PREVIEW_DUTY &&
                   m->fast_side==m->target_side)) m->pan_in_place_ms=0;
                if(in.exit_shot && in.cruise_duty<EXIT_PREVIEW_DUTY)m->fast_side=0;
                m->pan_frames=0;
                m->ir_active=m->ir_started=m->ir_acked=false;
                if (m->fixed_ir) {
                    if(patch==2) return body_start(m,c,in);
                    // Start at the leading edge so the recognition distance
                    // does not get charged twice.
                    float q=.5f*(quarter_mm(c,false)+quarter_mm(c,true));
                    m->entry_deg=in.yaw_deg;
                    m->approach_end_mm=front+Q_VALUE(c,cross_straight_q)*q;
                    enter(m,CAR_APPROACH,in.ms);
                    return cross_approach(m,c,in);
                } else enter(m, CAR_AIM, in.ms);
            }
        }
    }

    out.speed_mm_s = tracking_speed(m, c, in, wide);
    if (c->mode && !m->fixed_ir) aim_step(m, c, in, &out);
    if (!in.track && m->seen_line && !out.brake && m->phase!=CAR_FAULT &&
        (m->crossing_gap || in.map_bridge || m->patch.bars || m->patch.on_bar || m->lap.phase==LAP_WHITE))
        out.speed_mm_s=c->target_mm_s;
    if (m->rejoining) out.speed_mm_s=fminf(out.speed_mm_s,c->crawl_mm_s);
    out.steering = m->steering;
    return out;
}

// Count one attempt per marker, regardless of the number of wire frames.
mission_output_t mission_update(mission_t *m,const car_config_t *c,mission_input_t in)
{
    mission_output_t o=mission_step(m,c,in);
    if (m->phase>=CAR_FINISHED) {
        m->ir_active=false;
        if (m->phase==CAR_FAULT) o=(mission_output_t){.brake=true,.pan_us=c->pan_center_us};
        return o;
    }
    bool sequence=m->ir_repeat && !m->fixed_ir;
    bool due=sequence ? (m->phase==CAR_IR_HOLD && m->phase_ms==in.ms &&
        m->pan_frames<3 && (!m->pan_frames || m->last_shot_ms!=in.ms)) : m->ir_repeat ?
        (m->ir_active && (!m->ir_started || in.ms-m->last_shot_ms>=(uint32_t)c->ir_repeat_ms)) :
        (m->phase==CAR_IR_HOLD && !m->ir_started);
    if (due && !m->ir_acked && (!m->fixed_ir || (in.imu_ok && in.encoders_ok))) {
        o.fire_addr=m->target_side<0 ? c->left_addr : c->right_addr;
        o.first_frame=!m->ir_started;
        if (o.first_frame) ++m->shot_count;
        m->ir_started=true;
        ++m->frame_count;
        if (sequence) ++m->pan_frames;
        m->last_shot_ms=in.ms;
    }
    return o;
}
