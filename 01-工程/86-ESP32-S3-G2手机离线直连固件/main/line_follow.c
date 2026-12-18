#include "line_follow.h"
#ifdef ESP_PLATFORM
#include "esp_attr.h"
#define FOLLOW_FAST IRAM_ATTR
#else
#define FOLLOW_FAST
#endif

#include <math.h>

enum { SENSOR_COUNT = 8, REACQUIRE_SAMPLES = 3, RECOVERY_SAMPLES = 6,
       OPPOSITE_REACQUIRE_SAMPLES = 10 };
static const float short_gap_s = 0.045f;
static const float sweep_valid_s = 0.090f;
static const float recovery_step_s = 0.110f;
static const float recovery_ratio = 0.65f;
static const float correction_window_s = 0.145f;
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

static void record_raw_motion(line_follower_t *f, line_observation_t raw, float dt)
{
    f->raw_step_age += dt;
    f->raw_return_age = fminf(1.0f, f->raw_return_age + dt);
    if (f->raw_return_age > 0.032f) {
        f->raw_return_pitch = 0;
    }
    if (f->raw_step_age > 0.036f) {
        f->raw_outward_pitch = 0;
    }
    if (raw.mask != f->raw_candidate) {
        f->raw_candidate = raw.mask;
        f->raw_candidate_samples = 1;
        return;
    }
    if (f->raw_candidate_samples < 2) {
        ++f->raw_candidate_samples;
    }
    if (raw.mask == f->raw_stable) {
        return;
    }

    float step = fabsf(raw.center) - fabsf(f->raw_stable_pitch);
    if (raw.mask && f->raw_stable && raw.center * f->raw_stable_pitch >= 0 &&
        step >= 0.50f && step <= 1.00f) {
        f->raw_outward_pitch = fminf(2.0f, f->raw_outward_pitch + step);
        f->raw_step_age = 0;
    } else {
        f->raw_outward_pitch = 0;
    }
    float prior = f->raw_stable_pitch;
    int side = prior > 0 ? 1 : -1;
    float inward = side * (prior - raw.center);
    if (raw.mask && f->raw_stable && fabsf(prior) >= 0.75f &&
        side * raw.center >= -0.50f && inward >= 0.50f && inward <= 1.50f) {
        float accumulated = side == f->raw_return_side ? f->raw_return_pitch : 0;
        f->raw_return_pitch = fminf(3.0f, accumulated + inward);
        f->raw_return_side = (int8_t)side;
        f->raw_return_age = 0;
    } else if (!raw.mask || (step >= 0.50f && side * raw.center > 0)) {
        f->raw_return_pitch = 0;
    }
    f->raw_stable = raw.mask;
    f->raw_stable_pitch = raw.center;
}

static float wheel_mix(const car_config_t *c, float steering, float assist)
{
    float limit = c->track_steer_limit_pct * 0.01f;
    float base = c->wheel_mix_pct * 0.01f * clamp(steering / limit, -1.0f, 1.0f);
    float max_mix = 0.01f * fmaxf(c->wheel_mix_pct, c->track_diff_assist_pct);
    return clamp(base + assist, -max_mix, max_mix);
}

static void set_wheels(line_output_t *out, float duty, float mix)
{
    out->left_duty = duty * (1.0f + fminf(0.0f, mix));
    out->right_duty = duty * (1.0f - fmaxf(0.0f, mix));
    out->differential_target_duty = duty * mix;
}

static void slew_rear_assist(line_follower_t *f, float target, float dt)
{
    if (target * f->rear_assist < 0) {
        target = 0;
    }
    float rate = fabsf(target) > fabsf(f->rear_assist) ? 6.8f : 8.2f;
    f->rear_assist += clamp(target - f->rear_assist, -dt * rate, dt * rate);
}

/* Both actuators use a common optical error. Difference of two low-pass
   positions measures motion in pitches/s without converting every binary
   edge into an impulse. Reset on gaps: a missing line is not a centered one. */
typedef struct { float front, rear, blend; } axle_plan_t;

static axle_plan_t FOLLOW_FAST allocate_turn(line_follower_t *f, const car_config_t *c,
                                 line_observation_t line, line_feedback_t fb,
                                 float dt, bool differential, bool measured, unsigned duty)
{
    axle_plan_t plan = {0};
    if (!line.mask || !differential || !c->track_diff_assist_pct || fb.recording) {
        f->path_valid = false;
        return plan;
    }
    float x = clamp(line.center,-half_span,half_span);
    if (!f->path_valid) {
        f->path_fast = f->path_slow = x;
        f->path_valid = true;
    }
    f->path_fast += dt/(.012f+dt)*(x-f->path_fast);
    f->path_slow += dt/(.062f+dt)*(x-f->path_slow);
    float speed = measured ? f->speed_mm_s : 11.4f*f->recent_duty;
    float pace = clamp((speed-380)/460,0,1);
    plan.blend = clamp(((float)duty-50)/15,0,1)*clamp((speed-310)/210,0,1);
    if (fb.course_locked) plan.blend = clamp((speed-280)/180,0,1);
    if (!measured) plan.blend = 0;
    if (plan.blend<=0) return plan;
    float rate = clamp((f->path_fast-f->path_slow)/.050f,-32,32);
    float e = .78f*f->path_fast + .22f*x;
    float pos = fabsf(e);
    float side = copysignf(1,e);
    float outward = side*rate;
    // AI can advance the observation once. Both paths share the same gains.
    float edge = clamp((pos-2.3f)/1.1f,0,1);
    float closing = clamp((-outward-2)/12,0,1);
    float center = clamp((1.15f-pos)/.65f,0,1);
    float yaw = measured ? clamp(f->wheel_delta_mm_s/fmaxf(speed,400),-.42f,.42f) : 0;
    // 14 Dec course: four fitted 823..840 mm radii. Use speed/R only
    // as the turn-rate scale, never as an instruction to turn on a straight.
    float fusion=fb.gyro_valid ? clamp(.01f*c->imu_gain_pct,0,1.3f)*pace*f->gyro_trust : 0;
    float deg_s=fmaxf(24.f,speed*(57.296f/830.f));
    float actual=clamp(side*fb.yaw_dps/deg_s,-1.6f,1.8f);
    float inertial=clamp(2.705f*fb.yaw_dps/fmaxf(speed,400),-.42f,.42f);
    // The wheels lead the chassis during a torque step. When they disagree,
    // trust actual body rotation more, without treating slip as a new bend.
    float mismatch=clamp((fabsf(inertial-yaw)-.055f)/.18f,0,1);
    yaw+=fminf(.90f,(.72f+.18f*mismatch)*fusion)*(inertial-yaw);
    float catchup = fb.course_locked ? 0 : clamp(f->catch_s/.105f,0,1);
    // Keep the 190 ms guard and release only the same-side axle
    // suppression when the gyro has unwound but the line is still outside.
    if (catchup>0 && fb.sprint && (fb.race_patch || fb.target_follow) && !fb.race_tail && !fb.recording &&
        measured && fb.odometry_valid && fb.gyro_valid && f->gyro_trust>.9f &&
        f->since_return_s>=.045f && !f->rebound_s && !f->patch_s && !f->reverse_catch_s &&
        line.mask==f->raw_stable && line.width<=2 && f->caught_side*x>=2.9f &&
        f->caught_side*f->trend_pitch_s>=-1 && !f->raw_return_pitch &&
        (!(fb.learned || fb.pace_lock) || fb.course_curvature*f->caught_side>=-.04f)) {
        float spin=f->caught_side*f->gyro_rate;
        float fade=clamp((f->since_return_s-.045f)/.050f,0,1);
        float ahead=spin+clamp(.025f*f->caught_side*f->yaw_slope,-10,0);
        float slow=clamp((.087f*speed-ahead)/28,0,1)*clamp((.094f*speed-spin)/12,0,1);
        float fallen=clamp((f->catch_yaw-spin-9)/22,0,1);
        float rising=clamp((f->caught_side*f->yaw_slope-35)/160,0,1);
        catchup*=1-.52f*fade*slow*fallen*(1-rising);
    }
    float rebound = fb.course_locked ? 0 : clamp(f->rebound_s/.25f,0,1);
    /* On re-entry the outside sensor is the FIRST sensor seen. Applying
       proportional lock there repeats the original error on the opposite edge. */
    float receding = fmaxf(closing, f->caught_side*e>0 ? catchup : 0);
    float p = .001f*c->steer_kp_milli * (.74f-.18f*pace)/half_span;
    float d = .001f*c->steer_kd_ms * (.39f-.10f*pace);
    float lead = rate*d;
    lead *= 1-center*.82f*clamp((11-fabsf(rate))/7,0,1);
    float prop = p*e*(1-.48f*center)*(1-.77f*receding);
    float request = prop + clamp(lead,-.285f,.285f);
    request -= yaw*(.17f+.53f*receding+.21f*center);
    request *= 1-.22f*rebound;
    float demand = clamp(pos/2.6f + clamp(outward/38,-.65f,.50f),0,1);
    float emergency = edge*(1-receding)*clamp((outward+2)/9,0,1);
    float limit = .01f*c->track_tight_steer_pct;
    float ordinary = fminf(.01f*c->track_steer_limit_pct,limit*.01f*c->track_fast_steer_pct);
    float cap = ordinary + (limit-ordinary)*clamp((pos-1.6f)/2,0,1);
    float right = 1 + (.01f*c->track_right_steer_pct-1)*clamp(request/.5f,0,1);
    request *= right;
    request += emergency*(side*limit-request)*.68f;
    float rear_cap = .01f*c->track_diff_assist_pct *
        (.86f+.14f*clamp((speed-c->track_diff_start_mm_s+80)/160,0,1));
    float rear = rear_cap*clamp(request*2.18f,-1,1);
    if (side*request>0) rear = side*fmaxf(fabsf(rear),rear_cap*demand*(1-receding));
    rear *= 1-.68f*center*clamp((13-fabsf(rate))/8,0,1);
    if (fb.course_locked) {
        /* Keep the learned arc on normal variation. Optical corrections
           fade in, instead of adding two complete steering requests. */
        float change = clamp((pos-.55f)/1.85f,0,1);
        float agree = request*fb.course_steer>0 ? .30f : .65f;
        float w = change*(agree+(1-agree)*change);
        request = fb.course_steer*(1-change*change)+request*w;
        rear = fb.course_curvature*(1-change*change)+rear*w;
        cap = fmaxf(cap,fabsf(fb.course_steer));
    } else request += f->straight_bias;
    if (measured && fb.odometry_valid)
        rear += clamp(.36f*(rear-yaw),-.055f,.055f)*clamp(fabsf(rear)/.09f,0,1);
    rear = clamp(rear,-rear_cap,rear_cap);
    /* Rear response leads the servo. Reduce front lock only for matching
       measured wheel motion. Keep full range for a continuing outward sweep. */
    float support = clamp((copysignf(1,request)*yaw-.035f)/.16f,0,1);
    request *= 1-support*(1-emergency)*(fb.course_locked ? .09f : .19f);
    if (catchup>0 && f->caught_side*request>0) {
        request *= 1-.94f*catchup;
        if (rear*f->caught_side>0) rear *= 1-catchup;
    }
    if (fusion>0) {
        // Outward sweep + missing chassis rotation: rear torque first. The
        // right linkage needed more help at GL7/8 in both AI and classic logs.
        float evidence=clamp((pos-.85f)/1.5f,0,1)*clamp((outward+2)/7,0,1);
        float need=fusion*evidence*(1-receding)*(1-rebound)*clamp((1.02f-actual)/.80f,0,1);
        if (side*request>0 && !catchup) {
            request+=side*need*(side>0 ? .080f : .050f);
            cap+=need*.055f;
            rear=clamp(rear+side*need*rear_cap*.22f,-rear_cap,rear_cap);
        }
        // Release torque on confirmed inward motion or excess rotation.
        float release=clamp(fusion*fmaxf(closing,center)*clamp((actual-.65f)/.75f,0,1),0,1);
        if (side*rear>0) rear*=1-.68f*release;
        if (side*request>0) request*=1-.38f*release;
    }
    // Release the axle before reversing across the centre pair. A true new
    // turn needs an outside observation, not just the derivative of the old one.
    if (fabsf(x)<=.55f && rear*f->path_slow<0 && fabsf(f->path_slow)>.12f && !fb.course_locked)
        rear=0;
    if (!fb.course_locked && x*rear<0 && fabsf(x)>.55f && closing>0) rear=0;
    if (measured && rear*yaw>0 && !fb.course_locked) {
        float supplied=clamp((fabsf(yaw)-.18f)/.15f,0,1);
        rear*=1-.20f*supplied*(1-.85f*emergency);
    }
    // When the line actually moves inwards at high yaw, unload only
    // into-turn commands. Preserve opposite corrective authority.
    if (fb.sprint && fb.race_patch && !fb.race_tail && !fb.recording && measured &&
        fb.gyro_valid && fb.odometry_valid && f->gyro_trust>.9f && !f->patch_s &&
        !f->catch_s && line.mask && line.width<=3 && side*x>0) {
        float follow=clamp((-side*f->trend_pitch_s-2)/7,0,1);
        float hot=clamp((side*f->gyro_rate-.070f*speed)/32,0,1);
        float relax=follow*hot*clamp((speed-660)/220,0,1);
        if (side*request>0) request*=1-.35f*relax;
        if (side*rear>0) rear*=1-.45f*relax;
    }
    // A wheel speed difference is a yaw observation, not a PWM target.
    // Release both actuators early when the line is returning and the
    // body is still rotating. Leave sustained arcs and fresh outward sweeps alone.
    if (!fb.course_locked && !fb.recording) {
        float fast=clamp((speed-750)/290,0,1);
        float returning=clamp((-outward-1.5f)/10,0,1);
        float rotating=clamp((side*yaw-.035f)/.14f,0,1);
        float release=fast*rotating*returning*(1-emergency);
        if (side*request>0) request*=1-.45f*release;
        if (side*rear>0) rear*=1-.80f*release;
        float exit=clamp(f->exit_damping_s/.10f,0,1)*fast*(1-emergency);
        float inner=clamp((2.0f-pos)/1.25f,0,1);
        request*=1-.22f*inner*exit;
        rear*=1-.50f*inner*exit;
        // If the line is leaving the centre quickly but rotation hasn't
        // started, assign a bounded preview to the axle first.
        float sweep=clamp((outward-4)/12,0,1)*clamp((pos-.55f)/1.2f,0,1);
        float lead_axle=fast*sweep*(1-rotating)*(1-receding)*(1-rebound);
        if (side*rear>0) rear+=lead_axle*(side*rear_cap-rear)*.45f;
    }
    float bound = fminf(limit,cap+(limit-cap)*emergency);
    plan.front = clamp(request,-bound,bound);
    plan.rear = rear;
    return plan;
}

static float apply_split(line_follower_t *f, axle_plan_t plan, float mix, float dt)
{
    if (plan.blend<=0) {
        f->split_cmd = mix;
        return mix;
    }
    float desired = mix+plan.blend*(plan.rear-mix);
    float slew = desired*f->split_cmd<0 || fabsf(desired)<fabsf(f->split_cmd) ? 10 : 6;
    f->split_cmd += clamp(desired-f->split_cmd,-slew*dt,slew*dt);
    return f->split_cmd;
}

// Only the explicitly armed race mode gets the separate inner-wheel
// reduction. The ordinary split remains the fallback on every sensor veto.
static void race_tail(line_output_t *o,line_follower_t *f,const car_config_t *c,
    line_feedback_t fb,float dt,unsigned ceiling,float cap)
{
    bool valid=fb.race_tail && fb.gyro_valid && isfinite(fb.yaw_dps) &&
        fb.odometry_valid && !fb.recording && c->tail_peak_pct && c->imu_gain_pct &&
        f->gyro_trust>=.65f && f->speed_mm_s>=520 && ceiling>=70 &&
        o->line.mask && o->line.width<=4 && !o->recovering && !o->brake &&
        !f->rejoin_pending && !f->catch_s && !f->reverse_catch_s;
    if (!valid) {
        f->tail_release=f->tail_time=f->tail_lock=f->tail_split_used=0;
        f->tail_spent=fb.tail_split!=0;
        return;
    }
    if (!fb.tail_split) f->tail_spent=false;
    if (!f->tail_time && !f->tail_release && fb.tail_split && !f->tail_spent) {
        int dir=fb.tail_split>0 ? 1:-1;
        if (dir*o->line.center<.9f || dir*o->steering<.12f ||
            dir*o->steering_target<=0 || f->return_guard_s>0 || dir*f->gyro_rate < -12)
            return;
        f->tail_side=dir;
        f->tail_time=dt;
        f->tail_yaw=f->tail_lock=f->tail_split_used=0;
    }
    if (!f->tail_time && !f->tail_release) return;
    float side=f->tail_side;
    float *outer=side>0 ? &o->left_duty:&o->right_duty;
    float *inner=side>0 ? &o->right_duty:&o->left_duty;
    float rate=side*f->gyro_rate;
    float pitch=side*o->line.center;
    float speed=f->speed_mm_s;
    float target=clamp(.112f*speed,70,126);
    float wheel_rate=side*f->wheel_delta_mm_s*.36965f;
    float steer_step=dt*.01f*c->track_steer_rate;
    if (f->tail_time>0) {
        f->tail_yaw+=fmaxf(0,rate)*dt;
        bool release=side*fb.tail_split<=0 || pitch<.95f ||
            (pitch<2 && side*f->trend_pitch_s < -6) ||
            f->return_guard_s>0 || rate>=target || rate < -18 ||
            f->tail_time>=.145f || f->tail_yaw>=12 ||
            side*o->steering_target<=0 || *outer<*inner || *outer<48 || *outer>ceiling ||
            (f->tail_time>.065f && wheel_rate-rate>105);
        if (release) {
            f->tail_time=0;
            f->tail_release=.135f;
            f->tail_spent=true;
            f->tail_split_used=0;
        } else {
            // Stock bends already reached 100/70. Ramp a short independent
            // torque difference, then terminate on measured yaw, not a timer alone.
            float normal=1-*inner/(*outer);
            float peak=fmaxf(cap,.01f*c->tail_peak_pct);
            float gain=clamp((target-rate)/(.44f*target),0,1);
            gain*=clamp((speed-480)/250,0,1);
            float desired=fmaxf(normal,normal+(peak-normal)*gain);
            f->tail_split_used=fminf(desired,fmaxf(normal,f->tail_split_used)+dt*7.f);
            float boost=fminf(ceiling-*outer,6*gain*clamp(f->tail_time/.05f,0,1));
            *outer+=boost;
            *inner=*outer*(1-f->tail_split_used);
            o->tail_delta=side*(f->tail_split_used-normal);
            o->differential_target_duty=o->left_duty-o->right_duty;
            f->tail_lock=fminf(.12f*gain,f->tail_lock+steer_step);
            o->steering=side*clamp(side*o->steering+f->tail_lock,0,.01f*c->track_tight_steer_pct);
            o->tail_active=fabsf(o->tail_delta)>.008f || boost>.5f;
            f->tail_time+=dt;
            return;
        }
    }
    // Once the bar comes back, unload the steering. Allow brief countersteer
    // only for excess rotation with a returning or centered line.
    f->tail_release=fmaxf(0,f->tail_release-dt);
    if (pitch<-.9f || rate<15 || !f->tail_release) {
        f->tail_lock=f->tail_release=0;
        return;
    }
    float excess=clamp((rate-.075f*speed)/48,0,1);
    float counter=pitch<=1.15f ? .18f*excess:0;
    float goal=-fminf(.7f,fmaxf(0,side*o->steering)+counter)*
        clamp(f->tail_release/.055f,0,1)*clamp(excess+(pitch<1?.65f:0),0,1);
    f->tail_lock+=clamp(goal-f->tail_lock,-2*steer_step,2*steer_step);
    float hold=side*o->steering;
    if (hold>=0) o->steering=side*clamp(hold+fminf(0,f->tail_lock),-counter,hold);
}

static line_output_t follow_course(line_follower_t *f, const car_config_t *c, line_observation_t line,
                                    line_feedback_t feedback, float dt, unsigned duty_limit,
                                    bool differential, bool measured)
{
    float speed = measured ? f->speed_mm_s : 11.4f * f->recent_duty;
    float fast = clamp((speed - 480) / 650, 0, 1);
    float steering_limit = c->track_tight_steer_pct * 0.01f;
    float target = feedback.course_steer;
    /* Keep map authority near center. Use only a sustained optical error
       outside the center pair to correct a developing miss. */
    if (!f->was_mapped) {
        f->derivative = f->map_error_s = f->turn_pressure = f->trend_pitch_s = 0;
        f->pending_samples = f->reacquire_samples = 0;
        f->pending_line = (line_observation_t){0};
        f->map_jump = false;
        f->last_search_side = 0;
        f->rebound_s = 0;
    }
    f->was_mapped = true;
    f->map_blank_s = line.mask ? 0 : f->map_blank_s + dt;
    /* Follow the distance-indexed command on the center pair. A contiguous
       sweep provides heading evidence well before an edge dwell timeout.
       A jump straight to an endpoint has no such evidence; quarantine it. */
    float pos = fabsf(line.center);
    float shift = line.center - f->previous_line.center;
    if (!line.mask || pos <= 0.55f)
        f->map_error_s = 0;
    else f->map_error_s = fminf(0.16f, f->map_error_s+dt);
    if (line.mask && fabsf(shift)>1.75f) {
        f->map_jump = true;
        f->map_error_s = dt;
    }
    if (pos<=0.55f || (fabsf(shift) >= 0.45f && fabsf(shift)<=1.0f) || f->map_error_s>=0.065f)
        f->map_jump = false;
    float velocity = line.mask && f->tracked && !f->map_jump ? clamp(shift/dt,-100,100) : 0;
    f->trend_pitch_s += dt/(0.048f+dt)*(velocity-f->trend_pitch_s);
    float trend = clamp(f->trend_pitch_s,-16,16);
    float confidence = !line.mask || f->map_jump ? 0 :
        clamp((pos-0.15f)/0.75f,0,1)*clamp(f->map_error_s/.008f,0,1);
    float override = confidence * clamp((pos-1.0f)/1.25f,0,1);
    /* Keep half-pitch crossings from repeatedly adding a full heading
       correction to an already steering map. */
    float authority = clamp((pos-0.6f)/1.65f,0,1);
    float correction = clamp((0.13f+0.09f*authority)*line.center +
                             (0.012f+0.021f*authority)*trend,-1,1);
    float heading = confidence * clamp((pos-0.55f)/0.85f,0,1);
    if (target * correction > 0) heading *= 1 - 0.55f*(1-override);
    target = target*(1-0.95f*override) + heading*correction;
    f->derivative = trend / half_span;
    if (target > 0.12f) target *= 1 + fast * (0.01f * c->track_right_steer_pct - 1);
    axle_plan_t plan = allocate_turn(f,c,line,feedback,dt,differential,measured,duty_limit);
    if (f->map_jump) {
        f->path_valid = false;
        plan.blend = 0;
    }
    target += plan.blend*(plan.front-target);
    target = clamp(target, -steering_limit, steering_limit);
    float step = 0.01f * c->track_steer_rate * (1.0f + 0.8f * fast) * dt;
    step *= 1 + 2.2f*confidence;
    f->steering += clamp(target - f->steering, -step, step);
    f->duty = f->duty >= 28 && duty_limit > f->duty && !feedback.recording &&
              fabsf(target)<.18f && line.mask && pos<=.55f ?
        drive_ramp_duty(f->duty,duty_limit,fminf(160,2.2f*c->track_accel_pct_s),dt) :
        drive_slew_duty(f->duty, duty_limit, c, dt);

    /* Map curvature sets the rear wheel split. Measured rear wheel speeds
       close a small feedback loop independently of the optical error. */
    float base = wheel_mix(c, f->steering, 0);
    float cap = 0.01f * c->wheel_mix_pct;
    float desired = base;
    if (differential) {
        cap = fmaxf(cap, 0.01f * c->track_diff_assist_pct);
        float mapped = feedback.course_curvature;
        mapped = clamp(mapped*(1-override) + cap*heading*correction,-cap,cap);
        if (fabsf(mapped) > 0.035f) {
            desired = copysignf(fmaxf(fabsf(base), fabsf(mapped)), mapped);
        }
        if (measured && speed >= 380) {
            float wheel_ratio = f->wheel_delta_mm_s / speed;
            desired += clamp(0.28f * (mapped - wheel_ratio), -0.055f, 0.055f);
        }
    }
    desired = clamp(desired, -cap, cap);
    slew_rear_assist(f, desired - base, dt);
    float mix = apply_split(f,plan,clamp(base + f->rear_assist, -cap, cap),dt);
    f->wheel_steering = f->steering;

    /* Leave optical history ready for line control as soon as map lock drops. */
    if (line.mask) {
        f->previous_line = line;
        f->offset = clamp(line.center / half_span, -1, 1);
        f->tracked = true;
    }
    f->loss_s = f->missing_s = 0;
    f->rejoin_pending = f->rejoin_boost = false;
    f->preview_active = f->preview_turn = false;
    line_output_t out = {.line = line, .steering = f->steering, .steering_target = target,
                         .brake = duty_limit == 0};
    set_wheels(&out, f->duty, mix);
    return out;
}

// Above the rate needed for an 830 mm radius, anticipate the next
// 40 ms of body rotation. Never suppress a turn in the other direction.
static float excess_rotation(const line_follower_t *f, float side)
{
    float rate=side*f->gyro_rate;
    float ahead=rate+clamp(.040f*side*f->yaw_slope,-12,18);
    float reference=fmaxf(55,.069f*f->speed_mm_s);
    return clamp((ahead-reference-9)/32,0,1)*clamp((rate-52)/28,0,1);
}

static line_output_t recover_line(line_follower_t *f, const car_config_t *c,
                                  line_output_t out, float dt, unsigned straight_duty,
                                  bool differential_only, float race, line_feedback_t fb)
{
    f->path_valid = false;
    f->center_credit = 0;
    bool first_loss=f->loss_s==0;
    if (first_loss) {
        f->pace_carry=false;
        f->recenter_s=0;
        f->catch_s = 0;
        f->reacquire_samples = 0;
        f->rejoin_pending = true;
        f->rejoin_boost = true;
        f->raw_return_pitch = 0;
        f->weave_count = 0;
        f->correction_side = 0;
        f->return_credit=f->rejoin_stable_s = f->rejoin_age = 0;
        f->recovery_steer = 0;
        f->recovery_can_move = false;
        f->recovery_rear_assist = 0;
        bool have_sweep = f->sweep_pitch != 0 && f->sweep_age <= sweep_valid_s;
        if (have_sweep) {
            float limit = c->track_tight_steer_pct * 0.01f;
            float fast = clamp((f->recent_duty - 52.0f) / 32.0f, 0.0f, 1.0f);
            float confirmed = fmaxf(1.0f - 0.34f * fast, race * (0.66f + 0.27f * f->turn_pressure));
            float amount = f->sweep_confirmed ? confirmed : 0.45f;
            f->recovery_steer = copysignf(limit * amount, f->sweep_pitch);
            if (f->rear_assist * f->recovery_steer > 0) {
                f->recovery_rear_assist = f->rear_assist;
            }
            f->recovery_can_move = f->sweep_confirmed;
            if (f->recovery_can_move) {
                int side = f->sweep_pitch > 0 ? 1 : -1;
                if (side*f->last_search_side < 0 && f->since_return_s < 0.48f) {
                    f->rebound_s = 0.46f;
                    f->reverse_catch_s = 0.62f;
                }
                f->last_search_side = side;
                float signed_steer = copysignf(1.0f, f->sweep_pitch) * f->steering;
                float hold = fmaxf(signed_steer, 0.75f * fabsf(f->recovery_steer));
                f->recovery_steer = copysignf(hold, f->sweep_pitch);
            }
        }
        f->straight_s = 0;
    }
    f->loss_s += dt;
    // Only carry existing duty through a short, directional departure.
    // This latch cannot re-arm mid-loss after a sensor or pose veto.
    if (first_loss && f->recovery_can_move) {
        f->pace_loss_mm=0;
        f->pace_carry=fb.sprint && differential_only && c->track_diff_assist_pct && f->sweep_confirmed && !f->reverse_catch_s &&
            f->duty>=70 && f->odometry_s>=.04f;
    }
    if (f->pace_carry) f->pace_loss_mm+=fb.traveled_mm;
    f->pace_carry=f->pace_carry && fb.sprint && fb.pace_lock && fb.gyro_valid &&
        f->gyro_trust>=.9f && fb.odometry_valid && fb.traveled_mm>0 &&
        f->loss_s<=.105f && f->pace_loss_mm<=105 && fabsf(fb.yaw_dps-fb.road_dps)<42 &&
        fabsf(fb.yaw_dps)<120 && !f->rebound_s && (!out.line.mask || out.line.center*f->recovery_steer>=-.25f);
    float preceding_duty = f->duty;
    f->duty = 0;
    out.recovering = f->recovery_can_move;
    if (!fb.manual_search && f->loss_s >= TRACK_LOSS_STOP_MS * 0.001f) {
        out.exhausted = true;
        return out;
    }

    /* Hold a single direction per loss. Progressively add steering, then blend
       it back as consecutive observations establish the line again. */
    float progress = clamp(f->loss_s / (2 * recovery_step_s), 0.0f, 1.0f);
    float target = f->recovery_can_move ? f->recovery_steer * (0.75f + 0.25f * progress)
                                        : f->recovery_steer;
    if (f->recovery_can_move) {
        float requested = fabsf(f->recovery_steer);
        float search_lock = fmaxf(requested, 0.90f * c->track_tight_steer_pct * 0.01f);
        target = copysignf(requested + progress * (search_lock - requested), f->recovery_steer);
    }
    bool contradicts = out.line.mask && out.line.center * copysignf(1, target) < -0.75f;
    if (contradicts && f->rejoin_pending && f->reacquire_samples >= 2) {
        /* Unwind during confirmation instead of holding the old turn as the
           recovered line moves across the bar. */
        target = 0;
    } else if (out.line.mask && !contradicts && f->reacquire_samples >= 2) {
        float blend = clamp((float)(f->reacquire_samples - 1) / (RECOVERY_SAMPLES - 1), 0, 1);
        float limit = c->track_steer_limit_pct * 0.01f;
        float follow = clamp(out.line.center / half_span, -1, 1) * limit;
        target += blend * (follow - target);
    }
    /* The raw bar can sweep from edge to edge before the control filter
       confirms a return. Unwind the old lock as soon as inward movement is real. */
    bool inward_return = f->recovery_can_move && f->raw_stable &&
        f->raw_return_side * f->recovery_steer > 0 && f->raw_return_pitch >= 0.50f;
    if (inward_return && f->odometry_s >= 0.04f && f->speed_mm_s >= 350) {
        f->return_guard_s = 0.18f;
        target = 0;
    }
    if (inward_return) {
        target *= clamp(0.80f - 0.40f * f->raw_return_pitch, 0, 1);
    }
    bool rear_search = differential_only && f->recovery_can_move && c->track_diff_assist_pct > 0 &&
                       f->odometry_s >= 0.040f;
    if (rear_search && !inward_return && !out.line.mask) {
        /* Keep the angle already achieved at loss while the rear takes up
           additional turn demand. Release only on evidence of a return. */
        target = copysignf(fmaxf(fabsf(target) * 0.84f,
                                 f->steering * copysignf(1, target)), target);
    }
    /* A second loss across the opposite edge shortly after reacquisition
       indicates overshoot. Keep the search side, soften the initial impulse. */
    float bounce = clamp(f->rebound_s/0.22f,0,1)*clamp(1-f->loss_s/0.20f,0,1);
    /* A long gap followed by an edge return means we are already
       rotating toward the line. Release before the slower vote reaches
       the center. Never treat a single raw sample as reacquisition. */
    bool catching = f->recovery_can_move && f->loss_s >= 0.085f &&
        f->raw_stable && f->raw_candidate == f->raw_stable && f->raw_candidate_samples >= 2;
    if (catching) target *= rear_search && straight_duty>50 ? 0.0f : 0.20f;
    if (f->recovery_can_move && f->reverse_catch_s > 0) {
        float turning = fb.gyro_valid && c->imu_gain_pct ? fabsf(fb.yaw_dps)/50.f :
            fabsf(f->wheel_delta_mm_s)/fmaxf(f->speed_mm_s*.15f,60);
        float ramp_s=.25f+.17f*clamp(turning,0,1);
        float bound = (0.54f + 0.36f*clamp((f->loss_s-0.16f)/ramp_s,0,1)) *
                      c->track_tight_steer_pct * 0.01f;
        target = clamp(target,-bound,bound);
    }
    target *= 1 - 0.32f*bounce;
    if (rear_search && straight_duty>50 && !catching) {
        /* Once the axle is rotating, hold a finite arc rather than driving
           against the endpoint until the line comes back. */
        float yaw = copysignf(1,target)*f->wheel_delta_mm_s/fmaxf(f->speed_mm_s,380);
        if (fb.gyro_valid && c->imu_gain_pct) {
            float body = copysignf(1,target)*2.705f*fb.yaw_dps/fmaxf(f->speed_mm_s,380);
            yaw+=clamp(.008f*c->imu_gain_pct,0,1)*(body-yaw);
        }
        float support = clamp((yaw-.055f)/.14f,0,1);
        // Keep the initial angle if neither axle nor chassis has turned yet.
        float initial = .16f*(1-support)*clamp((.30f-f->loss_s)/.10f,0,1);
        float bound = .01f*c->track_tight_steer_pct *
            (.84f+initial-.24f*support-.10f*clamp(f->rebound_s/.18f,0,1));
        target = clamp(target,-bound,bound);
    }
    // Once the body is already turning rapidly, the previous search
    // held both the front steering and the rear split past the line.
    // Limit only the initial search. Do not change its side or timeout.
    float coast=0;
    if (rear_search && fb.sprint && fb.race_patch && !fb.race_tail &&
        !fb.recording && !fb.pace_lock && !fb.course_assist && !fb.map_blend &&
        fb.gyro_valid && fb.odometry_valid && f->gyro_trust>.9f &&
        dt>0 && dt<=.020f && f->speed_mm_s>600 && fb.traveled_mm>0 &&
        !catching && !inward_return && f->loss_s<.34f) {
        coast=excess_rotation(f,copysignf(1,f->recovery_steer))*
              clamp((.34f-f->loss_s)/.12f,0,1);
        target*=1-.42f*coast;
        // The first edge hit precedes the two-sample catch. Never
        // reapply a larger steering request during that confirmation.
        if (coast>0 && out.line.mask && target*f->steering>=0)
            target=copysignf(fminf(fabsf(target),fabsf(f->steering)),target);
    }
    if (f->pace_carry && !catching && !inward_return) {
        // Follow curvature at the measured speed; keep optical search authority.
        float supplied=clamp(copysignf(1,target)*(fb.yaw_dps-fb.road_dps)/30,0,1);
        target*=1-.30f*supplied;
    }
    float rate = c->track_steer_rate * 0.01f * (catching ? 4.0f : inward_return || !out.line.mask ? 2.8f : 1.4f);
    f->steering += clamp(target - f->steering, -dt * rate, dt * rate);
    out.steering = f->steering;
    out.steering_target = target;
    bool returning_line = out.line.mask && f->reacquire_samples >= 2;
    float rear_decay = 0.45f * clamp((f->loss_s - 0.140f) / 0.200f, 0, 1);
    if (returning_line) {
        rear_decay = fmaxf(rear_decay, clamp((2.70f - fabsf(out.line.center)) / 2.20f, 0, 1));
    }
    if (inward_return) {
        rear_decay = fmaxf(rear_decay, clamp(0.38f + 0.45f * f->raw_return_pitch, 0, 1));
    }
    float rear_target = (contradicts && returning_line) || !differential_only ?
        0 : f->recovery_rear_assist * (1 - rear_decay);
    if (rear_search && !inward_return && !out.line.mask && (!catching || straight_duty<=50)) {
        float split = 0.01f * c->track_diff_assist_pct * (0.94f - 0.32f * rear_decay);
        split *= 1 - 0.35f*bounce;
        float required = fmaxf(0, split - fabsf(wheel_mix(c, target, 0)));
        rear_target = copysignf(fmaxf(required, fabsf(rear_target)), target);
    }
    rear_target*=1-.55f*coast;
    if (catching && straight_duty>50) rear_target = 0;
    else if (f->reverse_catch_s > 0) rear_target *= 0.55f;
    slew_rear_assist(f, rear_target, (inward_return || catching ? 2.2f : 1.0f) * dt);
    if (f->recovery_can_move) {
        float search_duty = f->pace_carry ? preceding_duty : recovery_ratio * straight_duty;
        f->duty = preceding_duty > search_duty ?
            drive_slew_duty(preceding_duty, search_duty, c, dt) :
            drive_ramp_duty(preceding_duty, search_duty, fmaxf(30, c->track_accel_pct_s), dt);
        f->duty = fminf(straight_duty, f->duty);
        float direction = copysignf(1.0f, f->recovery_steer);
        float current_steer = f->steering * (inward_return ? 0.45f : 1.0f);
        float compensation = direction * fmaxf(direction * current_steer, fabsf(target) * 0.55f);
        if (catching) compensation *= 0.25f;
        f->split_cmd = wheel_mix(c, compensation, f->rear_assist);
        f->wheel_steering = compensation;
        set_wheels(&out, f->duty, wheel_mix(c, compensation, f->rear_assist));
        out.differential_target_duty = f->duty * wheel_mix(c, compensation, rear_target);
        out.brake = straight_duty == 0;
    }
    return out;
}

// Borrow the entry heading on a short blank. A confirmed outward sweep
// remains a line loss. Never restart the budget on alternating black/white.
static bool race_crossing(line_follower_t *f,const car_config_t *c,uint8_t mask,
    line_feedback_t fb,float dt,unsigned request,bool differential,line_output_t *out)
{
    // A single shoulder sample between two stripes is not a reacquisition.
    // Delay only peripheral samples following a dark band. The combined
    // passage still uses the original distance and time limits.
    bool obscured=race_obscured(mask);
    // A stripe pair can show the centre line for a few samples.
    // Confirm a clean exit before resetting the controller. Never extend
    // the existing edge-only allowance or either blind-travel budget.
    bool middle=(mask&0x18) && !(mask&0x81);
    bool brief_center=middle && fb.gyro_valid && fabsf(fb.yaw_dps)<45 &&
        fabsf(f->patch_rate)<45 && fb.odometry_valid && fb.traveled_mm>0;
    bool flash=f->patch_active && f->patch_dark && !obscured &&
        (brief_center || !(mask&0x18)) && f->patch_edge_s+dt<=.016f;
    f->patch_edge_s=flash ? f->patch_edge_s+dt : 0;
    if (!obscured && !flash) {
        if (f->patch_active) {
            f->patch_active=false;
            f->derivative=f->trend_pitch_s=f->turn_pressure=0;
            f->raw_stable=f->raw_candidate=f->raw_candidate_samples=0;
            f->raw_outward_pitch=f->raw_return_pitch=0;
            f->pending_samples=0;
            f->pending_line=(line_observation_t){0};
            f->path_valid=false;
            f->correction_side=0;
            f->return_guard_s=.085f;
            f->exit_s=.20f;
        }
        if (!f->patch_blocked && !f->patch_s) return false;
        if (line_observe(c,mask,0,false).mask) f->patch_clear_s+=dt;
        else f->patch_clear_s=0;
        if (f->patch_clear_s>=.030f) {
            f->patch_blocked=f->patch_dark=false;
            f->patch_mm=f->patch_s=0;
        }
        return false;
    }
    f->patch_clear_s=0;
    if (f->patch_blocked) return false;
    if (!f->patch_active) {
        // Do not coast through a bend as a second blank after a real patch.
        // A valid sweep must go to the existing directional search instead.
        if(!mask && fb.patch_exit && f->sweep_confirmed && f->sweep_age<.075f){
            f->patch_blocked=true;
            return false;
        }
        bool centered=fabsf(f->previous_line.center)<=1.25f;
        bool side_loss=f->sweep_confirmed && f->sweep_age<.075f &&
            (fabsf(f->previous_line.center)>.65f || fabsf(f->trend_pitch_s)>9);
        if (!f->tracked || f->loss_s>0 || f->duty<1 || !request ||
            (!mask && (!centered || side_loss))) {
            f->patch_blocked=true;
            return false;
        }
        f->patch_active=true;
        f->patch_error=0;
        f->patch_rate=fb.gyro_valid ? clamp(f->gyro_rate,-85,85) : 0;
        f->patch_steer=clamp(f->steering,-.40f,.40f);
    }
    if (obscured && mask) f->patch_dark=true;
    f->patch_s+=dt;
    f->patch_mm+=fb.traveled_mm;
    if (!fb.odometry_valid || f->patch_s>4.8f || f->patch_mm>c->gate_max_mm ||
        (f->patch_s>.26f && f->patch_mm<8)) {
        f->patch_active=false;
        f->patch_blocked=true;
        return false;
    }
    float decay=clamp(1-f->patch_mm/155,0,1);
    bool mapped=fb.pace_lock && fb.gyro_valid && isfinite(fb.road_dps);
    float ref=mapped ? fb.road_dps : f->patch_rate*decay;
    float observed=fb.gyro_valid ? f->gyro_rate : fb.wheel_delta_mm/(2.70526f*dt);
    float err=clamp(ref-observed,-120,120);
    f->patch_error=clamp(f->patch_error+dt*err,-9,9);
    float trim=clamp(.0014f*err+.022f*f->patch_error,-.24f,.24f);
    float limit=fminf(.55f,.01f*c->track_steer_limit_pct);
    float aim=clamp((mapped ? fb.course_steer : f->patch_steer*decay)+trim,-limit,limit);
    float step=dt*.01f*c->track_steer_rate;
    f->steering+=clamp(aim-f->steering,-step,step);
    f->wheel_steering=f->steering;
    f->rear_assist=0;
    float mix=wheel_mix(c,f->steering,0);
    if (mapped && differential && c->track_diff_assist_pct)
        mix=.4f*mix+.6f*fb.course_curvature;
    f->split_cmd+=clamp(mix-f->split_cmd,-5*dt,5*dt);
    f->duty=fminf(request,f->duty);
    f->sweep_confirmed=false;
    f->tail_split_used=f->tail_time=f->tail_release=0;
    *out=(line_output_t){.steering=f->steering,.steering_target=aim,.bridging=true,
        .route_weight=mapped ? fb.map_blend : 0};
    set_wheels(out,f->duty,f->split_cmd);
    return true;
}

// The exit window opens on a loaded arc, before the line crosses centre.
// A gap can retain the clock and turn side, never an actuator command.
static void FOLLOW_FAST exit_observe(line_follower_t *f,float x,float dt)
{
    float s=f->exit_dir;
    float y=f->gyro_rate;
    if(!f->exit_hold){
        if(fabsf(y)>40 && x*y>0 && fabsf(x)>=1.4f && f->steering*y>0){
            int side=y>0?1:-1;
            if(side!=f->exit_dir)f->exit_load=0;
            f->exit_dir=side;
            s=side;
            f->exit_load=fminf(.10f,f->exit_load+dt);
        }else f->exit_load=fmaxf(0,f->exit_load-dt);
        if(f->exit_load<.025f)return;
        float projected=s*y+clamp(.055f*s*f->yaw_slope,0,24);
        bool inward=s*f->trend_pitch_s< -2 || (f->raw_return_side==s &&
            f->raw_return_pitch>=.5f && f->raw_return_age<.020f);
        bool saturated=s*f->yaw_slope>90 && s*y>58 &&
            projected>.077f*f->speed_mm_s && s*f->trend_pitch_s<5;
        if(s*y<46 || (!inward && !saturated))return;
        f->exit_hold=.360f;
        f->exit_load=f->exit_reverse=0;
    }
    if(s*x<-.45f || f->exit_reverse>0) f->exit_reverse+=dt;
    float rate=s*y;
    // Give a real new turn full authority once the original rotation subsides.
    if((fabsf(x)>2.4f && fabsf(y)<30 && f->exit_reverse>.045f) ||
       (s*x>2.4f && rate<48 && s*f->trend_pitch_s>3) ||
       (rate< -35 && s*x< -1.5f)){
        f->exit_hold=0;
        return;
    }
    float speed=clamp((f->speed_mm_s-770)/220,0,1);
    float fade=clamp(f->exit_hold/.075f,0,1);
    f->exit_gain=speed*fade*clamp((fabsf(y)-16)/42,0,1);
}

static line_output_t FOLLOW_FAST follow_core(line_follower_t *f, const car_config_t *c,
                                        uint8_t mask, const uint8_t *raw_masks, size_t raw_count,
                                        float dt_s, unsigned straight_duty, bool differential_only,
                                        line_feedback_t feedback)
{
    float dt = clamp(dt_s, 0.002f, 0.020f);
    // The launch allowance belongs to the first straight of this start.
    // Spend it before any early return on line loss, a stripe or bad timing.
    if (!f->launch_spent) {
        f->launch_age_s+=dt;
        if (!feedback.sprint || !feedback.race_patch || !differential_only ||
            feedback.recording || straight_duty<80 || !c->track_diff_assist_pct ||
            dt_s<=0 || dt_s>.020f || !mask || race_obscured(mask) ||
            f->launch_age_s>.64f || f->duty>=straight_duty-.1f ||
            f->loss_s>0 || f->rejoin_pending || f->patch_active ||
            f->rejoin_boost || f->weave_count || f->rebound_s ||
            (feedback.gyro_valid && fabsf(feedback.yaw_dps)>24) ||
            (f->launch_age_s>.090f && (!feedback.gyro_valid || !feedback.odometry_valid)))
            f->launch_spent=true;
    }
    // Smooth re-entry after IMU outages. Never blend a stale sample.
    if (feedback.gyro_valid && c->imu_gain_pct && isfinite(feedback.yaw_dps)) {
        float rate=clamp(feedback.yaw_dps,-400,400);
        f->gyro_rate += dt/(.009f+dt)*(rate-f->gyro_rate);
        f->gyro_trust=fminf(1,f->gyro_trust+dt/.060f);
        feedback.yaw_dps=f->gyro_rate;
    } else {
        f->gyro_trust=f->gyro_rate=0;
        feedback.gyro_valid=false;
        feedback.yaw_dps=0;
    }
    if (feedback.sprint && feedback.gyro_valid && feedback.odometry_valid && dt_s>0 && dt_s<=.020f) {
        float slope=clamp((f->gyro_rate-f->previous_rate)/dt,-950,950);
        f->yaw_slope+=dt/(.034f+dt)*(slope-f->yaw_slope);
    } else f->yaw_slope=0;
    f->previous_rate=f->gyro_rate;
    // Detect alternating rotation before a loss. A sustained arc or one
    // isolated reversal alone never requests a reduction in throttle.
    bool yaw_ok=feedback.sprint && (feedback.race_patch || feedback.target_follow) && differential_only &&
        !feedback.recording && feedback.gyro_valid && feedback.odometry_valid &&
        f->gyro_trust>.90f && f->odometry_s>=.04f && dt_s>0 && dt_s<=.020f &&
        f->speed_mm_s>720 && c->track_diff_assist_pct && straight_duty>=80 &&
        !feedback.race_tail &&
        (!(feedback.pace_lock || feedback.learned || feedback.map_blend>0) ||
         fabsf(feedback.course_curvature)<.09f);
    bool hot=feedback.exit100 && feedback.unmapped_sprint && feedback.sprint &&
        differential_only && feedback.race_patch && !feedback.recording &&
        !feedback.course_locked && !feedback.course_assist && !feedback.map_blend &&
        feedback.gyro_valid && feedback.odometry_valid && f->gyro_trust>.90f &&
        f->odometry_s>=.04f && f->speed_mm_s>770 && c->track_diff_assist_pct &&
        dt_s>0 && dt_s<=.010f && !f->patch_active && !(mask && race_obscured(mask));
    f->exit_gain=0;
    f->exit_split_cap=1;
    if(hot && !mask)f->exit_gap+=dt;
    else f->exit_gap=0;
    if(!hot || f->exit_gap>.165f || f->loss_s>.165f){
        f->exit_load=f->exit_hold=f->exit_reverse=0;
        f->exit_dir=0;
    }else f->exit_hold=fmaxf(0,f->exit_hold-dt);
    f->yaw_age=fminf(1,f->yaw_age+dt);
    f->yaw_flip_s=fmaxf(0,f->yaw_flip_s-dt);
    f->sway_s=fmaxf(0,f->sway_s-dt);
    if (hot && f->exit_hold && (!mask || f->loss_s>0)) {
        // Timers still decay above. No yaw transitions inferred while blind.
    } else if (!yaw_ok || race_obscured(mask) || f->patch_active || f->loss_s>0) {
        f->yaw_side=0;
        f->yaw_flip_s=f->sway_s=0;
    } else if (fabsf(f->gyro_rate)>=36) {
        int side=f->gyro_rate>0 ? 1 : -1;
        if (f->yaw_side && side!=f->yaw_side && f->yaw_age<=.32f) {
            if (f->yaw_flip_s>0) {
                f->sway_s=.22f;
            }
            f->yaw_flip_s=.41f;
        }
        f->yaw_age=0;
        f->yaw_side=side;
    }
    f->recenter_s=fmaxf(0,f->recenter_s-dt);
    if (!feedback.sprint || !feedback.gyro_valid || !feedback.odometry_valid ||
        !feedback.race_patch || race_obscured(mask) || dt_s<=0 || dt_s>.020f)
        f->recenter_s=0;
    f->exit_damping_s=fmaxf(0,f->exit_damping_s-dt);
    f->preview_reducing = false;
    f->recent_duty = fmaxf(f->duty, f->recent_duty - dt * 140.0f);
    if (feedback.odometry_valid && dt_s > 0 &&
        (feedback.traveled_mm > 0 || f->recent_duty < 20.0f || f->speed_mm_s > 110.0f)) {
        float speed = feedback.traveled_mm / dt_s;
        float weight = dt / (0.054f + dt);
        f->speed_mm_s += weight * (speed - f->speed_mm_s);
        f->wheel_delta_mm_s += weight * (feedback.wheel_delta_mm / dt_s - f->wheel_delta_mm_s);
        f->odometry_s = fminf(0.12f, f->odometry_s + dt);
    } else {
        f->odometry_s = fmaxf(0, f->odometry_s - 2 * dt);
        f->wheel_delta_mm_s *= 0.036f / (0.036f + dt);
        if (!f->odometry_s) f->speed_mm_s = 0;
    }
    bool measured = f->odometry_s >= 0.040f;
    // Invalid inputs and blind travel must not inherit acceleration credit.
    if (!feedback.sprint || !feedback.gyro_valid || !feedback.odometry_valid ||
        !mask || (feedback.race_patch && (race_obscured(mask) || f->patch_active)) ||
        dt_s<=0 || dt_s>.020f) {
        f->straight_trim=f->straight_ready_s=f->settle_exit_s=0;
    }
    /* 1.14 m/s was seen on this chassis at 100%. Fall back to recent duty
       during encoder faults. Distance preview still uses valid wheel travel. */
    // A classified gap owns optical validity until a confirmed return.
    // No sweep/AI history from inside the gap can command a steering lock.
    if (feedback.ai_hold && straight_duty && f->duty>0) {
        f->patch_active=true;
        f->patch_s=dt;
        f->patch_mm=f->patch_clear_s=0;
        f->patch_dark=f->patch_blocked=false;
        f->sweep_confirmed=f->recovery_can_move=false;
        f->sweep_pitch=f->missing_s=f->loss_s=f->exit_gain=f->exit_hold=0;
        f->return_guard_s=f->catch_s=f->rebound_s=f->reverse_catch_s=0;
        f->tracked=true;
        f->previous_line=(line_observation_t){.mask=24,.width=2};
        f->offset=f->derivative=f->rear_assist=f->trend_pitch_s=0;
        float limit=fminf(.17f,.01f*c->track_steer_limit_pct);
        float aim=clamp(feedback.ai_trim,-limit,limit);
        f->steering=f->wheel_steering=aim;
        f->split_cmd=wheel_mix(c,aim,0);
        f->duty=fminf(straight_duty,f->duty);
        line_output_t held={.steering=aim,.steering_target=aim,.bridging=true};
        set_wheels(&held,f->duty,f->split_cmd);
        return held;
    }
    if (feedback.race_patch && !feedback.target_follow) {
        if (race_obscured(mask)) f->return_credit=f->boost_ready_s=0;
        line_output_t crossing;
        if (race_crossing(f,c,mask,feedback,dt,straight_duty,differential_only,&crossing))
            return crossing;
        if (race_obscured(mask)) mask=0;
    }
    float pace = measured ? 0.088f * f->speed_mm_s : f->recent_duty;
    float fast = clamp((pace - 25.0f) / 30.0f, 0.0f, 1.0f);
    float high_speed = clamp((pace - 40.0f) / 18.0f, 0.0f, 1.0f);
    float race = measured ? clamp((pace - 52.0f) / 21.0f, 0.0f, 1.0f) : 0;
    float high_setting = clamp(((float)straight_duty - 25.0f) / 44.0f, 0.0f, 1.0f);
    /* Wheel speed lags requested throttle on corner exit. Keep preview
       authority at intermediate pace instead of waiting for full speed. */
    if (measured) race = fmaxf(race, high_setting * clamp((pace-24)/30,0,1));
    float prepared = clamp((f->straight_s - 0.35f) / 0.85f, 0.0f, 1.0f);
    float early = fmaxf(prepared * fmaxf(fast, 0.45f * high_setting), f->preview_active ? 1.0f : 0.0f);
    float lookahead = 0.035f + 0.025f * fast + 0.015f * early + 0.020f * race;
    f->return_guard_s = fmaxf(0, f->return_guard_s - dt);
    f->rebound_s = fmaxf(0, f->rebound_s - dt);
    f->catch_s = fmaxf(0, f->catch_s - dt);
    f->reverse_catch_s = fmaxf(0, f->reverse_catch_s - dt);
    f->since_return_s = fminf(1, f->since_return_s + dt);
    float predicted = (f->offset + lookahead * f->derivative) * half_span;
    line_observation_t line = line_observe(c, mask, predicted, f->tracked);
    // At speed the model's 48 ms history can still contain the previous
    // sweep. Discard a late outward vote on an observed return or yaw overshoot.
    if (measured && f->speed_mm_s>650 && feedback.hint.mask) {
        int h=feedback.hint.direction;
        bool stale=f->raw_return_age<.025f && f->raw_return_pitch>0 &&
                   h==f->raw_return_side;
        bool enough=feedback.gyro_valid && f->gyro_trust>.5f &&
                    h*feedback.yaw_dps>f->speed_mm_s*.085f && fabsf(line.center)<2;
        if (stale || enough || h*f->trend_pitch_s < -3 || f->catch_s>0 || f->reverse_catch_s>0)
            feedback.hint=(line_hint_t){0};
    }
    line_hint_t hint = feedback.hint;
    bool hint_used = false;
    if (hint.mask && hint.direction && (f->tracked || f->loss_s > 0) &&
        raw_count && raw_masks[raw_count - 1] == hint.mask) {
        line_observation_t evidence = line_observe(c, hint.mask, predicted, true);
        float advance = hint.direction * (evidence.center - line.center);
        /* The learned observation can advance the delayed GPIO filter by one
           nearby change. The controller still confirms large or opposite jumps. */
        if (evidence.mask == hint.mask && line.mask && advance >= 0.45f && advance <= 1.25f &&
            fabsf(evidence.center - f->previous_line.center) <= 1.50f &&
            evidence.center * line.center >= -0.25f) {
            line = evidence;
            hint_used = true;
        }
    }
    /* A confirmed inward step changes the sign of the heading error before
       the filtered position crosses zero. Do not hold a stale large command. */
    f->sweep_age += dt;
    for (size_t i = 0; i < raw_count; ++i) {
        line_observation_t raw = line_observe(c, raw_masks[i], predicted, false);
        if (raw.mask != raw_masks[i]) {
            raw = (line_observation_t){0};
        }
        record_sweep(f, raw);
        record_raw_motion(f, raw, dt / raw_count);
    }
    if (measured && f->raw_stable && f->raw_return_pitch >= 0.5f &&
        f->raw_return_age < 0.012f && f->raw_return_side*f->steering > 0.16f &&
        fabsf(f->raw_stable_pitch) <= 2.0f)
        f->return_guard_s = 0.145f;
    if (feedback.course_locked) {
        line_output_t mapped = follow_course(f, c, line, feedback, dt, straight_duty, differential_only, measured);
        mapped.ai_used = hint_used;
        return mapped;
    }
    if (f->was_mapped) {
        f->was_mapped = false;
        f->path_valid = false;
        f->derivative = f->trend_pitch_s = 0;
        f->straight_mm = f->straight_s = f->preview_age = 0;
        f->reversal_energy = 0;
        if (!line.mask && f->map_blank_s > 0) {
            /* The map may bridge more than the normal 90 ms sweep TTL.
               Transfer only an edge corroborated by the last accepted line.
               Charge the whole blank to the original five-second budget. */
            float gap = f->map_blank_s;
            bool edge = f->tracked && f->sweep_confirmed && gap <= 0.14f &&
                f->sweep_age <= gap + 0.020f && fabsf(f->previous_line.center)>=1.5f &&
                f->sweep_pitch * f->previous_line.center > 0;
            if (edge) f->sweep_age = 0;
            else if (gap > sweep_valid_s) f->sweep_confirmed = false;
            f->missing_s = gap;
        } else f->map_blank_s = 0;
    }
    f->map_error_s=0;
    /* Use two consecutive raw hits to release an old turn. Do not wait for
       the slower vote, or push through the center into opposite lock. */
    bool stable_raw = raw_count && f->raw_stable && f->raw_candidate_samples >= 2 &&
                      raw_masks[raw_count - 1] == f->raw_stable;
    float return_strength = 0;
    float exit_speed = measured && feedback.odometry_valid ?
        fmaxf(race, high_speed * high_setting * 0.64f) : 0;
    if (exit_speed > 0 && stable_raw && f->tracked && f->loss_s == 0 &&
        f->raw_return_side * f->steering > 0 && f->raw_return_pitch >= 0.5f &&
        f->raw_return_age < 0.028f && f->raw_return_side * f->raw_stable_pitch >= -0.5f) {
        float proximity = clamp((2.25f - fabsf(f->raw_stable_pitch)) / 1.5f, 0, 1);
        return_strength = exit_speed * proximity * clamp(f->raw_return_pitch, 0, 1) *
                          clamp((0.028f - f->raw_return_age) / 0.012f, 0, 1);
    }
    float entry_lead = 0;
    if (race > 0 && f->tracked && f->loss_s == 0 &&
        f->raw_outward_pitch >= 0.50f && f->raw_step_age <= 0.025f &&
        raw_count && raw_masks[raw_count - 1] == f->raw_stable &&
        fabsf(f->raw_stable_pitch) >= 1.0f) {
        float side = copysignf(1.0f, f->raw_stable_pitch);
        bool ai_confirms = hint.mask == f->raw_stable && hint.direction * side > 0;
        line_observation_t evidence = line_observe(c, f->raw_stable, predicted, true);
        float advance = side * (evidence.center - line.center);
        bool clear_step = f->raw_outward_pitch >= 1.0f ||
                          (f->raw_outward_pitch >= 0.50f && fabsf(f->raw_stable_pitch) >= 1.5f);
        if ((ai_confirms || clear_step) &&
            evidence.mask && line.mask && advance >= 0 && advance <= 1.25f &&
            evidence.center * line.center >= 0 &&
            fabsf(evidence.center - f->previous_line.center) <= 1.50f) {
            line = evidence;
            entry_lead = race * (1.0f - 0.60f * f->raw_step_age / 0.025f);
            hint_used |= ai_confirms && !clear_step;
        }
    }
    line_output_t out = {.line = line, .steering = f->steering, .steering_target = f->steering,
                         .brake = true, .ai_used = hint_used};
    if (!line.mask) {
        f->return_credit=f->boost_ready_s=0;
        f->path_valid = false;
        /* A brief hole without a directional sweep is weaker evidence than the last accepted line. */
        bool sweep = f->sweep_confirmed && f->sweep_age <= sweep_valid_s;
        bool short_target = feedback.target_follow && measured && feedback.gyro_valid && feedback.odometry_valid;
        if ((high_speed > 0 || short_target) && f->tracked && !sweep && f->loss_s == 0 &&
            f->missing_s < (short_target ? .045f : .025f)) {
            f->missing_s += dt;
            f->derivative *= 0.040f / (0.040f + dt);
            set_wheels(&out, fminf(f->duty, straight_duty),
                       wheel_mix(c, f->wheel_steering, f->rear_assist));
            out.brake = straight_duty == 0;
            return out;
        }
        line_output_t lost = recover_line(f, c, out, dt_s, straight_duty, differential_only, race, feedback);
        f->loss_s += f->map_blank_s;
        f->map_blank_s = 0;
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
            float pending_mix=wheel_mix(c, f->wheel_steering, f->rear_assist);
            // A suspected jump bypasses apply_split. During a fast return,
            // do not restore the older, larger wheel mix while debouncing.
            if (feedback.unmapped_sprint && yaw_ok && !feedback.learned &&
                !feedback.map_blend && !feedback.pace_lock && !feedback.course_locked &&
                !feedback.course_assist && !f->patch_s && !f->rejoin_pending &&
                !f->catch_s && !f->rebound_s && !race_obscured(mask) &&
                stable_raw && f->raw_stable==line.mask && line.mask==mask &&
                fabsf(feedback.yaw_dps)>45 && line.center*feedback.yaw_dps<=0 &&
                f->previous_line.center*feedback.yaw_dps>0 &&
                pending_mix*feedback.yaw_dps>0) {
                float prior=f->split_cmd;
                if (prior*feedback.yaw_dps>0)
                    f->split_cmd=prior-clamp(prior,-10*dt,10*dt);
                pending_mix=copysignf(fminf(fabsf(pending_mix),fabsf(f->split_cmd)),prior);
                if (prior*feedback.yaw_dps<=0) pending_mix=0;
            }
            set_wheels(&out, fminf(f->duty, straight_duty),pending_mix);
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
                recover_line(f, c, out, dt_s, straight_duty, differential_only, race, feedback) : out;
        }
        if (required >= REACQUIRE_SAMPLES) {
            f->offset = measurement;
            f->derivative = 0.0f;
            f->turn_pressure = 0;
        }
        f->tracked = true;
        f->missing_s = 0;
        // Arm only on a confirmed optical return with residual rotation.
        // Capture the actual turn direction before clearing the loss timer.
        if (f->recovery_can_move && f->loss_s>=.050f && feedback.sprint &&
            feedback.race_patch && feedback.gyro_valid && feedback.odometry_valid &&
            measured && f->gyro_trust>.9f && f->speed_mm_s>580 &&
            fabsf(feedback.yaw_dps)>34 && feedback.yaw_dps*f->recovery_steer>0) {
            f->recenter_side=feedback.yaw_dps>0 ? 1 : -1;
            f->recenter_s=.235f;
        }
        if (f->recovery_can_move && f->loss_s >= 0.085f) {
            f->caught_side = f->recovery_steer > 0 ? 1 : -1;
            f->catch_yaw=feedback.gyro_valid ? f->caught_side*f->gyro_rate : 0;
            f->catch_s = differential_only && straight_duty>50 ? 0.190f : 0.145f;
            f->wheel_steering = f->rear_assist = 0;
        }
        f->loss_s = 0;
        if (f->recovery_can_move) {
            f->since_return_s = 0;
            f->return_guard_s = 0.19f;
        }
        f->recovery_can_move = false;
    }
    if (fabsf(line.center) <= 0.55f && fabsf(f->steering) < 0.13f && f->recent_duty >= 20.0f) {
        f->straight_s = fminf(1.2f, f->straight_s + dt);
    } else {
        f->straight_s = fmaxf(0.0f, f->straight_s - 3.0f * dt);
    }
    float prior_center = f->previous_line.center;
    f->previous_line = line;

    bool straight_seen = fabsf(line.center) <= 1.05f && fabsf(f->steering) < 0.28f;
    if (straight_seen) {
        f->preview_exit_s += dt;
        if (f->preview_exit_s >= 0.12f) {
            f->preview_turn = false;
        }
        f->turn_age = 0;
        if (c->track_preview_cm > 0) {
            f->straight_mm = fminf(10000.0f, f->straight_mm + feedback.traveled_mm);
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

    /* Keep a hysteresis window after real corner load, including visible
       but off-center exits. Fast outward scans can still interrupt it. */
    bool loaded_turn = fabsf(f->steering) >= 0.32f && fabsf(line.center) >= 1.35f;
    if (loaded_turn) f->exit_curve_s = fminf(0.18f, f->exit_curve_s + dt);
    else if (f->exit_curve_s >= 0.045f && fabsf(line.center) <= 1.25f) {
        f->exit_guard_s = 0.20f;
        f->exit_curve_s = 0;
    } else f->exit_curve_s = fmaxf(0, f->exit_curve_s - dt);
    f->exit_guard_s = fmaxf(0, f->exit_guard_s - dt);
    /* Demand earlier torque only on sustained motion, not a single step
       between the middle two sensors. Allow it during the post-loss speed hold. */
    float scan = stable_raw && feedback.odometry_valid && line.mask == f->raw_stable ?
        race * clamp((f->raw_outward_pitch - 0.50f) / 0.75f, 0, 1) *
        clamp((0.036f - f->raw_step_age) / 0.022f, 0, 1) *
        clamp((fabsf(line.center) - 0.85f) / 0.70f, 0, 1) : 0;
    bool confirmed_entry = entry_lead > 0 || (fabsf(line.center) >= 1.60f &&
        f->raw_outward_pitch >= 0.5f && f->raw_step_age < 0.035f);
    float near_center = clamp(1.0f - (fabsf(line.center) - 0.55f) / 1.25f, 0, 1);
    float calm = !measured || confirmed_entry ? 0 : high_speed * near_center;
    float exit_guard = f->exit_guard_s > 0 ? calm : 0;
    float guard = race * clamp(fmaxf(f->return_guard_s,f->rebound_s)/0.105f,0,1);
    /* Retain lateral velocity across quantised sensor transitions. */
    float observed_rate = clamp((line.center-prior_center)/dt,-95,95);
    if (f->rejoin_pending && f->rejoin_age == 0) f->trend_pitch_s = 0;
    else f->trend_pitch_s += dt/(0.046f+dt)*(observed_rate-f->trend_pitch_s);

    float smoothing = 0.001f * c->track_filter_ms * (1.0f - 0.23f * fast - 0.72f * high_speed);
    smoothing = fmaxf(smoothing, 0.006f * race + 0.013f * calm + 0.012f * exit_guard);
    float change = dt / (smoothing + dt) * (measurement - f->offset);
    f->offset += change;
    float slope = clamp(change / dt, -27.0f, 27.0f);
    if (high_speed > 0 && fabsf(line.center) <= 0.55f) {
        /* A genuine return toward the center must remain visible to D. */
        float returning_center = measured && fabsf(prior_center) >= 1.0f && f->exit_guard_s > 0 ? 0.65f : 0;
        slope *= 1.0f - (1.0f - returning_center) * high_speed;
    }
    float derivative_filter = 0.040f - 0.0105f * high_speed;
    if (measured && fabsf(line.center) <= 0.55f) {
        derivative_filter -= 0.017f * high_speed;
    }
    f->derivative += dt / (derivative_filter + dt) * (slope - f->derivative);
    float limit = c->track_steer_limit_pct * 0.01f;
    float tight_limit = c->track_tight_steer_pct * 0.01f;
    float center_deadband = 0.045f * fast + 0.015f * high_speed;
    float error = copysignf(fmaxf(0.0f, fabsf(f->offset) - center_deadband), f->offset);
    float kp = 0.001f * c->steer_kp_milli * (1.0f - 0.45f * high_speed);
    float kd = 0.001f * c->steer_kd_ms * (1.0f + 0.62f * high_speed);
    if(hot && line.width<=3 && line.mask==mask && !f->patch_s){
        exit_observe(f,line.center,dt);
        kp*=1-.14f*f->exit_gain;
        // Suppress D kick on an outward countersteer, add damping on return.
        kd*=1+(line.center*f->derivative>0?-.20f:.12f)*f->exit_gain;
    }
    float proportional_derivative = clamp(kp * error + kd * f->derivative, -limit, limit);
    float target = proportional_derivative;
    float yaw_ratio = measured ? f->wheel_delta_mm_s / fmaxf(f->speed_mm_s, 420.0f) : 0;
    f->axle_yaw += dt / (0.070f + dt) * (yaw_ratio - f->axle_yaw);
    /* Encoder imbalance alone is not chassis yaw. Couple it to a visible
       heading trend or recent corner load so a centered straight stays quiet. */
    float optical_yaw = f->axle_yaw * f->derivative < 0 ?
        clamp((fabsf(f->derivative) - 0.55f) / 2.5f, 0, 1) : 0;
    float yaw_correction = clamp(0.54f * f->axle_yaw, -0.055f, 0.055f);
    target -= calm * fmaxf(optical_yaw, 0.6f * exit_guard) * yaw_correction;
    /* Learn a small neutral trim from sustained straight travel. A short
       curve, correction reversal, or questionable encoder sample freezes it. */
    bool trim_allowed = measured && feedback.odometry_valid && !f->rejoin_pending &&
        !confirmed_entry && f->exit_guard_s == 0 && fabsf(line.center) <= 1.0f &&
        fabsf(f->derivative) < 1.15f && fabsf(f->steering) < 0.15f &&
        fabsf(f->axle_yaw) < 0.07f && fabsf(f->rear_assist) < 0.025f;
    if (trim_allowed) {
        f->bias_distance_mm = fminf(900, f->bias_distance_mm + feedback.traveled_mm);
        if (f->bias_distance_mm >= 450) {
            float drift = copysignf(fmaxf(0, fabsf(f->offset) - 0.048f), f->offset);
            float trim = clamp(0.34f * drift, -0.024f, 0.024f);
            f->straight_bias += dt / (1.85f + dt) * (trim - f->straight_bias);
        }
    } else f->bias_distance_mm = 0;
    /* The operator calibrated the center. A steering average also includes
       corner exit commands, so never learn it as a new neutral. Bound residual
       trim in microseconds rather than by the longer side's percentage. */
    float span = fabsf((float)(f->straight_bias > 0 ? c->steer_right_us : c->steer_left_us)
                       - settings_steer_center(c));
    float max_trim = fminf(0.024f, 12.0f / fmaxf(1.0f, span));
    f->straight_bias = clamp(f->straight_bias,-max_trim,max_trim);
    target += (measured ? clamp((2.6f-fabsf(line.center))/1.1f,0,1) : calm)*f->straight_bias;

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
    /* Project the observed lateral sweep over the distance traveled during
       the steering response. Bound the correction to the visible margin. */
    float mm_s = measured ? f->speed_mm_s : pace / 0.088f;
    float horizon = clamp(mm_s * lookahead, 35.0f, 118.0f) / fmaxf(mm_s, 420.0f);
    float lateral = direction * f->derivative * half_span;
    float projected = position + clamp(horizon * lateral, -1.55f, 1.30f);
    float approaching = clamp((projected - 1.30f) / 1.85f, 0, 1) *
                        clamp((position - 0.70f) / 1.40f, 0, 1);
    float entry = clamp((lateral - 3.0f) / 15.0f, 0, 1) *
                  clamp((position - 0.85f) / 1.45f, 0, 1);
    approaching = fmaxf(approaching, entry);
    float edge = clamp((position - 1.65f) / 1.55f, 0, 1);
    float returning = clamp((-lateral - 3.0f) / 14.0f, 0, 1);
    float demand = fmaxf(approaching, edge * (1.0f - returning));
    demand = fmaxf(demand, 0.64f * scan);
    if (fabsf(line.center) <= 0.55f || prior_center * line.center < -0.45f) {
        f->turn_pressure = fmaxf(0, f->turn_pressure - dt / 0.030f);
    }
    float pressure_filter = demand > f->turn_pressure ? 0.019f : 0.045f;
    f->turn_pressure += dt / (pressure_filter + dt) * (demand - f->turn_pressure);

    /* Ordinary corrections keep the saved fast steering limit. Confirmed
       outer travel can use the calibrated tight-turn range. */
    float ordinary = tight_limit * (1.0f - (1.0f - c->track_fast_steer_pct * 0.01f) * high_speed);
    float edge_authority = clamp((position-1.25f)/1.45f,0,1) * (1-returning);
    float fast_limit = ordinary + fmaxf(edge_authority, race*f->turn_pressure) * (tight_limit - ordinary);
    urgency = fmaxf(urgency, race * f->turn_pressure);
    target += urgency * (direction * fast_limit - target);
    float unwind = race * returning * (1.0f - clamp((projected - 0.65f) / 2.15f, 0, 1));
    target += unwind * (proportional_derivative - target);
    if (entry_lead > 0) {
        /* The raw transition is small, contiguous and already confirmed. Start
           turning while the filtered derivative and servo are still catching up. */
        float entry_steer = tight_limit * clamp(0.24f + 0.195f * position, 0.0f, 0.87f);
        float requested = entry_lead * entry_steer;
        target = direction * fmaxf(direction * target, requested);
        fast_limit = fmaxf(fast_limit, requested);
    }
    /* The linkage gives less steering to the right for the same command.
       Increase verified right turns, bounded by the calibrated endpoint. */
    float right_gain = 1.0f;
    if (measured && (!f->rejoin_pending || scan > 0) && direction > 0 && target > 0) {
        right_gain += (0.01f * c->track_right_steer_pct - 1.0f) * fast *
                      clamp((position - 1.20f) / 1.4f, 0, 1) *
                      clamp((f->turn_pressure - 0.18f) / 0.48f, 0, 1) * (1.0f - returning);
        target *= right_gain;
    }
    target = clamp(target, -fast_limit, fminf(tight_limit, fast_limit * right_gain));

    /* Give an emerging turn authority before reaching the last sensor.
       Reject isolated jitter and unwind as soon as the sweep reverses. */
    float launch = measured && stable_raw && !returning ?
        clamp((position-0.8f)/1.45f,0,1) * clamp((lateral-1.0f)/8.0f,0,1) : 0;
    if (launch > 0 && direction*target >= 0) {
        float demand_steer = tight_limit * launch * (direction > 0 ? 0.94f : 0.84f);
        target = direction * fmaxf(direction*target,demand_steer);
        urgency = fmaxf(urgency,launch);
    }
    /* Blend toward a continuous controller in the inner six channels.
       The old launch, pressure and sweep terms could all request full
       steering for the same one-pitch step, including the rebound. */
    float inner = clamp((3.15f-position)/1.65f,0,1);
    float velocity = clamp(f->trend_pitch_s,-22,22);
    float smooth_request = f->straight_bias + 0.001f*c->steer_kp_milli*0.88f*error +
        0.001f*c->steer_kd_ms*velocity*0.55f/half_span;
    float envelope = fminf(fast_limit,0.12f+0.15f*position+0.045f*position*position);
    smooth_request = clamp(smooth_request,-envelope,envelope);
    float blend = race*inner*(0.15f+0.80f*guard);
    target+=blend*(smooth_request-target);
    float outward_rate = direction*velocity;
    float release_now = race*clamp((-outward_rate-2.0f)/8.0f,0,1)*
                        clamp((3.30f-position)/1.5f,0,1);
    if (direction*f->steering>0) return_strength=fmaxf(return_strength,release_now);
    target += (direction*fast_limit-target)*0.25f*inner*race*
              clamp((position-0.6f)/0.8f,0,1)*clamp(outward_rate/6,0,1)*(1-guard);
    /* At speed, use the multi-sample lateral trend and measured speed
       instead of stacking a full servo impulse on top of rear assistance.
       Mechanical stops and the ordinary steering envelope still apply. */
    float transit = measured && !feedback.recording ? clamp((mm_s-610)/280,0,1) : 0;
    float vel = clamp(velocity,-15,15);
    if (position <= 0.55f && fabsf(vel)<6) transit = 0;
    float request = f->straight_bias + 0.001f*c->steer_kp_milli*error*1.2f +
                    0.001f*c->steer_kd_ms*vel/half_span;
    float cap = fminf(tight_limit,fast_limit+0.08f*clamp(position-1,0,1));
    request = clamp(request,-cap,cap);
    if (direction*request < 0 && position > 1.5f) request=0;
    /* The right linkage has lower mechanical gain. Blend the trend
       earlier there only when the configured right boost is enabled. */
    float weight = direction > 0 && c->track_right_steer_pct > 100 ? 0.95f : 0.75f;
    target += weight*transit*(request-target);
    float map_weight = feedback.course_assist ?
        0.68f * clamp((2.25f-position)/1.55f,0,1) * (1-returning) : 0;
    if (map_weight > 0 && feedback.course_steer*cue >= -0.25f) {
        float seed = clamp(feedback.course_steer,-tight_limit,tight_limit);
        target += map_weight * (seed-target);
    }
    float rear_cap = c->track_diff_assist_pct * 0.01f;
    /* Speed tunes authority continuously. Even a slow corner should use
       differential torque once the encoder pair is producing usable samples. */
    float fast_rear = clamp((mm_s - c->track_diff_start_mm_s) / 160.0f, 0, 1);
    float rear_gain = differential_only && rear_cap > 0 && measured ?
        (0.80f + 0.20f * fast_rear) * clamp(f->odometry_s / 0.060f, 0, 1) : 0;
    bool rear_feedback = measured && feedback.odometry_valid;
    float wheel_ratio = rear_feedback ? direction * f->wheel_delta_mm_s /
        fmaxf(400.0f, f->speed_mm_s + 0.5f * fabsf(f->wheel_delta_mm_s)) : 0;
    float turn_entry = clamp((projected - 1.08f) / 1.60f, 0, 1) *
                       clamp((lateral - 2.0f) / 9.0f, 0, 1);
    float rear_demand = fmaxf(f->turn_pressure, fmaxf(approaching, turn_entry)) *
        clamp((position - 0.70f) / 1.20f, 0, 1) * (1.0f - 0.84f * returning) *
        clamp((direction * target - 0.09f) / 0.24f, 0, 1) *
        clamp((direction * f->steering + 0.16f) / 0.16f, 0, 1);
    float entry_split = entry_lead * clamp(0.51f + 0.25f * (position - 1.0f), 0, 1) *
        clamp((direction * f->steering + 0.19f) / 0.19f, 0, 1) * (1.0f - returning);
    float sustained = clamp((position - 0.70f) / 1.5f, 0, 1) *
        clamp((direction * target - 0.08f) / 0.32f, 0, 1) *
        clamp((direction * f->steering + 0.12f) / 0.19f, 0, 1) * (1 - returning);
    rear_demand = fmaxf(launch, rear_demand);
    rear_demand = fmaxf(sustained, fmaxf(rear_demand, entry_split));
    rear_demand = fmaxf(rear_demand, 0.84f * scan * clamp((direction * f->steering + 0.10f) / 0.22f, 0, 1));
    rear_demand *= 1.0f - race*inner*(0.42f*guard);
    float rear_reference = rear_cap * fminf(1.0f, rear_demand * (1.0f + 0.65f * (right_gain - 1.0f)));
    /* Use the rear motors while the servo is still moving into the turn.
       Correct only a bounded part of the measured wheel-speed error. */
    float servo_gap = clamp(direction * (target - f->steering) / 0.55f, 0, 1);
    float rear_split = rear_reference * (0.82f + 0.18f * servo_gap);
    if (rear_feedback) {
        rear_split += 0.46f * clamp(rear_reference - wheel_ratio, -0.18f, 0.20f) *
                      clamp(2.5f * rear_demand, 0, 1);
    }
    rear_split = clamp(rear_split, 0, rear_cap);
    /* Once a matching rear speed difference is established, unload a
       small amount of front steering. Continuing outward keeps more lock. */
    float rear_support = clamp(direction * f->rear_assist / 0.17f, 0, 1) *
                         clamp((wheel_ratio - 0.035f) / 0.16f, 0, 1);
    if (direction * target > 0) {
        float supported = fmaxf(rear_support, clamp(direction * f->rear_assist / 0.12f, 0, 1) * sustained);
        target *= 1.0f - rear_gain * supported * (0.12f + 0.10f * returning) * (1-edge_authority);
    }

    /* Release the turn while the line is still approaching the middle.
       Require an observation past the center before asking for reverse lock. */
    if (return_strength > 0 && target * f->steering > 0) {
        target *= 1.0f - 0.85f * return_strength;
    }
    /* On a verified return, lose servo lock faster than we build it.
       In the central pair reduce the D kick from quantised half-pitch
       toggles. A new outward step or a real turn immediately overrides it. */
    bool middle = stable_raw && fabsf(f->raw_stable_pitch) <= 0.55f &&
                  fabsf(line.center) <= 0.55f && !confirmed_entry;
    float settle = middle ? exit_speed * clamp(1.0f - f->turn_pressure, 0, 1) : 0;
    target -= settle * 0.28f * (target - f->straight_bias);
    /* Until both encoders have a speed estimate, avoid doubling the
       same impulse via edge urgency and derivative feed-forward. */
    if (!measured && high_speed>0 && differential_only) {
        float p=(float)c->steer_kp_milli/1500.0f;
        // With no wheel speed, lean on the current majority observation
        // rather than magnifying delayed derivative steps at the outside edge.
        float d=(float)c->steer_kd_ms/8500.0f;
        float optical=error+.60f*(line.center/half_span-error);
        float request=clamp(p*optical+d*f->trend_pitch_s,-fast_limit,fast_limit);
        target+=high_speed*(request-target);
    }
    bool unwinding = f->steering * target < 0;
    f->recent_turn_s += dt;
    f->reversal_energy = fmaxf(0, f->reversal_energy - 2.4f * dt);
    int8_t servo_side = fabsf(target) >= 0.10f ? (target > 0 ? 1 : -1) : 0;
    if (servo_side && servo_side != f->actuator_side) {
        if (f->actuator_side && f->recent_turn_s < 0.30f && near_center > 0.40f) {
            f->reversal_energy = fminf(2.6f, f->reversal_energy + 0.95f);
        }
        f->actuator_side = servo_side;
        f->recent_turn_s = 0;
    }
    int8_t axle_side = fabsf(f->axle_yaw) >= 0.065f ? (f->axle_yaw > 0 ? 1 : -1) : 0;
    if (axle_side && axle_side != f->axle_side) {
        if (f->axle_side && near_center > 0.55f && f->recent_turn_s < 0.21f)
            f->reversal_energy = fminf(2.6f, f->reversal_energy + 0.30f);
        f->axle_side = axle_side;
    }
    float damping = calm * clamp((f->reversal_energy - 0.30f) / 1.20f, 0, 1);
    target *= 1.0f - 0.47f * damping;
    if (unwinding && exit_guard > 0 && fabsf(line.center) <= 1.05f) {
        target = clamp(target, -0.065f, 0.065f);
    }
    if (high_speed > 0 && unwinding &&
        (fabsf(line.center) <= 0.55f || (race > 0 && line.center * f->steering > 0))) {
        target = 0;
    }
    /* Damping based on distance from center, shared by AI and classic.
       Outward motion past the inner channels restores full turn authority. */
    float center_weight = clamp((1.55f-fabsf(line.center))/1.0f,0,1);
    float settled_center = center_weight * (1-clamp((fabsf(velocity)-4)/9,0,1));
    target += settled_center * (0.48f+0.25f*high_speed) * (f->straight_bias-target);
    float catch_weight = clamp(f->catch_s / 0.070f,0,1);
    if (catch_weight > 0 && f->caught_side * target > 0) {
        float away = clamp((f->caught_side*velocity-3)/7,0,1);
        target *= 1-0.85f*catch_weight*(1-away);
    }
    if (guard>0 && f->caught_side*target < 0 && fabsf(line.center)<2.5f) {
        float max_reverse = 0.12f+0.22f*fabsf(line.center);
        target += guard*(clamp(target,-max_reverse,max_reverse)-target);
    }
    float step = dt * c->track_steer_rate * 0.01f;
    step *= 1.0f + 0.70f * high_speed + urgency * (0.70f + 0.45f * fast + 0.25f * early + 0.50f * race);
    if (direction * f->steering > direction * target) {
        step *= 1.0f + 0.55f * unwind;
    } else {
        step *= (1.0f + 1.05f * entry_lead) * (1.0f + 0.65f * (right_gain - 1.0f));
    }
    step *= 1.0f - 0.36f * damping;
    if (return_strength > 0 && target * f->steering <= 0) target = 0;
    if (guard > 0 && fabsf(f->steering)>fabsf(target) && target*f->steering>=0)
        step *= 1.0f+guard;
    float release = return_strength;
    if (middle && fabsf(f->steering) > fabsf(target)) {
        release = fmaxf(release, exit_speed * 0.60f);
    }
    step *= 1.0f + 0.85f * release + 0.48f * scan;
    if (measured && !feedback.course_locked && mm_s>750 && position<=1.05f &&
        (return_strength>.12f || (fabsf(f->steering)>.16f && f->steering*velocity<-1.0f)))
        f->exit_damping_s=.120f;
    axle_plan_t plan = allocate_turn(f,c,line,feedback,dt,differential_only,measured,straight_duty);
    // The axle allocator must not erase the 1 ms observer's confirmed
    // entry and release. Preserve the early target, not an instantaneous
    // physical steering jump; final slew, angle and speed limits still apply.
    if (plan.blend>0 && entry_lead>0 && !return_strength && !guard && !returning) {
        float onset=clamp((position-1.f)*.18f+.39f,0,.54f)*entry_lead;
        if (feedback.gyro_valid && c->imu_gain_pct)
            onset*=1-clamp((direction*feedback.yaw_dps-30)/45,0,1);
        if (direction*plan.front>=0) plan.front=direction*fminf(tight_limit,fmaxf(direction*plan.front,onset));
    }
    if (plan.blend>0 && return_strength>0) {
        if (plan.front*f->raw_return_side>0) plan.front*=1-.88f*return_strength;
        if (plan.rear*f->raw_return_side>0) plan.rear*=1-return_strength;
    }
    target += plan.blend*(plan.front-target);
    /* Keep the free-run observer and servo dynamics live. Map control owns
       centered arcs, with bounded corrections and a continuous optical veto.
       A missing line still goes through the normal recovery/stop path. */
    float route=0;
    bool grip=feedback.sprint && feedback.gyro_valid && f->gyro_trust>.9f &&
        differential_only && measured && feedback.odometry_valid && !feedback.recording &&
        c->track_diff_assist_pct && straight_duty>=80 && mm_s>580;
    bool mapped_grip=grip && feedback.pace_lock && isfinite(feedback.road_dps);
    if (feedback.map_blend>0 && (!feedback.learned || grip) && measured && !f->rejoin_pending && !f->catch_s &&
        (!feedback.pace_lock || mapped_grip)) {
        float offset=fabsf(line.center);
        float agree=clamp((2.15f-offset)/1.50f,0,1);
        float conflict=feedback.course_steer*line.center<0 ?
            clamp((offset-.50f)/.90f,0,1) : 0;
        float rate=clamp((fabsf(f->trend_pitch_s)-6)/13,0,1);
        route=feedback.map_blend*agree*(1-conflict)*(1-.82f*rate)*(1-.82f*return_strength);
        float curve=clamp(fabsf(feedback.course_curvature)/.13f,0,1);
        float mapped=feedback.course_steer + (.86f-.44f*curve)*target;
        float delta=clamp(mapped-target,-.32f,.32f);
        target=clamp(target+route*delta,-tight_limit,tight_limit);
    }
    // Both modes: remove residual rotation on exit, not on a live arc.
    if (!mapped_grip && feedback.gyro_valid && measured && !feedback.recording && !confirmed_entry && !f->rejoin_pending) {
        float yaw_rate=feedback.yaw_dps;
        float excess=clamp((fabsf(yaw_rate)-9)/65,0,1);
        float quiet=clamp((1.15f-position)/.70f,0,1)*(1-route);
        float unwind=clamp(-velocity*copysignf(1,yaw_rate)/8,0,1);
        float damp=.01f*c->imu_gain_pct*f->gyro_trust*clamp((mm_s-610)/280,0,1)*quiet*excess*(.04f+.05f*unwind);
        target=clamp(target-copysignf(damp,yaw_rate),-tight_limit,tight_limit);
    }
    // At high speed the axle allocator has full authority, so apply
    // the exit damping here, after blending, to both steering and split.
    f->exit_s=fmaxf(0,f->exit_s-dt);
    if (!grip) {
        f->arc_s=f->exit_s=0;
        f->arc_side=0;
    } else {
        float x=line.center, rate=feedback.yaw_dps;
        int sign=rate>=0 ? 1:-1;
        if (fabsf(rate)>35 && sign*x>=.85f && sign*f->steering>.12f) {
            if (sign!=f->arc_side) f->arc_s=0;
            f->arc_side=sign;
            f->arc_s=fminf(.15f,f->arc_s+dt);
        } else f->arc_s=fmaxf(0,f->arc_s-.40f*dt);
        // Unwind before the sensor centre crosses the line. Only act
        // on inward motion following a sustained turn, not a new bend.
        float closing=-f->arc_side*velocity;
        float predicted=f->arc_side*x-.063f*closing;
        bool approaching=f->arc_side*x>0 && closing>4 && predicted<.70f &&
            f->arc_side*rate>28 && !confirmed_entry &&
            (!(mapped_grip || feedback.learned) || fabsf(feedback.course_curvature)<.09f);
        if (f->arc_s>=.035f && (approaching || fabsf(x)<=1.05f) &&
            (f->arc_side*velocity<-2 || fabsf(rate)<26)) {
            f->exit_s=.285f;
            f->arc_s=0;
        }
        // On an exit the line can cross the middle before the chassis
        // unwinds. Reduce the next reversal while it is already rotating
        // back. Keep edge authority and distinct upcoming turns.
        float center=clamp((2.25f-fabsf(x))/1.35f,0,1);
        float release=clamp(f->exit_s/.105f,0,1);
        float ref=mapped_grip ? feedback.road_dps : 0;
        float forecast=rate+clamp(.050f*f->yaw_slope,-26,26);
        float error=rate-ref;
        if (release>0) error+=release*(forecast-rate);
        float active=mapped_grip ? fmaxf(release,clamp(feedback.map_blend/.78f,0,1)) : release;
        float w=center*active*clamp((mm_s-580)/250,0,1);
        // The first opposite shoulder after a bend is often overshoot.
        // Ignore its transient entry flag only inside the centre four sensors.
        bool crossing=release>0 && f->arc_side*x<0 && fabsf(x)<=1.05f &&
            f->exit_s>.130f && (!mapped_grip || fabsf(feedback.course_curvature)<.09f);
        if ((confirmed_entry && !crossing) || fabsf(x)>=2.25f) w=0;
        if (f->rebound_s && !release) w=0;
        if (w>0) {
            float trim=clamp(-.00145f*error,-.090f,.090f)*clamp(.01f*c->imu_gain_pct,0,1);
            float feed=mapped_grip ? .83f*feedback.course_steer : 0;
            if (feedback.learned && feedback.map_blend>0)
                feed=feedback.map_blend*feedback.course_steer;
            float aim=feed+trim+clamp(.060f*x,-.085f,.085f)+f->straight_bias;
            // Keep small countersteer while rotation persists, then
            // let the car settle instead of snapping across the centre.
            target+=w*.86f*(aim-target);
            target=clamp(target,-tight_limit,tight_limit);
            plan.rear+=w*(clamp(.68f*feedback.course_curvature+.26f*trim,-rear_cap,rear_cap)-plan.rear);
            out.route_weight=w*feedback.map_blend;
            route*=1-w;
        }
        // A reversal while the nose is already moving inward otherwise
        // produces a second large split request before the servo settles.
        if (release>0 && fabsf(x)<2.35f && (!confirmed_entry || crossing) && !f->rejoin_pending &&
            (!mapped_grip || fabsf(feedback.course_curvature)<.10f)) {
            float mid=clamp((2.35f-fabsf(x))/1.45f,0,1);
            float braking=clamp((fabsf(forecast)-15)/55,0,1);
            float soft=release*mid*(.24f+.46f*braking);
            if (target*forecast>0 || target*x<0) target*=1-soft;
            if (plan.rear*forecast>0 || plan.rear*x<0) plan.rear*=1-soft;
        }
    }
    // On a long bend the line may move inwards by one probe, then
    // stay on the same shoulder as yaw decays. That is not a true exit.
    // Keep a small amount of turn only while optics and gyro agree.
    if (grip && feedback.race_patch && mm_s>820 && !feedback.race_tail &&
        dt_s>0 && dt_s<=.020f && !feedback.pace_lock && !feedback.learned &&
        !feedback.course_assist && !feedback.map_blend && !f->patch_s &&
        !f->rejoin_pending && !f->catch_s && !f->rebound_s && !f->recenter_s &&
        !f->sway_s && !f->yaw_flip_s && !f->weave_count &&
        (f->arc_s>=.035f || f->exit_s>.055f) && stable_raw &&
        line.mask==mask && f->raw_stable==mask && line.width<=3 &&
        f->arc_side*line.center>=.95f && f->arc_side*line.center<=2.55f &&
        !confirmed_entry) {
        float side=f->arc_side;
        float yaw=side*feedback.yaw_dps;
        float slope=side*f->yaw_slope;
        float forecast=yaw+clamp(.045f*slope,-18,12);
        float projected_side=side*(line.center+.055f*velocity);
        float shoulder=clamp((projected_side-.45f)/.60f,0,1);
        float confidence=shoulder*clamp((yaw-14)/20,0,1)*clamp((mm_s-820)/150,0,1);
        // Allow prompt unwind, but avoid a large reverse pulse from D
        // when the projected line is still outside the centre pair.
        if (side*target<-.055f)
            target+=confidence*(-side*.055f-target);
        if (!f->raw_return_pitch && !return_strength && fabsf(line.center)<=2.05f) {
            float steady=clamp((side*velocity+3.5f)/3.0f,0,1);
            float weight=confidence*steady*clamp((.068f*mm_s-forecast)/34,0,1)*
                clamp((65-slope)/135,0,1);
            float floor=fminf(tight_limit,.090f+.040f*fabsf(line.center));
            if (side*target<floor) target+=weight*(side*floor-target);
            float split=fminf(rear_cap,.065f+.025f*fabsf(line.center));
            if (side*plan.rear<split) plan.rear+=weight*(side*split-plan.rear);
        }
    }
    // At speed, release a correction already supplied by chassis yaw.
    // Leave countersteering and the outer probes free. Do this after
    // axle allocation so the differential cannot reapply the same kick.
    float unload=0;
    bool yaw_control=grip && yaw_ok && line.mask && !f->rejoin_pending && !f->patch_s;
    if (yaw_control && f->yaw_flip_s>0 && !f->catch_s && !f->rebound_s) {
        float rate=feedback.yaw_dps;
        float side=copysignf(1,rate);
        float forecast=side*(rate+clamp(.038f*f->yaw_slope,-24,24));
        float returning=clamp((3-side*f->trend_pitch_s)/8,0,1);
        float band=clamp((2.85f-fabsf(line.center))/1.35f,0,1);
        float weight=clamp(f->yaw_flip_s/.12f,0,1)*band*
            clamp((forecast-22)/48,0,1)*clamp((fabsf(rate)-15)/25,0,1);
        unload=weight*(.40f+.60f*returning);
        if (target*side>0) target*=1-.58f*unload;
        if (plan.rear*side>0) plan.rear*=1-.70f*unload;
        if (f->steering*side>0 && fabsf(target)<fabsf(f->steering))
            step*=1+.40f*unload;
    }
    // When alternating yaw is confirmed, limit the actuator kick at
    // mid-bar only. Release on an edge or a distinct upcoming bend.
    if (yaw_control && f->sway_s>0) {
        float mid=clamp((2.75f-fabsf(line.center))/1.50f,0,1);
        float attenuation=mid*clamp(f->sway_s/.045f,0,1);
        if (target*feedback.yaw_dps>0) target*=1-.28f*attenuation;
        if (plan.rear*feedback.yaw_dps>0) plan.rear*=1-.30f*attenuation;
    }
    // Bound the first opposite command after a confirmed return. At
    // centre, wait for yaw to unwind. Release on a real shoulder or
    // a different upcoming curve. Do not alter the lost-line controller.
    float return_limit=0;
    if (f->recenter_s>0 && grip && line.mask && !feedback.recording) {
        float side=f->recenter_side;
        float yaw=side*feedback.yaw_dps;
        bool next_turn=(mapped_grip || feedback.learned) &&
            feedback.map_blend>.10f && side*feedback.course_curvature<-.08f;
        if (yaw<8 || next_turn || side*line.center<=-2.45f) {
            f->recenter_s=0;
        } else {
            float across=clamp((1.55f-side*line.center)/1.30f,0,1);
            float edge=clamp((2.45f-fabsf(line.center))/1.15f,0,1);
            return_limit=across*edge*clamp((yaw-8)/32,0,1)*clamp(f->recenter_s/.055f,0,1);
            if (target*side<0) {
                float max_opposite=.105f+.075f*fabsf(line.center);
                target+=return_limit*(clamp(target,-max_opposite,max_opposite)-target);
            }
            if (plan.rear*side<0) plan.rear*=1-.60f*return_limit;
        }
    }
    // In a free sprint a single centre-to-adjacent step can request
    // entry lead and rear torque together. Suppress only the transient
    // above the established bias. Do not hold a command on release.
    bool free_run=feedback.unmapped_sprint && yaw_control && !feedback.learned &&
        !feedback.map_blend && !feedback.course_locked && !feedback.course_assist &&
        !feedback.pace_lock && !f->catch_s && !f->rebound_s && !f->patch_active &&
        !f->missing_s && !race_obscured(mask) && line.mask==mask && line.width<=3;
    if (free_run) {
        float x=line.center, rate=feedback.yaw_dps;
        float speed_gain=clamp((mm_s-720)/200,0,1);
        float centre=clamp((1.45f-fabsf(x))/.45f,0,1);
        float quiet=centre*speed_gain*clamp((38-fabsf(rate))/22,0,1)*
            clamp((1.4f-fabsf(f->path_slow))/.45f,0,1);
        if (quiet>0 && !f->exit_s && !f->recenter_s && !return_strength) {
            float bias=clamp(f->straight_bias,-.06f,.06f);
            float transient=clamp(fabsf(x-f->path_slow)/.55f,0,1);
            float front=.145f-.085f*transient;
            float rear=.115f-.075f*transient;
            if ((target-bias)*x>=0)
                target+=quiet*(clamp(target,bias-front,bias+front)-target);
            if (plan.rear*x>=0)
                plan.rear+=quiet*(clamp(plan.rear,-rear,rear)-plan.rear);
        }
        // On a hot arc the gyro can reach the nominal rate before the
        // optical edge starts to move inwards. Anticipate only rising
        // rotation. Never add opposite lock or weaken a fresh outward sweep.
        float side=copysignf(1,rate);
        float forecast=fabsf(rate)+clamp(.042f*side*f->yaw_slope,0,22);
        float excess=clamp((forecast-.073f*mm_s)/32,0,1);
        float settled=clamp((9-side*f->trend_pitch_s)/8,0,1);
        float release=speed_gain*excess*settled*clamp((fabsf(rate)-54)/24,0,1);
        if (release>0 && side*x>0) {
            if (side*target>0) target*=1-.40f*release;
            if (side*plan.rear>0) plan.rear*=1-.48f*release;
        }
    }
    if(f->exit_gain>0){
        float g=f->exit_gain,s=f->exit_dir;
        float rate=s*f->gyro_rate;
        // Reduce only existing requests. No autonomous opposite lock.
        float unloading=g*clamp((fabsf(rate)+clamp(.045f*s*f->yaw_slope,0,20)-48)/34,0,1);
        if(target*f->gyro_rate>0){
            target*=1-.36f*unloading;
            if(fabsf(target)<fabsf(f->steering))step*=1+.35f*unloading;
        }
        if(s*target<0 && rate>15){
            float ramp=clamp((f->exit_reverse-.020f)/.115f,0,1);
            float bound=.16f+.064f*fabsf(line.center)+.42f*ramp;
            target+=g*(clamp(target,-bound,bound)-target);
            f->exit_split_cap=.06f+.045f*fabsf(line.center)+.13f*ramp;
        }else if(fabsf(line.center)<1.55f || unloading>.05f){
            f->exit_split_cap=.075f+.052f*fabsf(line.center);
        }
    }
    out.route_weight=fmaxf(out.route_weight,route);
    if (plan.blend>0 && fabsf(target)<fabsf(f->steering))
        step = fmaxf(step, dt*.01f*c->track_steer_rate*2.5f*plan.blend);
    f->steering += clamp(target - f->steering, -step, step);
    out.steering_target = target;

    /* Arm each reduction tier only after sustained displacement. Release
       through the same tiers with a lower threshold and longer hold. */
    const float enter[3] = {1.30f, 1.90f, 2.70f};
    const float leave[3] = {0.85f, 1.35f, 2.05f};
    const float hold[3] = {0.050f, 0.070f, 0.090f};
    const float ratio[4] = {1.0f, 0.90f, 0.78f, recovery_ratio};
    unsigned level = 0;
    float deviation = fabsf(line.center);
    if (deviation >= 0.95f) {
        deviation += race * 0.55f * clamp(projected - position, 0, 1.0f);
    }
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
    if (feedback.recording) {
        /* A measurement lap has one fixed target. Loss recovery stays active. */
        duty_target = straight;
    } else if (!differential_only) {
        float corner = fminf(straight, c->track_corner_duty);
        duty_target = fmaxf(corner, straight * ratio[level]);
    } else if (c->track_preview_cm > 0 && (f->preview_active || f->preview_turn)) {
        f->preview_age += dt;
        /* One reserve per straight. A delayed bend must not toggle the
           speed limit on each 1.0/1.5 pitch transition after the timeout. */
        float relief = clamp((f->preview_age-0.55f)/0.60f,0,1);
        float reduced = c->track_preview_pct * 0.01f;
        duty_target = straight*(reduced+(1-reduced)*relief);
        f->preview_reducing = duty_target < straight - 0.01f;
    } else {
        f->preview_age = 0;
    }
    f->correction_age += dt;
    if (f->correction_age > correction_window_s && !f->rejoin_pending) {
        f->weave_count = 0;
    }
    if (straight >= 55 && high_speed > 0.5f && fabsf(line.center) >= 1.0f) {
        int side = line.center > 0 ? 1 : -1;
        if (side != f->correction_side) {
            if (f->correction_side && f->correction_age <= correction_window_s &&
                side * f->steering < -0.10f && f->weave_count < 2) {
                ++f->weave_count;
                f->rejoin_pending = true;
                f->rejoin_boost = true;
                f->return_credit=f->rejoin_stable_s = f->rejoin_age = 0;
            }
            f->correction_age = 0;
            f->correction_side = (int8_t)side;
        }
    }

    if (damping > 0.45f && f->reversal_energy > 1.20f) duty_target = fminf(duty_target, straight * 0.65f);
    // 1.6.45 full-throttle traces: the old 65% blind-search target
    // persisted for ~0.5 s after reacquisition. Never accelerate blind.
    bool race100=feedback.exit100 && feedback.unmapped_sprint && feedback.race_patch &&
        feedback.sprint && straight_duty==100 && differential_only && !feedback.recording &&
        c->track_diff_assist_pct && feedback.gyro_valid && feedback.odometry_valid &&
        dt_s>0 && dt_s<=.010f && !feedback.map_blend && !feedback.course_assist &&
        !feedback.course_locked && !feedback.pace_lock;
    bool reacquired=race100 && grip && f->rejoin_boost && line.mask && line.mask==mask &&
        stable_raw && f->raw_stable==mask && line.width<=3 && !f->weave_count &&
        !f->patch_active && !f->patch_s && !f->missing_s && !f->rebound_s &&
        !f->reverse_catch_s && !f->sway_s && !f->preview_reducing &&
        damping<.28f && fabsf(feedback.yaw_dps)<94 && fabsf(f->yaw_slope)<390 &&
        fabsf(line.center)<=3.05f && f->trend_pitch_s*line.center<12 &&
        (fabsf(feedback.yaw_dps)<32 || feedback.yaw_dps*line.center>=0) &&
        feedback.traveled_mm>0;
    bool arc_accel=reacquired && f->rejoin_age>=.055f && !f->catch_s &&
        fabsf(line.center)<=2.55f && fabsf(feedback.yaw_dps)<80 &&
        fabsf(f->trend_pitch_s)<8 && fabsf(f->steering)<.62f;
    if (f->rejoin_pending) {
        bool settled = fabsf(line.center) <= 0.55f && fabsf(f->derivative) <= 1.65f &&
                       fabsf(f->steering) <= 0.24f;
        /* A center flicker must not restart an entire stable interval.
           Clear the credit on a real deviation, reversal, or renewed loss. */
        bool near = measured && feedback.odometry_valid && fabsf(line.center) <= 1.0f && fabsf(f->steering) <= 0.18f &&
                    !confirmed_entry && fabsf(f->derivative) < 2.2f && damping < 0.35f;
        f->rejoin_age += dt;
        bool controlled = position <= 1.15f && lateral < 4 && damping < 0.45f;
        float credit = settled || near ? 1.0f : controlled ? 0.70f : -0.65f;
        if (position>=0.95f && position>fabsf(prior_center)+0.25f)
            credit=-1.0f;
        f->rejoin_stable_s = position>=1.50f ? 0 :
            fmaxf(0, f->rejoin_stable_s + dt * credit);
        // Require a continuous stable return; reject a fast pass through centre.
        bool clean_return=grip && !confirmed_entry && !f->rebound_s && !f->catch_s &&
            position<=.85f && fabsf(f->trend_pitch_s)<4.5f && fabsf(f->steering)<.20f &&
            fabsf(feedback.yaw_dps)<25 && fabsf(f->yaw_slope)<230 && damping<.22f;
        f->return_credit=clean_return ? fminf(.12f,f->return_credit+dt):0;
        float hold = 0.001f * c->track_loss_ms;
        if (f->weave_count>=2) hold=fmaxf(hold,0.40f);
        float progress = fmaxf(f->rejoin_age / hold, f->rejoin_stable_s / fminf(hold,0.12f));
        if (differential_only && straight>=60 && !feedback.recording) {
            /* A single crossing at high lateral velocity is not an exit.
               Allow clean tracking through a sustained curve as well. */
            bool stable = position<=1.15f && fabsf(f->trend_pitch_s)<6 && fabsf(f->steering)<.26f;
            f->center_credit = clamp(f->center_credit + (stable ? dt : -dt*1.5f),0,.10f);
            float ready = fmaxf(f->center_credit/.085f,clamp((f->rejoin_age-.25f)/.26f,0,1));
            progress = fminf(progress,ready);
        }
        // A returning line on a steady arc need not wait for zero yaw.
        // Only credit visible, inward or stable tracking with consistent
        // wheel and body rotation. Keep the full hold on a second swing.
        bool arc_return=grip && feedback.odometry_valid && !f->weave_count &&
            !f->rebound_s && !f->reverse_catch_s && !f->preview_reducing &&
            position<=1.55f && fabsf(f->trend_pitch_s)<5.5f &&
            fabsf(feedback.yaw_dps)<100 && fabsf(f->yaw_slope)<300 &&
            fabsf(2.70526f*feedback.yaw_dps-f->wheel_delta_mm_s)<.085f*mm_s &&
            (fabsf(feedback.yaw_dps)<24 ||
                (feedback.yaw_dps*line.center>=0 && (!mapped_grip ||
                 fabsf(feedback.yaw_dps-feedback.road_dps)<30)));
        if (arc_return && f->rejoin_age>=.045f && f->duty>=straight*.80f)
            progress=fmaxf(progress,.55f);
        if (f->return_credit>=.060f && f->weave_count<2) progress=1;
        // Stop the post-loss ramp from pulling PWM down after the line
        // has returned and the chassis is already pointing straight.
        if (clean_return && !f->weave_count && !f->preview_reducing &&
            f->return_credit>=.025f && fabsf(f->wheel_delta_mm_s)<.085f*mm_s) {
            float keep=clamp((f->duty/straight-recovery_ratio)/.35f,0,1);
            progress=fmaxf(progress,fminf(.99f,keep));
        }
        // Preserve up to 80 percent once visible, without bypassing
        // damping, preview or weave limits. Increase only after confirmation.
        if (reacquired){
            float cap=arc_accel ? (position<=1.55f ? 90.f : 80.f) : fminf(80,f->duty);
            progress=fmaxf(progress,clamp((cap-65.f)/35.f,0,.75f));
        }
        f->rejoin_pending = progress < 1;
        if (f->rejoin_pending && !f->weave_count)
            duty_target = fminf(duty_target, straight * (recovery_ratio + 0.35f*progress));
        if (!f->rejoin_pending) {
            f->weave_count = 0;
            f->correction_side = 0;
        }
    }
    if (f->weave_count) {
        duty_target = fminf(duty_target, straight * (f->weave_count == 1 ? 0.90f : recovery_ratio));
    }
    bool free_sprint=grip && feedback.race_patch && !feedback.race_tail &&
        !feedback.pace_lock && !feedback.course_assist && !feedback.map_blend &&
        !feedback.learned && !f->patch_s && !f->patch_active && !f->rejoin_pending &&
        !f->rebound_s && !f->catch_s && !f->reverse_catch_s &&
        dt_s>0 && dt_s<=.020f && feedback.traveled_mm>0 && stable_raw &&
        line.mask==mask && f->raw_stable==mask && line.width<=3;
    // 96% was the cleanest observed two-lap run. Use that ceiling
    // only for loaded fast bends, retaining the full straight request.
    if (free_sprint && straight>96 && mm_s>990 && !f->weave_count &&
        fabsf(line.center)>=1.5f && f->steering*line.center>0 &&
        (fabsf(f->steering)>.26f || fabsf(feedback.yaw_dps)>55)) {
        float load=clamp((fabsf(line.center)-1.25f)/.75f,0,1);
        duty_target=fminf(duty_target,straight-(straight-96)*load);
    }
    // A second physical yaw reversal in quick succession marks a weave.
    // Allow a short, slew-limited 10% reduction only on a confirmed weave.
    if (yaw_control && f->sway_s>0)
        duty_target=fminf(duty_target,straight*(1-.10f*clamp(f->sway_s/.080f,0,1)));
    if (!f->rejoin_pending && !f->rejoin_boost) f->return_credit=0;
    if (f->pace_carry && (!mapped_grip || f->weave_count || f->rebound_s || !f->rejoin_pending ||
        fabsf(feedback.yaw_dps-feedback.road_dps)>42 || f->rejoin_age>.16f))
        f->pace_carry=false;
    if (f->pace_carry && !f->preview_reducing && damping<.35f && position<=1.6f)
        duty_target=fmaxf(duty_target,fminf(f->duty,straight));
    if (f->rejoin_pending && f->duty>=straight*recovery_ratio && duty_target>f->duty && position>1.15f &&
        !(arc_accel && f->duty<80))
        duty_target=f->duty;
    // Only boost on a settled straight. A fast crossing of the center pair
    // while yaw or wheel split is still high earns no acceleration credit.
    bool quiet = position<=.65f && fabsf(f->trend_pitch_s)<4 && fabsf(target)<.17f &&
        fabsf(f->steering)<.18f && !confirmed_entry && !f->rejoin_pending &&
        (!measured || fabsf(f->wheel_delta_mm_s)<.11f*fmaxf(400,mm_s)) &&
        (!feedback.gyro_valid || fabsf(feedback.yaw_dps)<24);
    f->boost_ready_s = quiet ? fminf(.12f,f->boost_ready_s+dt) : 0;
    float boost=(!measured && !feedback.gyro_valid) ? 1 : clamp((f->boost_ready_s-.035f)/.085f,0,1);
    bool sprint_ramp=feedback.sprint && straight>=80 && differential_only &&
        !feedback.recording && c->track_diff_assist_pct && feedback.odometry_valid &&
        feedback.gyro_valid && !f->rejoin_pending && !f->weave_count &&
        !f->rebound_s && !f->preview_reducing && f->duty<duty_target;
    // At full request regulate only after a settled straight. Filtered
    // encoder speed is in mm/s. A bounded trim with a deadband avoids
    // windup at 100% and releases immediately on a new corner.
    bool on_axis=grip && quiet && line.mask && !f->weave_count &&
        !f->rebound_s && !f->catch_s && !f->reverse_catch_s && !f->preview_reducing &&
        !f->patch_active && !f->patch_blocked && !f->patch_s &&
        dt_s>0 && dt_s<=.020f && feedback.traveled_mm>0 &&
        fabsf(feedback.yaw_dps)<15 && fabsf(f->yaw_slope)<175 &&
        fabsf(f->wheel_delta_mm_s)<.07f*mm_s && damping<.18f &&
        (!(mapped_grip || feedback.learned) || fabsf(feedback.course_curvature)<.055f);
    f->settle_exit_s=on_axis ? fminf(.18f,f->settle_exit_s+dt) : 0;
    bool cruise=on_axis && straight_duty==100 && duty_target>=99.95f && f->duty>=94;
    f->straight_ready_s=cruise ? fminf(.25f,f->straight_ready_s+dt) : 0;
    if (!cruise) f->straight_trim=0;
    if (f->straight_ready_s>=.12f) {
        float dv=mm_s-1100;
        if (dv>12 || dv<-12) {
            float correction=dv-copysignf(12,dv);
            f->straight_trim=clamp(f->straight_trim+dt*clamp(.32f*correction,-26,11),0,3.5f);
        }
        duty_target=fminf(duty_target,100-f->straight_trim);
        sprint_ramp=sprint_ramp && f->duty<duty_target;
    }
    // Limit the extra ramp to a well-centred launch with a fresh gyro.
    // Allow initial encoder deadband, then require movement on both wheels.
    if (!f->launch_spent && (position>1.05f || confirmed_entry || f->preview_reducing ||
        fabsf(f->steering)>.21f || fabsf(f->trend_pitch_s)>7 ||
        ((feedback.pace_lock || feedback.learned) && fabsf(feedback.course_curvature)>.055f) ||
        (f->launch_age_s>.215f && (!measured || mm_s<45 ||
         fabsf(f->wheel_delta_mm_s)>.28f*mm_s))))
        f->launch_spent=true;
    bool fast_launch=!f->launch_spent && sprint_ramp && quiet && line.mask &&
        f->boost_ready_s>=.020f && f->gyro_trust>.55f && damping<.18f &&
        fabsf(feedback.yaw_dps)<16 && !f->catch_s && !f->reverse_catch_s;
    // A small, steady one-pitch offset can persist after the line is
    // reacquired. Let the chassis accelerate once the controller has
    // released recovery and both rotation measurements have settled.
    bool aligned_return=sprint_ramp && grip && feedback.race_patch && f->rejoin_boost &&
        line.mask && stable_raw && line.mask==mask && f->raw_stable==mask &&
        position<=1.05f && fabsf(line.center)<=1.05f && !confirmed_entry &&
        !f->patch_active && !f->patch_s && !f->patch_blocked && !f->catch_s &&
        !f->reverse_catch_s && !f->sway_s && !f->yaw_flip_s && !f->recenter_s &&
        !feedback.race_tail && dt_s>0 && dt_s<=.020f && feedback.traveled_mm>0 &&
        f->duty>=55 && mm_s<1000 && damping<.18f && fabsf(target)<.17f &&
        fabsf(f->steering)<.17f && fabsf(f->trend_pitch_s)<3.5f &&
        fabsf(feedback.yaw_dps)<22 && fabsf(f->yaw_slope)<180 &&
        fabsf(f->wheel_delta_mm_s)<.085f*mm_s &&
        (!(mapped_grip || feedback.learned) || fabsf(feedback.course_curvature)<.055f);
    if (fast_launch) {
        float rate=f->duty<32 ? fminf(260,5.0f*c->track_accel_pct_s) :
                   f->duty<78 ? fminf(240,4.6f*c->track_accel_pct_s) :
                                fminf(195,3.8f*c->track_accel_pct_s);
        if (race100) rate=fminf(300,1.22f*rate);
        f->duty=drive_ramp_duty(f->duty,duty_target,rate,dt);
    } else if (arc_accel && f->duty<duty_target && f->duty<(f->rejoin_pending ? 90 : 98)) {
        float rate=fminf(150,(f->rejoin_pending ? 2.15f : 3.15f)*c->track_accel_pct_s);
        if (on_axis && f->settle_exit_s>=.025f)rate=fminf(250,5.25f*c->track_accel_pct_s);
        f->duty=drive_ramp_duty(f->duty,duty_target,rate,dt);
    } else if (sprint_ramp && on_axis && f->settle_exit_s>=.025f && f->duty>=28 &&
        mm_s<1080 && (f->rejoin_boost || f->exit_s>0 || f->return_credit>0)) {
        float rate=aligned_return ? fminf(235,4.7f*c->track_accel_pct_s) :
                                    fminf(210,4.2f*c->track_accel_pct_s);
        if (race100) rate=fminf(255,1.2f*rate);
        f->duty=drive_ramp_duty(f->duty,duty_target,rate,dt);
    } else if (aligned_return && f->center_credit>=.060f && !quiet) {
        f->duty=drive_ramp_duty(f->duty,duty_target,fminf(145,2.9f*c->track_accel_pct_s),dt);
    } else if (sprint_ramp && quiet && f->duty<12 && !f->rejoin_boost && line.mask &&
        f->boost_ready_s>=.030f) {
        f->duty=drive_ramp_duty(f->duty,duty_target,fminf(105,1.55f*c->track_accel_pct_s),dt);
    } else if (sprint_ramp && grip && f->rejoin_boost && position<=1.4f &&
        fabsf(f->trend_pitch_s)<5 && fabsf(feedback.yaw_dps)<85 && damping<.25f &&
        !f->catch_s && fabsf(f->yaw_slope)<270 && !confirmed_entry && !quiet) {
        f->duty=drive_ramp_duty(f->duty,duty_target,fminf(110,1.75f*c->track_accel_pct_s),dt);
    } else if (sprint_ramp &&
        f->duty>=12 && f->boost_ready_s>=.055f && damping<.20f) {
        float ramp=fminf(160,(f->rejoin_boost || f->return_credit>=.060f ? 3.25f : 3.05f)*c->track_accel_pct_s);
        f->duty=drive_ramp_duty(f->duty,duty_target,ramp,dt);
    } else if (!f->rejoin_pending && f->duty >= 28 && duty_target > f->duty &&
        position < 1.2f && damping < 0.35f && !feedback.recording) {
        f->duty = drive_ramp_duty(f->duty,duty_target,fminf(160,(1+1.2f*boost)*c->track_accel_pct_s),dt);
    } else if (f->rejoin_boost && duty_target > f->duty) {
        float accel = f->rejoin_pending ? fmaxf(24, 0.82f * c->track_accel_pct_s) :
                      fminf(160,(1+.8f*boost)*c->track_accel_pct_s);
        f->duty = drive_ramp_duty(f->duty, duty_target, accel, dt);
    } else {
        f->duty = fminf(straight, drive_slew_duty(f->duty, duty_target, c, dt));
    }
    if (!f->rejoin_pending && f->duty >= duty_target - 0.05f) {
        f->rejoin_boost = false;
    }
    out.steering = f->steering;
    float wheel_target = f->steering + urgency * fast * (0.26f + 0.32f * race) * (target - f->steering);
    float wheel_filter = 0.056f * high_speed * (1.0f - 0.60f * race * f->turn_pressure);
    wheel_filter *= 1.0f - 0.86f * return_strength;
    wheel_target *= 1.0f - return_strength;
    f->wheel_steering += (wheel_target - f->wheel_steering) * dt / (wheel_filter + dt);
    float base_mix = wheel_mix(c, f->wheel_steering, 0);
    float assist = direction * rear_gain * fmaxf(0, rear_split - fmaxf(0, direction * base_mix));
    assist *= 1.0f - 0.82f * fmaxf(damping, exit_guard);
    if (feedback.course_assist && map_weight > 0 && differential_only)
        assist += map_weight * (clamp(feedback.course_curvature,-rear_cap,rear_cap)-base_mix-assist);
    assist *= (1.0f - return_strength) * (1.0f - 0.85f*catch_weight);
    if (center_weight > 0 && f->wheel_steering*f->steering <= 0)
        f->wheel_steering *= 1-0.5f*center_weight;
    slew_rear_assist(f, assist, dt * (1.0f + 0.45f * entry_lead + 0.8f * exit_guard +
                                      0.50f * scan + 1.20f * return_strength));
    float mixed = apply_split(f,plan,wheel_mix(c, f->wheel_steering, f->rear_assist),dt);
    if (route>0 && differential_only && rear_cap>0) {
        float curvature=clamp(feedback.course_curvature,-rear_cap,rear_cap);
        float gain=clamp(fabsf(curvature)/.12f,0,1);
        float delta=clamp(curvature-.68f*gain*mixed,-.14f,.14f);
        mixed=clamp(mixed+route*delta,-rear_cap,rear_cap);
    }
    // Geometry: wheel speed difference / centre speed = track / radius.
    // Ease inner-wheel drag only after the gyro and encoders agree; never
    // substitute a velocity ratio directly for a PWM command.
    if (grip && !f->rejoin_pending && !f->rebound_s && !confirmed_entry &&
        position<2.1f && mixed*feedback.yaw_dps>0 && mm_s>650) {
        float body=2.70526f*feedback.yaw_dps/mm_s;
        float axle=f->wheel_delta_mm_s/mm_s;
        float ref=(mapped_grip || feedback.learned) ?
            fabsf(feedback.course_curvature) : .187f;
        float excess=clamp((fabsf(body)-ref+.02f)/.085f,0,1);
        float agree=clamp((.105f-fabsf(body-axle))/.075f,0,1);
        float cut=excess*agree*clamp((2.1f-position)/1.2f,0,1);
        float rolling=clamp(fabsf(body)/(1+.5f*fabsf(body)),0,rear_cap);
        float save=fminf(.060f,.52f*fmaxf(0,fabsf(mixed)-rolling));
        mixed-=copysignf(cut*save,mixed);
        f->split_cmd=mixed;
        if (cut>0) plan.rear=mixed;
    }
    if (unload>0 && mixed*feedback.yaw_dps>0) {
        mixed*=1-.25f*unload;
        f->split_cmd=mixed;
        plan.rear=mixed;
    }
    // Keep the wheel request in step with the limited front command.
    if (return_limit>0 && mixed*f->recenter_side<0) {
        mixed+=return_limit*(clamp(mixed,-.09f,.09f)-mixed);
        f->split_cmd=mixed;
        plan.rear=mixed;
    }
    // Damp small residual differential commands on the straight.
    // Re-enable the full allocator on the first sign of a turn.
    if (on_axis && f->settle_exit_s>=.060f && fabsf(mixed)<.065f &&
        fabsf(line.center)<.35f && fabsf(f->steering)<.09f &&
        fabsf(feedback.yaw_dps)<9) {
        mixed*=1-.40f*clamp((f->settle_exit_s-.060f)/.080f,0,1);
        f->split_cmd=mixed;
    }
    // Preserve the 1.4.41 pulse vetoes until after the normal split cap.
    if (feedback.entry_pulse && measured && damping<.35f && guard<.1f &&
        !returning && !return_strength && !f->rejoin_pending &&
        feedback.tail_split*target>0 && feedback.tail_split*mixed>=0)
        out.tail_delta=feedback.tail_split;
    set_wheels(&out, f->duty, mixed);
    float requested = wheel_mix(c, f->wheel_steering, assist);
    requested += plan.blend*(plan.rear-requested);
    if (route>0 && differential_only && rear_cap>0) requested=mixed;
    out.differential_target_duty = f->duty * clamp(requested,-0.42f,0.42f);
    out.brake = straight_duty == 0;
    return out;
}

/* Convert the final inner-wheel reduction once, including map guidance,
   short dropouts and recovery. Positive split means a slower right wheel.
   The optional race pulse is applied after the ordinary assist limit. */
line_output_t FOLLOW_FAST line_follow_with_feedback(line_follower_t *f, const car_config_t *c,
                                        uint8_t mask, const uint8_t *raw_masks, size_t raw_count,
                                        float dt_s, unsigned straight_duty, bool differential_only,
                                        line_feedback_t feedback)
{
    line_output_t out = follow_core(f,c,mask,raw_masks,raw_count,dt_s,straight_duty,
                                    differential_only,feedback);
    float outer = fmaxf(out.left_duty,out.right_duty);
    if (!differential_only || !c->track_diff_assist_pct ||
        out.brake || outer < 1) return out;
    float split = (out.left_duty-out.right_duty)/outer;
    float side = split > 0 ? 1 : -1;
    float turn = clamp((side*out.steering-0.10f)/0.42f,0,1);
    if (straight_duty>50 && !feedback.recording && !out.recovering)
        turn = fmaxf(turn,clamp((fabsf(split)-.06f)/.20f,0,1));
    float cap=.01f*c->track_diff_assist_pct;
    float base=clamp(side*split,0,cap);
    float bias=.01f*c->track_split_bias_pct*side;
    // Positive trim consumes headroom progressively. Keep the difference
    // between a free-spinning wheel and an already cornering chassis.
    float room=feedback.odometry_valid ? (1-base/cap) : 1;
    float trim=bias*turn*(base/cap)*(bias>0 ? room : .5f);
    float normal=clamp(base+trim,0,cap);
    float adjusted=side*normal;
    bool trusted=feedback.gyro_valid && feedback.odometry_valid && f->gyro_trust>.90f &&
        f->odometry_s>=.04f && feedback.race_patch && !feedback.recording &&
        !feedback.race_tail && dt_s>0 && dt_s<=.020f && !out.bridging && !out.recovering &&
        !f->pending_samples && !f->patch_active && !f->patch_s && !f->rejoin_pending &&
        !f->catch_s && !f->rebound_s && !f->reverse_catch_s && !f->loss_s &&
        !race_obscured(mask) && mask==out.line.mask && out.line.width<=3;
    // Reduce small differential corrections at the centre. No filtering
    // delay on the next shoulder, and no change to steering or outer PWM.
    if (trusted && feedback.sprint && f->speed_mm_s>720 &&
        fabsf(feedback.course_curvature)<.05f && fabsf(feedback.course_steer)<.10f) {
        float mid=clamp((1.30f-fabsf(out.line.center))/.55f,0,1);
        float calm=clamp((30-fabsf(f->gyro_rate))/16,0,1);
        float steady=clamp((12-fabsf(f->trend_pitch_s))/7,0,1);
        float light=clamp((.20f-normal)/.09f,0,1);
        adjusted*=1-.36f*mid*calm*steady*light;
    }
    float pulse=feedback.course_locked && !f->map_jump ? feedback.tail_split : out.tail_delta;
    out.tail_delta=0;
    if (feedback.entry_pulse && trusted && pulse && c->tail_peak_pct && straight_duty>=70 &&
        f->speed_mm_s>=420 && !f->return_guard_s && !f->raw_return_pitch &&
        pulse*out.steering>0 && pulse*out.steering_target>0 && pulse*adjusted>=0 &&
        pulse*f->trend_pitch_s>=0 && pulse*out.line.center>=0) {
        float dir=copysignf(1,pulse);
        float yaw=dir*f->gyro_rate;
        // Do not amplify a one-probe straight correction. Require a
        // shoulder, a confirmed mapped arc or measured turn-in.
        float edge=clamp((dir*out.line.center-2.05f)/.75f,0,1);
        float turn_in=clamp((yaw-24)/18,0,1);
        float mapped=(feedback.map_blend>.75f || feedback.course_locked) ?
            clamp((dir*feedback.course_curvature-.075f)/.05f,0,1) : 0;
        float gain=fmaxf(mapped,fmaxf(edge,turn_in))*
            clamp((.085f*f->speed_mm_s-yaw)/26,0,1)*clamp((yaw+4)/16,0,1);
        float peak=fmaxf(normal,fminf(.42f,.01f*c->tail_peak_pct));
        float extra=fminf(peak-normal,fminf(.19f,fabsf(pulse))*gain);
        out.tail_delta=dir*extra;
        adjusted+=out.tail_delta;
        out.tail_active=extra>.01f;
    }
    float requested = out.differential_target_duty;
    set_wheels(&out,outer,adjusted);
    out.differential_target_duty = out.tail_delta ? outer*adjusted :
        clamp(requested+outer*(adjusted-split),-outer*cap,outer*cap);
    if (!feedback.entry_pulse && !out.bridging) race_tail(&out,f,c,feedback,clamp(dt_s,.002f,.020f),straight_duty,cap);
    if(f->exit_gain>0 && !out.bridging && !out.recovering && !out.brake && out.line.mask){
        float real=(out.left_duty-out.right_duty)/outer;
        float limit=fminf(f->exit_split_cap,.045f+.31f*fabsf(out.steering));
        float revised=real+f->exit_gain*(clamp(real,-limit,limit)-real);
        if(fabsf(revised)<fabsf(real)){
            set_wheels(&out,outer,revised);
            f->split_cmd=revised;
        }
    }
    return out;
}

line_output_t line_follow_at_speed(line_follower_t *f, const car_config_t *c,
                                   uint8_t mask, const uint8_t *raw_masks, size_t raw_count,
                                   float dt_s, unsigned straight_duty,
                                   bool differential_only, float traveled_mm)
{
    return line_follow_with_feedback(f, c, mask, raw_masks, raw_count, dt_s, straight_duty,
                                     differential_only, (line_feedback_t){.traveled_mm = traveled_mm});
}
