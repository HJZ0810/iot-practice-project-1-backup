#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "ai_track.h"
#include "line_follow.h"
#ifdef COURSE_BENCH
#include "course.h"
#endif

typedef struct {
    car_config_t config;
    line_follower_t follower;
    ai_observer_t ai;
    uint8_t filter[3];
    unsigned slot;
    uint32_t time_us;
#ifdef COURSE_BENCH
    course_profile_t profile;
    course_run_t course;
    bool tail;
    unsigned locked_steps, drops, pulses;
#endif
} replay_t;

typedef struct {
    float steer, target, left, right, pitch, speed, requested_split;
    bool brake, recovering, rejoin, ai_used;
} result_t;

size_t state_bytes(void) { return sizeof(replay_t); }
size_t parameter_count(void)
{
    size_t count;
    (void)settings_parameters(&count);
    return count;
}

void prepare(replay_t *r, const int32_t *values, size_t length, uint8_t first)
{
    memset(r, 0, sizeof(*r));
    memset(r->filter, first, sizeof(r->filter));
    size_t count;
    const parameter_t *params = settings_parameters(&count);
    settings_defaults(&r->config);
    for (size_t i = 0; i < count && i < length; ++i) {
        if (values[i] != INT32_MIN) *settings_value(&r->config, params + i) = values[i];
    }
}

#ifdef COURSE_BENCH
bool set_course(replay_t *r, const char *packet, bool mapped, bool tail)
{
    if (!course_profile_parse(packet, &r->profile)) return false;
    course_start(&r->course, mapped ? TRACK_MAP : 0, 1);
    r->tail = tail;
    return true;
}

unsigned locked_steps(replay_t *r) { return r->locked_steps; }
unsigned lock_drops(replay_t *r) { return r->drops; }
unsigned tail_steps(replay_t *r) { return r->pulses; }
#endif

void step(replay_t *r, const uint8_t raw[5], unsigned duty, bool differential,
          bool use_ai, float traveled_mm, float delta_mm, bool valid, result_t *result)
{
    uint32_t times[5];
    for (unsigned i = 0; i < 5; ++i) times[i] = (r->time_us += 1000);
    r->filter[r->slot] = raw[4];
    r->slot = (r->slot + 1) % 3;
    uint8_t a = r->filter[0], b = r->filter[1], c = r->filter[2];
    uint8_t mask = (a & b) | (a & c) | (b & c);
    line_follower_t *f = &r->follower;
    line_hint_t hint = use_ai ? ai_observer_update(&r->ai, raw, times, 5, 0,
                         f->recent_duty >= 25 || f->speed_mm_s >= 280) : (line_hint_t){0};
    line_feedback_t data = {.traveled_mm = traveled_mm, .odometry_valid = valid, .hint = hint};
    data.wheel_delta_mm = delta_mm;
#ifdef COURSE_BENCH
    bool was_locked = r->course.phase == COURSE_LOCKED;
    line_observation_t optics = line_observe(&r->config, mask, 0, false);
    course_guidance_t guide = course_guidance(&r->course, &r->profile, duty, r->tail, valid,
        .005f, traveled_mm, delta_mm, optics, f->steering, f->speed_mm_s);
    r->locked_steps += guide.locked;
    r->drops += was_locked && !guide.locked;
    data.tail_split = guide.split;
    data.course_locked = guide.locked;
    data.course_steer = guide.steer;
    data.course_curvature = guide.curvature;
    duty = guide.speed;
#endif
    line_output_t out = line_follow_with_feedback(f, &r->config, mask, raw, 5, .005f, duty,
                                                  differential, data);
#ifdef COURSE_BENCH
    r->pulses += out.tail_active;
#endif
    float target_split = out.differential_target_duty;
    *result = (result_t){out.steering, out.steering_target, out.left_duty, out.right_duty,
                         out.line.center, f->speed_mm_s, target_split, out.brake,
                         out.recovering, f->rejoin_pending, out.ai_used};
}
