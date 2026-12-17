#pragma once
#include <math.h>
#include "ai_track.h"
#include "race_nav.h"

// Both events use the same optical sample stream, map lookahead and yaw reference.
// Only task two knows which stripes are scoring markers.
static inline course_guidance_t race_map_step(race_nav_t *nav, course_run_t *run,
    const course_profile_t *p, unsigned speed, bool odom, float dt, float ds, float turn,
    line_observation_t optics, float measured, uint8_t mask, bool stripe_sync)
{
    if (stripe_sync) race_nav_stripe(nav,p,mask,odom,ds);
    if (race_obscured(mask)) optics=(line_observation_t){0};
    return race_nav_update(nav,run,p,speed,odom,dt,ds,turn,optics,measured);
}

static inline line_feedback_t race_map_feedback(course_guidance_t g, unsigned speed,
    bool differential, float dt, float ds, float delta, float yaw, bool gyro,
    bool odom, bool map_odom, bool isolated)
{
    bool valid=g.locked ? map_odom : odom;
    return (line_feedback_t){
        .traveled_mm=valid ? ds : 0, .wheel_delta_mm=delta,
        .yaw_dps=yaw,.gyro_valid=gyro,.odometry_valid=valid,
        .course_steer=g.steer,.course_curvature=g.curvature,
        .course_locked=g.locked,.course_assist=g.assist,.map_blend=g.blend,
        .tail_split=g.split,.race_patch=!isolated,.sprint=differential && speed>=80,
        .pace_lock=g.pace_lock && map_odom && odom && !isolated && dt>0 && dt<=.020f,
        .road_dps=g.road_dps
    };
}

// The timer is supplied by ESP-IDF or the replay harness.
static inline void race_optical_ai(ai_observer_t *ai, line_feedback_t *fb,
    const line_follower_t *f, const uint8_t *samples, const uint32_t *times, size_t n,
    unsigned skipped, bool enabled, uint16_t *us, uint16_t *peak)
{
    if (!enabled) {
        if (ai->samples || ai->inferred || ai->last_sample_us) *ai=(ai_observer_t){0};
        return;
    }
    int64_t start=esp_timer_get_time();
    fb->hint=ai_observer_update(ai,samples,times,n,skipped,
        f->recent_duty>=25.f || f->speed_mm_s>=280.f);
    if (ai->inferred) {
        *us=(uint16_t)(esp_timer_get_time()-start);
        if (*us>*peak) *peak=*us;
    }
}

static inline line_output_t race_lane_step(line_follower_t *f,const car_config_t *cfg,
    uint8_t mask,const uint8_t *samples,size_t n,float dt,unsigned speed,
    bool differential,line_feedback_t fb)
{
    return line_follow_with_feedback(f,cfg,mask,samples,n,dt,speed,differential,fb);
}

