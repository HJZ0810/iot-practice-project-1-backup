#pragma once

#include "course.h"

typedef struct {
    float cost[2][COURSE_MAX_BINS];
    int8_t signature[COURSE_MAX_BINS], turn[5];
    uint8_t good[5];
    unsigned bins, votes, conflict;
    int candidate, candidate_dir, direction;
    float mass, shape, coverage, age_mm, inside, delta, visible;
    float position, correction, confidence, weight, settle, optical_hold;
    bool seeded, sprint, local_match;
    float local_now, local_next, grip_weight, learned[2];
    float mark_hold_mm, dark_mm;
    bool mark_armed;
    int consensus_dir;
    float consensus_bend;
} race_nav_t;

// Latch only a trusted entry. During a gap, advance a private cursor
// solely by encoder distance. Do not promote provisional map matches.
typedef struct {
    int direction;
    float position, desired_delta, measured_delta, steer, distance, age;
    bool armed;
} blank_nav_t;
bool blank_nav_step(blank_nav_t *b,const race_nav_t *s,const course_run_t *r,
    const course_profile_t *p,bool blank,bool eligible,bool odom,float dt,float ds,
    float measured_delta,float speed,float limit);
float nav_turn_mm(float ds, float wheel_delta, float yaw_dps, float dt, bool gyro_ok);
void race_nav_stripe(race_nav_t *s,const course_profile_t *p,uint8_t mask,bool odom,float ds);
void race_nav_start(race_nav_t *s, const course_profile_t *p);
course_guidance_t race_nav_update(race_nav_t *s, course_run_t *r,const course_profile_t *p,
    unsigned speed,bool odom,float dt,float traveled,float delta,line_observation_t line,float mm_s);
