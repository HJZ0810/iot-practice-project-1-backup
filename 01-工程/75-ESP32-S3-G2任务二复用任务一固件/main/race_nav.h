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
    float gap_ratio[COURSE_MAX_BINS];
} race_nav_t;

// Latch only a trusted entry. During a gap, advance a private cursor
// solely by encoder distance. Do not promote provisional map matches.
typedef struct {
    int direction;
    float position, desired_delta, measured_delta, steer, distance, age;
    bool armed, anchored, tangent;
    float rate, mix, shoulder_s, return_s;
} blank_nav_t;
bool white_nav_step(blank_nav_t *b,const race_nav_t *s,const course_run_t *r,
    const course_profile_t *p,bool white,bool eligible,bool shoulder,bool odom,
    float dt,float ds,float measured_delta,float speed,float limit);
bool blank_nav_step(blank_nav_t *b,const race_nav_t *s,const course_run_t *r,
    const course_profile_t *p,bool blank,bool eligible,bool odom,float dt,float ds,
    float measured_delta,float speed,float limit);
float nav_turn_mm(float ds, float wheel_delta, float yaw_dps, float dt, bool gyro_ok);
// Per-start memory, indexed by distance in the direction of travel.
// Never shared with the lap clock, course storage or drift controller.
enum { RACE_CELLS=128 };
typedef struct {
    float period, phase, scale, trim, stripe_mm, hold, distance, first_mark[3], mark_phase[3];
    float sum, wheel, good, covered, bad, confidence;
    int cell;
    unsigned marks, updates;
    bool armed, valid;
    int8_t bend[RACE_CELLS], steer[RACE_CELLS];
    uint8_t evidence[RACE_CELLS];
    // The live cells are never read by the controller during this lap.
    int8_t approved_bend[RACE_CELLS], approved_steer[RACE_CELLS];
    uint8_t approved_evidence[RACE_CELLS];
    unsigned lap;
    float sampled_mm, reliable_mm, uncertain_mm;
    bool rejected, approved;
} race_memory_t;
void race_memory_start(race_memory_t *s,float period);
float race_memory_step(race_memory_t *s,float ds,uint8_t mask,bool odom);
bool race_memory_guide(race_memory_t *s,unsigned laps,float ds,float turn,float wheel,
    float speed,bool stable,line_observation_t line,course_guidance_t *g);
void target_map_fix(race_nav_t *s,const course_profile_t *p,char kind,float advanced);
void race_nav_stripe(race_nav_t *s,const course_profile_t *p,uint8_t mask,bool odom,float ds);
void white_nav_prepare(race_nav_t *s,const course_profile_t *p);
void race_nav_start(race_nav_t *s, const course_profile_t *p);
course_guidance_t race_nav_update(race_nav_t *s, course_run_t *r,const course_profile_t *p,
    unsigned speed,bool odom,float dt,float traveled,float delta,line_observation_t line,float mm_s);
