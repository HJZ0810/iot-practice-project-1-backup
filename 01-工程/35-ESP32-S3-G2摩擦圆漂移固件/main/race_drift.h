#pragma once
#include "race_nav.h"

// One run only. Never persist a lap or update its geometry during a slide.
enum { DRIFT_BINS=500 };
typedef enum { D_WAIT=0, D_BRAKE=1, D_DRIVE=2, D_CATCH=3 } drift_phase_t;

typedef struct {
    float yaw[DRIFT_BINS], seen[DRIFT_BINS];
    float cooldown, straight_mm, evidence, age, travel, reference, origin;
    float last_pitch, steer, off_s, off_mm, catch_s;
    float live_mm, live_yaw, live_k, k_ref, slip, slip_target;
    unsigned brake_count, exits, rejoins;
    int side, previous_side, evidence_side, direction;
    bool off, reactive;
    drift_phase_t phase;
} race_drift_t;

typedef struct {
    unsigned laps, length, ceiling, peak;
    float progress, dt, ds, dyaw, heading, rate, speed, duty, steering, limit, slew;
    line_observation_t line;
    bool enabled, sensors, entry, yield;
} drift_input_t;

typedef struct {
    unsigned brake_mask, phase, source;
    float left, right, steer, error;
    bool abort, off;
} drift_output_t;

drift_output_t race_drift_step(race_drift_t *s, const course_profile_t *p,
    const race_nav_t *nav, const course_run_t *course, drift_input_t in);
