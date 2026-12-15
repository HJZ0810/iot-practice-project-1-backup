#pragma once

#include "line_follow.h"

typedef struct {
    float end_mm[8];
    int32_t previous_ticks[2];
    float distance_mm, segment_mm, correction, steer, duty;
    float seconds, last_motion_s, last_motion_mm, inward_s;
    unsigned segment;
} drift_run_t;

typedef struct {
    line_observation_t line;
    float steer, left, right, remaining_mm;
    unsigned segment; /* 1–8, alternating straight and corner. */
    const char *stop;
} drift_output_t;

void drift_start(drift_run_t *run, const car_config_t *config, const int32_t ticks[2]);
drift_output_t drift_update(drift_run_t *run, const car_config_t *config,
                           const int32_t ticks[2], uint8_t mask, float dt);
