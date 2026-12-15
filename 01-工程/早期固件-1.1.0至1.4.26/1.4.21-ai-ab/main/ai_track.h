#pragma once

#include <stddef.h>
#include "gray_model.h"
#include "line_follow.h"

typedef struct {
    uint8_t history[GRAY_HISTORY_MS];
    unsigned samples;
    float center, motion, steer, differential, duty, missing;
    bool seen;
} ai_track_t;

typedef struct {
    line_output_t output;
    float steer_request, diff_request, diff_applied;
    uint16_t margin;
} ai_track_result_t;

void ai_policy_predict(float position, float motion, float speed, float *steer, float *differential);
ai_track_result_t ai_track_update(ai_track_t *state, const car_config_t *config,
                                  const uint8_t *raw, size_t count, uint8_t observed,
                                  float dt, unsigned speed, bool differential_only);
