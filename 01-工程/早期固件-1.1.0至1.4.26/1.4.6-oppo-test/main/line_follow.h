#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "settings.h"

typedef struct {
    uint8_t mask;
    uint8_t width;
    float center; /* Sensor pitches from the center of the bar. */
} line_observation_t;

typedef struct {
    bool tracked;
    unsigned reacquire_samples;
    float offset;
    float derivative;
    float steering;
    float duty;
    float previous_measurement;
    float reacquire_center;
} line_follower_t;

typedef struct {
    line_observation_t line;
    float steering;
    float left_duty, right_duty;
    bool brake;
} line_output_t;

line_observation_t line_observe(const car_config_t *config, uint8_t mask,
                                float predicted_pitch, bool tracking);
bool line_launch_ready(line_observation_t line);
line_output_t line_follow(line_follower_t *follower, const car_config_t *config,
                          uint8_t mask, float dt_s);
