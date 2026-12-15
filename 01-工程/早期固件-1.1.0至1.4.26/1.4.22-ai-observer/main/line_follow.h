#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "settings.h"

enum { TRACK_LOSS_STOP_MS = 3000 };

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
    float recent_duty;
    float wheel_steering;
    float straight_mm, turn_age, preview_exit_s;
    float turn_evidence[3];
    unsigned slowdown_level;
    unsigned pending_samples, sweep_outward_edges;
    bool preview_active, preview_turn;
    float missing_s;
    float straight_s;
    float sweep_age;
    float sweep_pitch;
    float last_raw_pitch;
    float loss_s;
    float recovery_steer;
    float recovery_duty;
    bool sweep_confirmed;
    bool recovery_can_move;
    float reacquire_center;
    line_observation_t previous_line;
    line_observation_t pending_line;
} line_follower_t;

typedef struct {
    line_observation_t line;
    float steering;
    float left_duty, right_duty;
    bool brake;
    bool recovering;
    bool exhausted;
} line_output_t;

line_observation_t line_observe(const car_config_t *config, uint8_t mask,
                                float predicted_pitch, bool tracking);
bool line_launch_ready(line_observation_t line);
float drive_ramp_duty(float current, float target, float rate, float dt);
float drive_slew_duty(float current, float target, const car_config_t *config, float dt);
line_output_t line_follow_at_speed(line_follower_t *follower, const car_config_t *config,
                                   uint8_t mask, const uint8_t *raw_masks, size_t raw_count,
                                   float dt_s, unsigned straight_duty,
                                   bool differential_only, float traveled_mm);
/* The optional candidate is a line observation from an AI-confirmed sweep. */
line_output_t line_follow_with_sweep(line_follower_t *follower, const car_config_t *config,
                                    uint8_t mask, const uint8_t *raw_masks, size_t raw_count,
                                    float dt_s, unsigned straight_duty, bool differential_only,
                                    float traveled_mm, uint8_t sweep_mask, bool *sweep_used);
