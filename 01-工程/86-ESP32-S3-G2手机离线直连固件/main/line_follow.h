#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "settings.h"

enum { TRACK_LOSS_STOP_MS = 5000 };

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
    bool preview_active, preview_turn, preview_reducing;
    float missing_s;
    float straight_s;
    float speed_mm_s, wheel_delta_mm_s, odometry_s;
    float rear_assist, recovery_rear_assist;
    float tail_time, tail_release, tail_split_used, tail_lock, tail_yaw;
    int8_t tail_side;
    bool tail_spent;
    float path_fast, path_slow, split_cmd, center_credit;
    float gyro_trust, gyro_rate, exit_damping_s, boost_ready_s;
    bool path_valid;
    float arc_s, exit_s, pace_loss_mm;
    float yaw_slope, previous_rate, return_credit;
    float patch_s, patch_mm, patch_error, patch_rate, patch_steer, patch_clear_s;
    bool patch_active, patch_blocked, patch_dark;
    float patch_edge_s;
    float straight_trim, straight_ready_s, settle_exit_s;
    float launch_age_s;
    bool launch_spent;
    int8_t arc_side;
    bool pace_carry;
    float turn_pressure;
    float exit_guard_s, exit_curve_s, straight_bias, bias_distance_mm;
    float map_blank_s, rebound_s, since_return_s;
    bool was_mapped, map_jump;
    int8_t last_search_side;
    float map_error_s, return_guard_s, trend_pitch_s;
    float catch_s, reverse_catch_s, catch_yaw;
    int8_t yaw_side;
    float yaw_age, yaw_flip_s, sway_s;
    // Separate history for full-throttle exits. Never seed it from a map.
    float exit_load, exit_hold, exit_reverse, exit_gap, exit_gain, exit_split_cap;
    int8_t exit_dir;

    float recenter_s;
    int8_t recenter_side;
    int8_t caught_side;
    float reversal_energy, recent_turn_s, axle_yaw;
    int8_t actuator_side, axle_side;
    float rejoin_stable_s, rejoin_age, preview_age;
    bool rejoin_pending, rejoin_boost;
    unsigned weave_count;
    int8_t correction_side;
    float correction_age;
    float sweep_age;
    float sweep_pitch;
    float last_raw_pitch;
    uint8_t raw_candidate, raw_stable;
    unsigned raw_candidate_samples;
    float raw_stable_pitch, raw_outward_pitch, raw_step_age;
    float loss_s;
    float recovery_steer;
    float raw_return_pitch, raw_return_age;
    int8_t raw_return_side;
    bool sweep_confirmed;
    bool recovery_can_move;
    float reacquire_center;
    line_observation_t previous_line;
    line_observation_t pending_line;
} line_follower_t;

typedef struct {
    line_observation_t line;
    float steering, steering_target, route_weight;
    bool tail_active;
    float tail_delta;
    float left_duty, right_duty, differential_target_duty;
    bool brake;
    bool recovering;
    bool exhausted, ai_used, bridging;
} line_output_t;

typedef struct {
    uint8_t mask;
    int8_t direction;
} line_hint_t;

typedef struct {
    float traveled_mm;
    float wheel_delta_mm; /* Left minus right wheel travel. */
    float course_steer, course_curvature, tail_split, map_blend;
    bool odometry_valid;
    bool course_locked, course_assist, recording, race_tail, entry_pulse;
    line_hint_t hint;
    bool manual_search, target_follow, sprint, pace_lock, race_patch, learned, unmapped_sprint, exit100;
    bool ai_hold, patch_exit;
    float ai_trim;
    float road_dps;  /* Expected body rotation now, before steering preview. */
    float yaw_dps; /* clockwise positive */
    bool gyro_valid;
} line_feedback_t;

// Include the leading shoulder of a wide stripe (e.g. 0xfc).
static inline bool race_obscured(uint8_t mask)
{
    return !mask || ((mask&0x18) && __builtin_popcount((unsigned)mask)>=5);
}
line_observation_t line_observe(const car_config_t *config, uint8_t mask,
                                float predicted_pitch, bool tracking);
bool line_launch_ready(line_observation_t line);
float drive_ramp_duty(float current, float target, float rate, float dt);
float drive_slew_duty(float current, float target, const car_config_t *config, float dt);
line_output_t line_follow_at_speed(line_follower_t *follower, const car_config_t *config,
                                   uint8_t mask, const uint8_t *raw_masks, size_t raw_count,
                                   float dt_s, unsigned straight_duty,
                                   bool differential_only, float traveled_mm);
line_output_t line_follow_with_feedback(line_follower_t *follower, const car_config_t *config,
                                        uint8_t mask, const uint8_t *raw_masks, size_t raw_count,
                                        float dt_s, unsigned straight_duty, bool differential_only,
                                        line_feedback_t feedback);
