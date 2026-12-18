#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "settings.h"
#include "turn_control.h"

enum { CAR_MAX_LAPS = 8, EXIT_PREVIEW_DUTY = 70 };

typedef enum {
    CAR_FOLLOW,
    CAR_APPROACH,
    CAR_BRAKE,
    CAR_AIM,
    CAR_IR_HOLD,
    CAR_RECENTER,
    CAR_FINISHED,
    CAR_PARTIAL,
    CAR_FAULT
} mission_phase_t;

typedef struct {
    uint32_t ms;
    float distance_mm;
    float wheel_delta_mm; /* accumulated left minus right travel */
    uint8_t track; /* bit 0 = physical left, 1 = black */
    const uint8_t *return_samples; /* normalized samples within this control tick */
    size_t return_count;
    bool wheels_still, imu_ok;
    float yaw_deg, yaw_dps;
    float wheel_turn_deg;
    float course_turn_deg; // continuous turn excluding stationary manoeuvres
    float gap_steer, pivot_drift_mm, pivot_left_mm, pivot_right_mm;
    int pan_command_us; /* previous ramped output, not shaft feedback */
    int cruise_duty; /* live task-two throttle, zero for legacy cm/s clients */
    bool encoders_ok, imu_recovering;
    int mark_side;
    bool away_from_white, race_lane, straight_entry, turn_search, opposite;
    float opposite_deg;
    bool ai_patches, ai_pair, ai_hold, patch_exit;
    int patch_departure;
    unsigned ai_event, exit_target;
    bool exit_shot, axis_valid;
    float aim_axis;
    int exit_preview_side;
    float exit_speed_mm_s;
    unsigned exit_lag_ms;
    uint32_t ai_white_ms;
    float ai_position, ai_trim;
    bool map_bridge, drift_edge_loss, straight_bridge, map_fast_target;
} mission_input_t;

typedef struct {
    float steering; /* -1 left, +1 right */
    float speed_mm_s;
    int pan_us;
    uint8_t fire_addr;
    bool first_frame;
    bool brake;
    float turn_left_pct, turn_right_pct; /* signed wheel commands */
} mission_output_t;

typedef struct {
    float begin_mm;
    float first_mm;
    float last_end_mm;
    float allow_from_mm;
    float leaving_mm;
    uint32_t leaving_ms;
    uint32_t evidence_ms;
    unsigned evidence;
    unsigned bars;
    bool on_bar;
    bool leaving;
    bool announced_b;
} patch_tracker_t;

typedef enum { LAP_CLEAR, LAP_WHITE, LAP_REACQUIRE } lap_phase_t;

typedef struct {
    float lap_origin_mm;
    float gap_start_mm;
    float gap_end_mm;
    uint32_t gap_start_ms;
    uint32_t exit_ms;
    lap_phase_t phase;
} lap_tracker_t;

typedef enum { ARC_OUT, ARC_REVERSE, ARC_RETURN, ARC_CENTER } arc_leg_t;
typedef struct {
    arc_leg_t leg;
    float origin[2], peak[2], checkpoint[2], start_yaw;
    float progress, speed, last_mm, power, rest_wheel[2], rest_yaw;
    float from_steer, last_steer;
    uint32_t steer_ms, sample_ms, progress_ms, settled_ms, stop_ms, centered_ms;
    uint32_t presteer_ms;
    float presteer_from,bar_start_mm;
    uint8_t bar_peak,bar_hits,bar_clear;
    bool crossed_bar, approaching;
    bool stopping, paused, moving;
} arc_motion_t;

typedef struct {
    mission_phase_t phase;
    const char *fault;
    uint32_t phase_ms;
    uint32_t lap_ms[CAR_MAX_LAPS];
    unsigned lap_count;
    unsigned shot_count, frame_count;
    unsigned pan_frames; // per optical marker, distinct from total UART frames
    bool ir_active, ir_started, ir_repeat, ir_acked;
    bool prepan, prealigned, prepan_deferred;
    int prepan_side;
    int bend_sign;
    uint32_t prepan_turn_ms;
    unsigned target_laps;
    bool pause_at_patch, fixed_ir;
    bool race_through, gap_mapped, race_origin_set, parking, gate_candidate;
    bool continuous_line, ignore_white, first_white, gap_rejected;
    float parking_mm;
    float finish_target_mm; // Shared by both tasks. Zero until the actual final lap tick.
    uint32_t park_start_ms, race_edge_ms;
    bool race_edge_recent;
    uint8_t last_line;
    float lap_heading, lap_wheel_heading;
    float entry_deg, turn_error, approach_end_mm;
    arc_motion_t arc;
    float pose_x, pose_y, pose_mm, pose_yaw;
    float rejoin_mm, return_drift;
    uint32_t rejoin_ms, on_line_ms;
    float rejoin_heading_delta;
    uint8_t rejoin_line;
    bool rejoining, recovering_line;
    int32_t finish_mm;
    unsigned seen_targets; /* bit 0 = A, bit 1 = B */
    int target_side; /* -1 = A/left, +1 = B/right */
    int last_patch;
    int32_t patch_mm[3];
    bool b_verified;
    bool crossing_gap, pending_gap;
    struct {
        bool active, straight, returned, imu, remembered;
        float yaw, delta, rate, error, bias, last_steer, last_line, first_mm;
        uint32_t first_ms;
    } white;
    // Smoothed tangent on the marked straight, invalidated on turns and stops.
    struct { float yaw, mm, span, lateral; uint32_t ms; bool valid; } approach_heading;
    float gap_exit_mm;
    uint32_t last_shot_ms, pan_in_place_ms;
    int aim_last_us;
    unsigned aim_slew_ms;
    float aim_release_mm;
    int fast_side;
    uint32_t fast_start_ms,fast_track_ms;
    float error;
    float last_measurement;
    float filtered_derivative;
    float steering;
    float lost_steering;
    uint32_t last_ms;
    float lost_from_mm;
    uint32_t lost_from_ms;
    uint32_t centered_since_ms;
    uint32_t last_narrow_ms;
    uint32_t stable_center_ms;
    float stable_center_mm;
    bool has_stable_center;
    uint32_t wide_start_ms;
    float wide_start_mm;
    float bridge_wheel_delta_mm;
    bool center_visible;
    bool had_narrow;
    bool line_lost;
    bool on_wide_mark;
    bool seen_line;
    patch_tracker_t patch;
    lap_tracker_t lap;
} mission_t;

uint8_t mission_track_order(uint8_t bits, const car_config_t *config);
uint8_t mission_track_normalize(uint8_t raw, const car_config_t *config);
bool mission_track_wide(uint8_t mask, const car_config_t *config);
bool mission_can_start(uint8_t mask, const car_config_t *config);
bool mission_pivoting(const mission_t *mission);
void mission_reset(mission_t *mission);
void mission_race_start(mission_t *mission);
void mission_abort(mission_t *mission, uint32_t ms, const char *reason);
void mission_count_race_lap(mission_t *mission, const car_config_t *config, mission_input_t input);
mission_output_t mission_update(mission_t *mission, const car_config_t *config,
                                mission_input_t input);
const char *mission_phase_name(mission_phase_t phase);
