#pragma once
#include "marker_hints.h"

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "settings.h"

typedef enum {
    TEST_IDLE, TEST_STOP, TEST_MOVE, TEST_TRACK, TEST_KEEP, TEST_STEER, TEST_PAN, TEST_IR,
    TEST_RACE, TEST_TARGET, TEST_SPEED
} test_action_t;

enum {
    TRACK_DIFFERENTIAL = 1, TRACK_AI = 2, TRACK_TRACE = 4,
    TRACK_LEARN = 8, TRACK_VERIFY = 16, TRACK_MAP = 32, TRACK_TAIL = 64, TARGET_FIXED = 128, TARGET_REPEAT = 512
};

enum { TEST_MIN_DUTY = 12, TEST_MAX_DUTY = 100, TRACK_MAX_DUTY = 100 };

// Extended starts fit the existing relay's two three-digit fields.
// race: 100*laps + duty; target: 2*duty + address.
// Extended race only: bit 2 selects distance-only parking and is
// consumed before the regular track recorder sees the command.
enum { START_V2=256, RACE_THROUGH=128, RACE_ANY=512, RACE_FULL=512|4, DUTY_UPDATE=3 };
// Only on the wire for TEST_TARGET. Decode before processing course flags.
enum { TARGET_PREPAN=8, TARGET_EXIT_SHOT=16 };
static inline bool exit_shot_valid(int flags,marker_hints_t h)
{
    return !(flags&TARGET_EXIT_SHOT) || ((flags&START_V2) && h.length &&
        !(flags&(TARGET_FIXED|TARGET_PREPAN|TARGET_REPEAT|TRACK_MAP|64)));
}
static inline unsigned race_stop_mode(int flags)
{
    if ((flags&RACE_FULL)==RACE_FULL) return 2;
    return ((flags&RACE_ANY)?3:0) + !!(flags&RACE_THROUGH);
}
static inline bool race_start_valid(int value,int flags)
{
    if (flags<0 || (flags & ~(START_V2|RACE_FULL|RACE_THROUGH|TRACK_MAP|TRACK_AI|TRACK_DIFFERENTIAL|TRACK_TAIL))) return false;
    if ((flags&RACE_ANY) && !(flags&START_V2)) return false;
    if ((flags&TRACK_TRACE) && (!(flags&RACE_ANY) || (flags&RACE_THROUGH))) return false;
    if (!(flags & START_V2)) return !(flags&RACE_THROUGH) && value>=0 && value<=100 && (value || !flags);
    return value>=112 && value<=900 && (value-1)%100>=11;
}
static inline bool manual_turn(int direction) { return direction==2 || direction==-2; }

typedef struct {
    const char *state;
    const char *notice;
    uint32_t epoch;
    bool ready, can_preview, launch_ready, servo_pwm_ok, track_differential, track_ai, track_ai_used;
    bool track_ai_inferred, track_preview_enabled, track_preview_slow, track_odometry, track_rejoining;
    bool map_control;
    int8_t nav_direction;
    uint8_t nav_confidence, nav_weight;
    uint8_t imu_fault, encoder_levels, raw_track, track, line_mask, line_width, track_speed, track_encoders;
    uint16_t track_ai_us, measured_mm_s;
    uint8_t map_loss_reason, isolated_edges;
    float line_offset, steer_pct;
    int32_t ticks[2];
    int steer_us, pan_us;
    unsigned steer_read_us, pan_read_us, steer_period_us, pan_period_us;
    float duty_pct[2];
    unsigned ir_addr;
    bool ir_evaluated;
    uint8_t course_mode, course_phase, course_upload, capture_laps;
    uint16_t tail_events, estimated_mm;
    bool tail_active;
    uint8_t drift_source, drift_phase;
    unsigned drift_brakes, drift_exits, drift_rejoins;
    uint16_t course_mm, track_missed, track_loop_us, track_ai_peak_us;
    struct {
        uint32_t task, ticks, elapsed, late, empty, samples, newest, max_gap;
        uint32_t total_delay, max_delay;
    } latency;
    uint32_t course_id, course_position_mm, course_length_mm, lap_length_mm;
    uint32_t patch_run, patch_travel;
    int32_t patch_mm[3];
    uint8_t patch_left;
    uint8_t target_max_cm_s;
    uint16_t target_mm_s;
    bool b_verified;
    uint32_t path_epoch, path_mm;
    int32_t yaw_mrad, finish_mm;
    bool ir_repeat;
    bool prepan, exit_shot;
    uint16_t exit_shot_cm, exit_second_cm;
    uint8_t exit_min_deg, exit_max_deg;
    int prepan_side;
    unsigned ir_frames;
    bool patch_wait, fixed_ir, race_through, bridging;
    uint8_t cruise_duty, race_stop;
    uint16_t tail_remaining_mm, tail_offset_mm, tail_clear_mm, finish_extra_cm;
    uint8_t imu_state;
    int16_t yaw_rate, uturn_deg;
    int32_t turn_error;
    int32_t pivot_left_deg, pivot_right_deg, pivot_yaw, pivot_shift;
    bool pivot_rejoin;
    int pan_left_deg,pan_right_deg;
    int8_t uturn_side;
    uint32_t elapsed_ms, lap_ms[8];
    uint32_t splits[24]; // cumulative elapsed ms (left TX, right TX, C exit) by lap
    uint8_t competition, mission_phase, lap_count, shots, last_patch, competition_goal;
    uint8_t requested_speed;
    char ir_rx[48];
    uint32_t ir_ack_ms, ir_ack_count, ir_attempt, ir_tx_ms;
    int ir_side, ir_ack_side;
    unsigned ir_lap;
    bool ir_ack_bound;
} car_status_t;

void car_config_snapshot(car_config_t *config, uint32_t *revision);
const char *car_config_commit(const car_config_t *candidate, uint32_t revision);
void car_status_snapshot(car_status_t *status);

/* MOVE takes signed duty and direction (-1/0/+1, +/-2 for held U-turn). TRACK and its KEEP can carry
   a straight duty limit and differential flag (bit 0). TRACK can set AI (bit 1).
   Zero duty uses saved settings on start and leaves both values alone on KEEP. */
bool car_course_select(const char *body);
bool car_test_command(test_action_t action, uint32_t epoch, int value, int direction, bool relayed, marker_hints_t hints);

bool car_race_active(void);

