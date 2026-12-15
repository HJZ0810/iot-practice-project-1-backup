#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "settings.h"

typedef enum {
    TEST_IDLE, TEST_STOP, TEST_MOVE, TEST_TRACK, TEST_KEEP, TEST_STEER, TEST_PAN, TEST_IR
} test_action_t;

enum { TEST_MIN_DUTY = 12, TEST_MAX_DUTY = 38 };

typedef struct {
    const char *state;
    const char *notice;
    uint32_t epoch;
    bool ready, can_preview, launch_ready, servo_pwm_ok;
    uint8_t raw_track, track, line_mask, line_width;
    float line_offset, steer_pct;
    int32_t ticks[2];
    int steer_us, pan_us;
    unsigned steer_read_us, pan_read_us, steer_period_us, pan_period_us;
    float duty_pct[2];
    unsigned ir_addr;
    char ir_rx[48];
} car_status_t;

void car_config_snapshot(car_config_t *config, uint32_t *revision);
const char *car_config_commit(const car_config_t *candidate, uint32_t revision);
void car_status_snapshot(car_status_t *status);

/* MOVE takes signed duty and direction (-1/0/+1). TRACK uses saved settings. */
bool car_test_command(test_action_t action, uint32_t epoch, int value, int direction, bool relayed);
