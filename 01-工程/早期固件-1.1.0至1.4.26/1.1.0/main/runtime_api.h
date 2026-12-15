#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "mission.h"

typedef struct {
    const char *state;
    const char *notice;
    uint32_t ms;
    uint32_t lap_ms[CAR_MAX_LAPS];
    unsigned laps;
    unsigned lap_source;
    unsigned shots;
    unsigned replies;
    unsigned last_addr;
    int last_patch;
    uint8_t raw_track;
    uint8_t track;
    int32_t raw_ticks[2];
    int32_t forward_ticks[2];
    float speed_mm_s[2];
    float distance_mm;
    float duty_pct[2];
    int steer_us;
    int pan_us;
    bool calibrating;
    bool active;
} car_status_t;

void car_config_snapshot(car_config_t *config, uint32_t *revision);
const char *car_config_commit(const car_config_t *candidate, uint32_t revision);
void car_status_snapshot(car_status_t *status);
bool car_set_preview(int steer_position, int pan_position);
