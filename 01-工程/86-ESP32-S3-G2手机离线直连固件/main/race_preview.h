#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef struct {
    float steer, diff, yaw, speed;
    int32_t left_ticks, right_ticks;
    uint8_t request, line, raw, pulse;
    bool target; // task two only, off-head trained with multi-speed examples
} preview_observation_t;
typedef struct {
    float steer,left,right;
} preview_drive_t;

static inline bool preview_selected(bool race, bool mapped, unsigned request,
                                    bool ai, bool differential) {
    return race && !mapped && request==100 && ai && differential;
}
void preview_reset(void);
void preview_gap(void);
bool race_preview_apply(preview_observation_t point, bool tail, bool release_only, float cap,
                  uint32_t now, uint32_t dt, preview_drive_t *drive, unsigned *cost);
void preview_idle(void);
bool preview_risk(void);
bool preview_benchmark(uint32_t out[4]);
int preview_json(char *out,size_t size);
