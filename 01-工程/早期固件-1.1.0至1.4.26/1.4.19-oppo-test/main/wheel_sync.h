#pragma once

#include <stdint.h>
#include "settings.h"

typedef struct {
    int32_t ticks[2];
    float speed[2], integral, correction;
    int direction;
} wheel_sync_t;

void wheel_sync_step(wheel_sync_t *sync, const car_config_t *config,
                     const int32_t ticks[2], uint8_t valid, float dt, float authority,
                     float ceiling, float duty[2]);
