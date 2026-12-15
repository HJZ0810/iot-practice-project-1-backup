#pragma once

#include <stdbool.h>
#include <stddef.h>
#include "gray_model.h"

typedef struct {
    uint8_t history[GRAY_HISTORY_MS];
    unsigned samples;
    uint32_t last_sample_us;
} ai_observer_t;

/* Suggest the latest mask only when a real, outward sweep corroborates it. */
uint8_t ai_observer_update(ai_observer_t *state, const uint8_t *raw, const uint32_t *times,
                           size_t count, unsigned skipped, bool fast);
