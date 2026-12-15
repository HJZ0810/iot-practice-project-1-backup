#include "ai_track.h"
#include <string.h>

/* A single contiguous group with a maximum of four active sensors. */
static int center(uint8_t mask)
{
    if (!mask) return 0;
    unsigned left = __builtin_ctz((unsigned)mask);
    unsigned right = 31U - __builtin_clz((unsigned)mask);
    unsigned width = right - left + 1;
    if (width > 4 || mask != (((1U << width) - 1) << left)) return 0;
    return (int)(left + right) - 7;
}

uint8_t ai_observer_update(ai_observer_t *s, const uint8_t *raw, const uint32_t *times,
                           size_t count, unsigned skipped, bool fast)
{
    if (skipped) s->samples = 0;
    if (count > GRAY_HISTORY_MS) {
        raw += count - GRAY_HISTORY_MS;
        times += count - GRAY_HISTORY_MS;
        count = GRAY_HISTORY_MS;
        s->samples = 0;
    }
    for (size_t i = 0; i < count; ++i) {
        if (s->samples && times[i] - s->last_sample_us > 2500) s->samples = 0;
        s->last_sample_us = times[i];
        if (s->samples == GRAY_HISTORY_MS) {
            memmove(s->history, s->history + 1, GRAY_HISTORY_MS - 1);
            s->history[GRAY_HISTORY_MS - 1] = raw[i];
        } else {
            s->history[s->samples++] = raw[i];
        }
    }
    if (!fast || !count || s->samples != GRAY_HISTORY_MS) return 0;

    const uint8_t *history = s->history;
    uint8_t latest = history[GRAY_HISTORY_MS - 1];
    int recent = center(latest);
    if (recent > -3 && recent < 3) return 0;
    int direction = recent < 0 ? -1 : 1;
    unsigned stable = 0;
    for (unsigned i = GRAY_HISTORY_MS - 4; i < GRAY_HISTORY_MS; ++i) {
        stable += history[i] == latest;
    }
    if (stable < 3) return 0;

    /* Confirm same-side outward motion from the earlier physical samples. */
    unsigned earlier = 0;
    for (unsigned i = GRAY_HISTORY_MS - 24; i < GRAY_HISTORY_MS - 8; ++i) {
        int offset = direction * center(history[i]);
        earlier += offset >= 1 && offset < direction * recent &&
            offset >= direction * recent - 3;
    }
    if (earlier < 4) return 0;

    gray_observation_t observation = gray_model_predict(history);
    return observation.visibility == GRAY_VISIBLE && observation.mask == latest &&
           observation.mask_margin_q8 >= 160 && observation.trend == direction &&
           observation.trend_margin_q8 >= 160 ? latest : 0;
}
