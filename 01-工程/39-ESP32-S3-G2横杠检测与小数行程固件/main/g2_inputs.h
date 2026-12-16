#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include "settings.h"

// Signed drive commands after the final differential calculation.
static inline void g2_bridge_duty(const car_config_t *c, const float duty[2], float ab[2])
{
    unsigned left = c->swap_motors ? 1 : 0;
    ab[left] = c->left_motor_rev ? -duty[0] : duty[0];
    ab[left^1] = c->right_motor_rev ? -duty[1] : duty[1];
}

// Wheel bits follow the same physical routing as the drive commands.
static inline unsigned g2_brake_mask(const car_config_t *c,unsigned wheels,bool brake)
{
    if (brake) return 3u;
    return c->swap_motors ? ((wheels&1u)<<1)|((wheels&2u)>>1) : wheels;
}

// G2 J10: EA/EB is the physical left encoder. Motor swap is output-only.
static inline uint8_t g2_decode_wheels(const car_config_t *c, const int32_t raw[2],
                                      uint8_t valid, int32_t ticks[2])
{
    for (unsigned i=0; i<2; ++i) {
        if (!(valid & (1u<<i))) continue;
        bool reverse = i ? c->right_encoder_rev : c->left_encoder_rev;
        ticks[i] = !reverse ? raw[i] : raw[i]==INT32_MIN ? INT32_MAX : -raw[i];
    }
    return valid & 3;
}

// One sample per millisecond. Use *whole* HC165 bytes, never synthesize a
// crossing by voting unrelated bits. ABA rejects a spike, ABC preserves B
// on a fast sweep, ABB accepts B. Never vote across a capture gap.
typedef struct {
    uint32_t time_us;
    uint8_t older, last, out;
    bool ready;
} gray_stream_t;

static inline uint8_t gray_push(gray_stream_t *s, uint8_t bits, uint32_t time_us)
{
    if (!s->ready || time_us - s->time_us > 2500U) {
        s->older = s->last = bits;
        s->ready = true;
    }
    s->out = bits == s->older ? bits : s->last;
    s->older = s->last;
    s->last = bits;
    s->time_us = time_us;
    return s->out;
}

// Check displacement over a window, not the speed ratio of individual
// pulses. Only compare under similar forward commands, never in a pivot.
typedef struct {
    float travel[2];
    int64_t usec;
    bool unreliable;
} wheel_check_t;

static inline bool wheel_check(wheel_check_t *s, const float duty[2],
                               const float mm[2], int64_t dt)
{
    float high = fmaxf(duty[0],duty[1]), low = fminf(duty[0],duty[1]);
    if (low < 12 || low < .7f*high || dt <= 0 || dt > 30000) {
        s->usec = 0;
        s->travel[0] = s->travel[1] = 0;
    } else {
        s->usec += dt;
        for (unsigned i=0;i<2;++i) s->travel[i] += mm[i];
        if (s->usec >= 150000) {
            float far = fmaxf(s->travel[0],s->travel[1]);
            float near = fminf(s->travel[0],s->travel[1]);
            if (far >= 15) {
                if (near < .16f*far) s->unreliable = true;
                else if (near > .50f*far) s->unreliable = false;
            }
            s->usec = 0;
            s->travel[0] = s->travel[1] = 0;
        }
    }
    return !s->unreliable;
}
