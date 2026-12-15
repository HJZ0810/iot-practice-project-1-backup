#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

enum { IMU_IO=1, IMU_NO_DATA, IMU_GAP, IMU_SATURATION, IMU_TILT, IMU_CONFIG };
typedef struct {
    uint32_t last_us;
    unsigned good;
    bool continuous;
} imu_stream_t;

// No integration across invalid samples. Demand four fresh, consecutive
// observations before resuming and announce a new heading generation.
static inline bool imu_accept(imu_stream_t *s, uint32_t now, unsigned fault,
                              float z, float rate, uint8_t *last_fault)
{
    uint32_t dt=now-s->last_us;
    if (!fault && fabsf(rate)>985) fault=IMU_SATURATION;
    if (!fault && z<-.3f) fault=IMU_TILT;
    if (fault) {
        *last_fault=fault;
        *s=(imu_stream_t){0};
        return false;
    }
    if (s->good && dt>20000) {
        *last_fault=IMU_GAP;
        *s=(imu_stream_t){0};
    }
    s->last_us=now;
    if (s->good<4) ++s->good;
    return s->good==4;
}
