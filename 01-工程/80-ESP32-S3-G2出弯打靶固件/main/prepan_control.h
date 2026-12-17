#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

/* Pre-pan only after the map points to an unseen target and the measured
 * yaw has entered the same signed bend. The target stays optically armed,
 * and the servo remains centered on the starting straight. */
static inline int prepan_target_side(char kind)
{
    return kind=='A' ? -1 : kind=='B' ? 1 : 0;
}

static inline bool prepan_curve_entry(char target,unsigned ahead_mm,bool locked,
                                      bool imu_fresh,bool imu_enabled,float curvature,
                                      float yaw_dps,unsigned seen_targets,
                                      uint32_t dt_ms,uint32_t *hold_ms,int *side)
{
    int wanted=prepan_target_side(target);
    unsigned bit=wanted<0 ? 1U : wanted>0 ? 2U : 0U;
    bool eligible=dt_ms>0 && dt_ms<=10 && wanted && locked && imu_fresh && imu_enabled &&
        !(seen_targets&bit) && ahead_mm>120 && ahead_mm<=1600 &&
        isfinite(curvature) && isfinite(yaw_dps) &&
        fabsf(curvature)>=.055f && fabsf(yaw_dps)>=18.f &&
        curvature*yaw_dps>0;
    if (!eligible) {
        *hold_ms=0;
        return false;
    }
    uint32_t step=dt_ms>0 ? dt_ms : 1;
    *hold_ms=*hold_ms+step>200 ? 200 : *hold_ms+step;
    if (*hold_ms<15) return false;
    *side=wanted;
    return true;
}
