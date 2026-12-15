#pragma once
#include <math.h>
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float degrees;
    uint32_t missing_us;
    bool seen;
} turn_heading_t;

// A new IMU generation has its own angular origin. Only add differences
// from the same generation. Use bounded wheel yaw for brief interruptions.
static inline void turn_heading_step(turn_heading_t *h,bool fresh,float gyro_mrad,
    float differential_mm,uint32_t dt_us)
{
    if (fresh && isfinite(gyro_mrad)) {
        h->degrees+=gyro_mrad*.05729578f;
        h->missing_us=0; h->seen=true;
    } else {
        if (h->missing_us<1000000) h->missing_us+=dt_us;
        if (h->seen && h->missing_us<=180000) {
            float cap=dt_us*.00030f;
            h->degrees+=fmaxf(-cap,fminf(cap,differential_mm*.36965f));
        }
    }
}

typedef struct { float steering,trim; } spin_mix_t;

// Both rear wheels always have opposite signs. Trim corrects translation
// without reversing either bridge. Hold the linkage through the return.
static inline spin_mix_t spin_mix(float signed_duty,float drift,float limit,float steer_side)
{
    float room=fmaxf(0,fminf(limit-fabsf(signed_duty),.34f*fabsf(signed_duty)));
    float trim=fminf(room,fmaxf(-room,-.22f*drift));
    return (spin_mix_t){.steering=steer_side*(.82f-.18f*fminf(1,fabsf(drift)/40)),
                        .trim=trim};
}
