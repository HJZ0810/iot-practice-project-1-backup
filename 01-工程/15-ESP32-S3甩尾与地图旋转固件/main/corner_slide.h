#pragma once
#include "race_nav.h"

enum { SLIDE_OFF, SLIDE_FLICK, SLIDE_WAIT, SLIDE_ROTATE, SLIDE_CATCH, SLIDE_RELEASE };
typedef struct {
    int side;
    unsigned phase, entries;
    float age, straight, evidence, cooldown, peak, distance, front, rear;
    bool inside;
} corner_slide_t;

void corner_slide_update(corner_slide_t *s, const race_nav_t *nav, const course_profile_t *map,
    const car_config_t *config, const line_follower_t *f, line_output_t *out,
    float dt, float mm, bool odom, unsigned speed, uint8_t mask);
