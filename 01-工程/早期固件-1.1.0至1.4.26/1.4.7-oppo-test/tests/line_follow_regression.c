#include "line_follow.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static line_output_t settle(line_follower_t *f, const car_config_t *c, uint8_t mask)
{
    line_output_t out = {0};
    for (unsigned i = 0; i < 100; ++i) {
        out = line_follow(f, c, mask, .005f);
    }
    return out;
}

static float path_y(float x, float k)
{
    return 0.11f * sinf(k * x);
}

static void simulate(float frequency, float pitch, float servo_lag)
{
    const float dt = .005f, lookahead = .18f, axle = .155f;
    /* The straight, centered line covers two digital detectors. */
    const float line_half_width = pitch * .94f;
    car_config_t c;
    settings_defaults(&c);
    line_follower_t follower = {0};
    float x = 0, y = .003f, heading = atanf(.11f * frequency), servo = 0, speed = 0;
    float peak_offset = 0;
    uint8_t first = 0, second = 0;
    unsigned iterations;
    for (iterations = 0; x < 4.0f && iterations < 4000; ++iterations) {
        float cx = x + lookahead * cosf(heading);
        float cy = y + lookahead * sinf(heading);
        peak_offset = fmaxf(peak_offset,fabsf(cy-path_y(cx,frequency)));
        uint8_t raw = 0;
        for (unsigned i = 0; i < 8; ++i) {
            float offset = ((float)i-3.5f)*pitch;
            float sx = cx - offset * sinf(heading);
            float sy = cy + offset * cosf(heading);
            float line_slope = .11f*frequency*cosf(frequency*sx);
            if (fabsf(sy-path_y(sx,frequency)) < line_half_width * sqrtf(1+line_slope*line_slope)) {
                raw |= 1U << i;
            }
        }
        if (iterations == 0) first = second = raw;
        uint8_t filtered = (first & second) | (first & raw) | (second & raw);
        first = second;
        second = raw;
        line_output_t out = line_follow(&follower, &c, filtered, dt);
        float target_speed = out.brake ? 0 : .022f * fmaxf(0, (out.left_duty+out.right_duty)*.5f-5);
        speed += dt / (.065f+dt) * (target_speed-speed);
        servo += dt / (servo_lag+dt) * (out.steering*.57f-servo);
        heading += dt * speed / axle * tanf(servo);
        x += dt * speed * cosf(heading);
        y += dt * speed * sinf(heading);
    }
    printf("MODEL path k=%.1f, pitch %.0f mm, servo lag %.0f ms: %.2f m elapsed %.2f s, max sensor offset %.1f mm.\n",
        frequency,pitch*1000,servo_lag*1000,x,iterations*dt,peak_offset*1000);
    assert(x>=4.0f && peak_offset < 3.0f*pitch);
}

int main(void)
{
    car_config_t c;
    settings_defaults(&c);
    c.track_width_channels = 2;
    c.track_width_tolerance = 2;
    c.track_straight_duty = 22;
    c.track_corner_duty = 15;
    c.track_steer_limit_pct = 70;
    c.track_steer_rate = 450;
    c.track_filter_ms = 28;
    c.track_accel_pct_s = 55;
    c.track_loss_ms = 160;

    line_observation_t center = line_observe(&c, 0x18, 0, false);
    assert(center.width == 2 && center.mask == 0x18 && center.center == 0);
    assert(line_launch_ready(center));
    assert(line_observe(&c, 0x99, 0, false).mask == 0x18); /* Two isolated edge detections. */
    assert(line_observe(&c, 0xff, 0, true).mask == 0);
    assert(line_observe(&c, 0, 0, true).mask == 0);
    assert(!line_launch_ready(line_observe(&c, 0x06, 0, false)));
    assert(!line_launch_ready(line_observe(&c, 0x24, 0, false))); /* Equal disconnected branches. */
    assert(line_observe(&c, 0x64, 0, true).mask == 0x60);
    assert(line_observe(&c, 0x42, 0, true).mask == 0);
    assert(line_observe(&c, 0x80, 3.1f, true).center > 3.5f); /* Partially beyond the sensor bar. */
    c.track_width_tolerance = 0;
    assert(!line_observe(&c, 0x38, 0, false).mask);
    c.track_width_tolerance = 2;

    line_follower_t left = {0}, right = {0};
    line_output_t straight = settle(&left, &c, 0x18);
    (void)settle(&right, &c, 0x18);
    assert(fabsf(straight.steering) < .001f && straight.left_duty == 22 && straight.right_duty == 22);

    line_output_t first = line_follow(&left, &c, 0x0c, .005f);
    assert(first.steering < 0 && first.steering >= -.0226f);
    line_output_t lturn = settle(&left, &c, 0x06);
    line_output_t rturn = settle(&right, &c, 0x60);
    assert(lturn.steering < -.45f && rturn.steering > .45f);
    assert(fabsf(lturn.steering + rturn.steering) < .001f);
    assert(lturn.left_duty < lturn.right_duty && rturn.right_duty < rturn.left_duty);
    assert(lturn.right_duty < straight.right_duty && lturn.right_duty >= c.track_corner_duty);
    assert(fabsf(lturn.steering) <= .7f && fabsf(rturn.steering) <= .7f);

    line_output_t lost = line_follow(&left, &c, 0, .005f);
    assert(lost.brake && lost.left_duty == 0 && lost.right_duty == 0);
    assert(line_follow(&left, &c, 0x18, .005f).brake);
    assert(line_follow(&left, &c, 0x18, .005f).brake);
    line_output_t reacquired = line_follow(&left, &c, 0x18, .005f);
    assert(!reacquired.brake && reacquired.left_duty <= .28f && fabsf(left.derivative) < .001f);
    puts("PASS eight-channel observation, symmetric steering, corner PWM, braking and smooth reacquisition.");
    simulate(2.5f, .009f, .055f);
    simulate(3.7f, .010f, .078f);
    simulate(4.5f, .011f, .100f);
    puts("PASS three eight-channel bicycle-model runs.");
    return 0;
}
