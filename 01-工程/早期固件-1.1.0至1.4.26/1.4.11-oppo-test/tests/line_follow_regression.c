#include "line_follow.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static line_output_t settle(line_follower_t *f, const car_config_t *c, uint8_t mask)
{
    line_output_t out = {0};
    for (unsigned i = 0; i < 100; ++i) {
        out = line_follow_at_speed(f, c, mask, .005f, c->track_straight_duty, false);
    }
    return out;
}

static float path_y(float x, float k)
{
    return 0.11f * sinf(k * x);
}

static void simulate(float frequency, float pitch, float servo_lag, unsigned duty_limit)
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
        line_output_t out = line_follow_at_speed(&follower, &c, filtered, dt, duty_limit, false);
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

    line_output_t first = line_follow_at_speed(&left, &c, 0x0c, .005f, c.track_straight_duty, false);
    assert(first.steering < 0 && first.steering >= -.0226f);
    line_output_t lturn = settle(&left, &c, 0x06);
    line_output_t rturn = settle(&right, &c, 0x60);
    assert(lturn.steering < -.45f && rturn.steering > .45f);
    assert(fabsf(lturn.steering + rturn.steering) < .001f);
    assert(lturn.left_duty < lturn.right_duty && rturn.right_duty < rturn.left_duty);
    assert(lturn.right_duty < straight.right_duty && lturn.right_duty >= c.track_corner_duty);
    assert(fabsf(lturn.steering) <= .7f && fabsf(rturn.steering) <= .7f);

    line_output_t lost = line_follow_at_speed(&left, &c, 0, .005f, c.track_straight_duty, false);
    assert(lost.brake && lost.left_duty == 0 && lost.right_duty == 0);
    assert(line_follow_at_speed(&left, &c, 0x18, .005f, c.track_straight_duty, false).brake);
    assert(line_follow_at_speed(&left, &c, 0x18, .005f, c.track_straight_duty, false).brake);
    line_output_t reacquired = line_follow_at_speed(&left, &c, 0x18, .005f, c.track_straight_duty, false);
    assert(!reacquired.brake && reacquired.left_duty <= .28f && fabsf(left.derivative) < .001f);
    puts("PASS eight-channel observation, symmetric steering, corner PWM, braking and smooth reacquisition.");

    line_follower_t adjustable = {0};
    (void)settle(&adjustable, &c, 0x18);
    line_output_t faster = line_follow_at_speed(&adjustable, &c, 0x18, .005f, 100, false);
    assert(faster.left_duty > 22 && faster.left_duty <= 22.28f);
    for (unsigned i = 0; i < 400; ++i) {
        faster = line_follow_at_speed(&adjustable, &c, 0x18, .005f, 100, false);
    }
    assert(faster.left_duty == 100 && faster.right_duty == 100);
    line_output_t slow = line_follow_at_speed(&adjustable, &c, 0x18, .005f, 8, false);
    assert(slow.left_duty <= 8 && slow.right_duty <= 8 && !slow.brake);
    assert(c.track_straight_duty == 22 && c.track_corner_duty == 15);
    puts("PASS live duty reaches the selected limit with a ramp, and lower settings cap both wheels.");

    line_follower_t auto_corner = {0}, differential_corner = {0};
    for (unsigned i = 0; i < 400; ++i) {
        (void)line_follow_at_speed(&auto_corner, &c, 0x18, .005f, 65, false);
        (void)line_follow_at_speed(&differential_corner, &c, 0x18, .005f, 65, true);
    }
    line_output_t flash = line_follow_at_speed(&auto_corner, &c, 0x60, .005f, 65, false);
    assert(flash.brake && flash.steering == 0);
    line_output_t accepted = line_follow_at_speed(&auto_corner, &c, 0x60, .005f, 65, false);
    assert(!accepted.brake && accepted.steering > 0);
    flash = line_follow_at_speed(&differential_corner, &c, 0x06, .005f, 65, true);
    assert(flash.brake && flash.steering == 0);
    assert(!line_follow_at_speed(&differential_corner, &c, 0x18, .005f, 65, true).brake);
    line_output_t autobrake = {0}, diff = {0};
    for (unsigned i = 0; i < 300; ++i) {
        autobrake = line_follow_at_speed(&auto_corner, &c, 0x60, .005f, 65, false);
        diff = line_follow_at_speed(&differential_corner, &c, 0x60, .005f, 65, true);
    }
    assert(autobrake.left_duty < 25 && autobrake.right_duty < autobrake.left_duty);
    assert(diff.left_duty == 65 && diff.right_duty < diff.left_duty && diff.right_duty > 50);
    assert(line_follow_at_speed(&differential_corner, &c, 0, .005f, 65, true).brake);
    puts("PASS high-speed jump confirmation, automatic deceleration, differential-only turns and loss braking.");

    c.track_width_channels = 1;
    c.track_width_tolerance = 0;
    assert(line_launch_ready(line_observe(&c, 0x08, 0, false)));
    assert(line_launch_ready(line_observe(&c, 0x10, 0, false)));
    assert(line_launch_ready(line_observe(&c, 0x18, 0, false)));
    assert(!line_observe(&c, 0x38, 0, false).mask);
    line_follower_t thin = {0};
    (void)settle(&thin, &c, 0x18);
    for (unsigned i = 0; i < 120; ++i) {
        line_output_t single = line_follow_at_speed(&thin, &c, i % 2 ? 0x08 : 0x10,
                                                    .005f, 22, false);
        assert(!single.brake && single.line.width == 1 && fabsf(single.steering) < .05f);
    }
    assert(line_follow_at_speed(&thin, &c, 0, .005f, 22, false).brake);
    assert(line_follow_at_speed(&thin, &c, 0x10, .005f, 22, false).brake);
    assert(!line_follow_at_speed(&thin, &c, 0x18, .005f, 22, false).brake);

    for (unsigned side = 0; side < 2; ++side) {
        line_follower_t tight = {0};
        uint8_t edge = side ? 0x80 : 0x01;
        uint8_t opposite = side ? 0x01 : 0x80;
        float sign = side ? 1 : -1;
        (void)settle(&tight, &c, 0x18);
        assert(line_follow_at_speed(&tight, &c, edge, .005f, 22, false).brake);
        line_output_t before_gap = line_follow_at_speed(&tight, &c, edge, .005f, 22, false);
        line_output_t gap = line_follow_at_speed(&tight, &c, 0, .005f, 22, false);
        assert(!before_gap.brake && gap.brake && gap.left_duty == 0 && gap.right_duty == 0);
        assert(sign * gap.steering > sign * before_gap.steering);
        line_output_t full_turn = settle(&tight, &c, edge);
        assert(fabsf(full_turn.steering - sign) < .001f);
        assert(line_follow_at_speed(&tight, &c, opposite, .005f, 22, false).brake);
        assert(!line_follow_at_speed(&tight, &c, edge, .005f, 22, false).brake);
        for (unsigned i = 0; i < 20; ++i) {
            gap = line_follow_at_speed(&tight, &c, 0, .005f, 22, false);
            assert(gap.brake && gap.left_duty == 0 && gap.right_duty == 0);
        }
        assert(!tight.tracked);
    }
    c.track_tight_steer_pct = 80;
    (void)settle(&thin, &c, 0x18);
    assert(fabsf(settle(&thin, &c, 0x80).steering - .80f) < .001f);
    c.track_tight_steer_pct = 60;
    assert(settings_validate(&c));
    puts("PASS thin-line transitions, short gaps, outer-channel turns in both directions, and tight-turn limits.");

    simulate(2.5f, .009f, .055f, 22);
    simulate(3.7f, .010f, .078f, 22);
    simulate(4.5f, .011f, .100f, 22);
    simulate(2.5f, .009f, .055f, 40);
    puts("PASS four eight-channel bicycle-model runs.");
    return 0;
}
