#include "wheel_sync.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static void balance(const car_config_t *c, int sign)
{
    wheel_sync_t sync = {0};
    int32_t ticks[2] = {8000, -8000};
    float exact[2] = {ticks[0], ticks[1]}, speed[2] = {0};
    const float dt = .005f;
    float peak_fast = 0;
    for (unsigned i = 0; i < 800; ++i) {
        float commands[2] = {sign * 28.0f, sign * 22.0f};
        wheel_sync_step(&sync, c, ticks, 3, dt, 1, 38, commands);
        float slow_cmd = sign * commands[0], fast_cmd = sign * commands[1];
        assert(slow_cmd >= 0 && slow_cmd <= 38 && fast_cmd >= 0 && fast_cmd <= 38);
        float target[2] = {fmaxf(0, slow_cmd - 13.0f) * 34.0f,
                           fmaxf(0, fast_cmd - 1.0f) * 136.0f};
        for (unsigned w = 0; w < 2; ++w) {
            speed[w] += (target[w] - speed[w]) * dt / (0.19f + dt);
            exact[w] += sign * speed[w] * dt * 4.0f;
            ticks[w] = (int32_t)lroundf(exact[w]);
        }
        peak_fast = fmaxf(peak_fast, speed[1]);
    }
    printf("MODEL direction=%d balanced wheel speeds %.0f/%.0f mm/s, peak fast-wheel %.0f mm/s.\n",
           sign, speed[0], speed[1], peak_fast);
    assert(speed[0] > 450 && fabsf(speed[0] - speed[1]) / speed[0] < .13f);
    wheel_sync_t balanced = sync;
    float missing[2] = {sign * 28.0f, sign * 22.0f};
    assert(fabsf(sync.correction) > 1.0f);
    wheel_sync_step(&balanced, c, ticks, 2, dt, 1, 38, missing);
    assert(missing[0] == sign * 28.0f && missing[1] == sign * 22.0f && balanced.correction == 0);
    balanced = sync;
    wheel_sync_step(&balanced, c, ticks, 3, -dt, 1, 38, missing);
    assert(missing[0] == sign * 28.0f && missing[1] == sign * 22.0f && balanced.correction == 0);
    balanced = sync;
    int32_t spike[2] = {ticks[0] + 100000, ticks[1]};
    wheel_sync_step(&balanced, c, spike, 3, dt, 1, 38, missing);
    assert(missing[0] == sign * 28.0f && missing[1] == sign * 22.0f && balanced.correction == 0);
    float steering[2] = {sign * 15.0f, sign * 24.0f};
    wheel_sync_step(&sync, c, ticks, 3, dt, 0, 38, steering);
    assert(steering[0] == sign * 15.0f && steering[1] == sign * 24.0f);
    float idle[2] = {0, 0};
    wheel_sync_step(&sync, c, ticks, 3, dt, 0, 38, idle);
    assert(idle[0] == 0 && idle[1] == 0 && sync.correction == 0);
}

int main(void)
{
    car_config_t c;
    settings_defaults(&c);
    balance(&c, 1);
    balance(&c, -1);
    wheel_sync_t sync = {0};
    int32_t ticks[2] = {0};
    for (unsigned i = 0; i < 100; ++i) {
        float duty[2] = {22, 22};
        ticks[1] += 12;
        wheel_sync_step(&sync, &c, ticks, 2, .005f, 1, 38, duty);
        assert(duty[0] == 22 && duty[1] == 22);
    }
    puts("PASS two-encoder balance, no reverse drive, and turn/stop/encoder guards.");
    return 0;
}
