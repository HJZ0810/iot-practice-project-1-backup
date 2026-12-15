#include "drift.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const float dt = .005f;

static void check_route(car_config_t *c)
{
    int32_t ticks[2] = {0};
    drift_run_t run;
    drift_start(&run, c, ticks);
    assert(run.end_mm[0] == 2450);
    assert(fabsf(run.end_mm[7] - 12391.15f) < .5f);
    bool visited[8] = {0};
    float peak = 0;
    for (unsigned frame = 0; frame < 5800; ++frame) {
        if (frame > 100) {
            ticks[0] += 10;
            ticks[1] += 10;
        }
        drift_output_t out = drift_update(&run, c, ticks, 0, dt);
        if (out.stop) {
            assert(!strcmp(out.stop, "drift_done") && out.left == 0 && out.right == 0);
            for (unsigned i = 0; i < 8; ++i) {
                assert(visited[i]);
            }
            assert(peak > .35f);
            return;
        }
        assert(out.segment >= 1 && out.segment <= 8 && out.remaining_mm >= 0);
        assert(out.left <= c->drift_duty && out.right <= c->drift_duty);
        assert(!out.line.mask);
        visited[out.segment - 1] = true;
        if (!(out.segment % 2)) {
            float sign = c->drift_right ? 1 : -1;
            assert(sign * out.steer >= 0);
            if (sign * out.steer > .15f) {
                assert((c->drift_right ? out.left - out.right : out.right - out.left) > 0);
            }
            peak = fmaxf(peak, sign * out.steer);
        }
    }
    assert(!"never finished the full planned lap");
}

int main(void)
{
    car_config_t c;
    settings_defaults(&c);
    assert(!settings_validate(&c));
    assert(drive_ramp_duty(0, 28, 24, dt) < dt * 24);
    assert(drive_ramp_duty(0, 28, 5, dt) < drive_ramp_duty(0, 28, 24, dt));
    assert(drive_ramp_duty(20, 10, 24, dt) == 10);
    check_route(&c);
    c.drift_right = 1;
    check_route(&c);

    drift_run_t run;
    int32_t ticks[2] = {0};
    drift_start(&run, &c, ticks);
    for (unsigned i = 0; i < 14; ++i) {
        drift_output_t out = drift_update(&run, &c, ticks, 0x60, dt);
        assert(!out.stop && out.segment == 1 && out.line.mask == 0x60);
    }
    assert(run.steer > .04f);
    float with_line = run.steer;
    for (unsigned i = 0; i < 80; ++i) {
        (void)drift_update(&run, &c, ticks, 0, dt);
    }
    assert(run.steer < with_line * .35f);

    run.segment_mm = run.end_mm[0] - 100;
    for (unsigned i = 0; i < 12; ++i) {
        (void)drift_update(&run, &c, ticks, 0x60, dt);
    }
    assert(run.segment == 1);
    ticks[0] += 10000;
    drift_output_t bad_encoder = drift_update(&run, &c, ticks, 0, dt);
    assert(bad_encoder.stop && !strcmp(bad_encoder.stop, "drift_encoder"));

    drift_start(&run, &c, ticks);
    for (unsigned i = 0; i < 1600; ++i) {
        drift_output_t stopped = drift_update(&run, &c, ticks, 0, dt);
        if (stopped.stop) {
            assert(!strcmp(stopped.stop, "drift_stall") && stopped.left == 0 && stopped.right == 0);
            puts("PASS soft acceleration, left/right mapped laps without a line, optical trim, turn-in correction and encoder stalls.");
            return 0;
        }
    }
    assert(!"encoder stall did not stop the run");
}
