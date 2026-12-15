#include "board.h"
#include "runtime_api.h"
#include "run_trace.h"
#include "setup_web.h"

#include <inttypes.h>
#include <math.h>
#include <string.h>
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs_flash.h"

enum {
    SPEED_SAMPLE_MS = 25, BOOT_FILTER_MS = 30, WHEEL_STILL_MS = 115,
    BOOT_MAX_MS = 850, FINAL_BRAKE_MS = 145, PREVIEW_MS = 3000
};

static const char *TAG = "trail_car";
static SemaphoreHandle_t config_mutex;
static car_config_t saved_config;
static uint32_t config_revision = 1;
static bool config_locked;
static int preview[2];
static int64_t preview_until_us;
static portMUX_TYPE status_lock = portMUX_INITIALIZER_UNLOCKED;
static car_status_t public_status = {.state = "startup", .notice = ""};

typedef struct {
    float speed[2];
    float integral[2];
    float duty[2];
    float target_speed;
    uint32_t no_motion_ms[2];
    uint32_t backwards_ms[2];
    uint32_t sample_ms;
    uint32_t last_motion_ms;
    int32_t observed[2];
    int32_t origin[2];
    int32_t sample[2];
    float distance_mm;
} drive_t;

typedef struct {
    bool observed;
    bool stable;
    bool start_press;
    uint32_t change_ms;
    uint32_t press_ms;
} button_t;

typedef struct {
    car_config_t config;
    car_status_t status;
    mission_t mission;
    drive_t drive;
    button_t button;
    uint8_t history[3];
    unsigned history_index;
    unsigned ir_match;
    int64_t rx_until_us;
    int64_t run_us;
    int64_t brake_until_us;
    int64_t previous_us;
    bool restore_setup;
    bool final_trace;
} controller_t;

static float bound(float number, float low, float high)
{
    return fminf(high, fmaxf(low, number));
}

void car_config_snapshot(car_config_t *config, uint32_t *revision)
{
    xSemaphoreTake(config_mutex, portMAX_DELAY);
    *config = saved_config;
    *revision = config_revision;
    xSemaphoreGive(config_mutex);
}

const char *car_config_commit(const car_config_t *candidate, uint32_t revision)
{
    const char *problem = settings_validate(candidate);
    if (problem) {
        return problem;
    }
    xSemaphoreTake(config_mutex, portMAX_DELAY);
    if (config_locked) {
        problem = "小车正在发车或运行，请停车后再保存";
    } else if (revision != config_revision) {
        problem = "参数已被更新，请重新读取后再编辑";
    } else {
        esp_err_t err = settings_save(candidate);
        if (err == ESP_OK) {
            saved_config = *candidate;
            ++config_revision;
        } else {
            ESP_LOGE(TAG, "NVS save: %s", esp_err_to_name(err));
            problem = "写入闪存失败，旧配置仍生效";
        }
    }
    xSemaphoreGive(config_mutex);
    return problem;
}

void car_status_snapshot(car_status_t *status)
{
    portENTER_CRITICAL(&status_lock);
    *status = public_status;
    portEXIT_CRITICAL(&status_lock);
}

bool car_set_preview(int steer_position, int pan_position)
{
    if (steer_position < -1 || steer_position > 1 || pan_position < -1 || pan_position > 1) {
        return false;
    }
    xSemaphoreTake(config_mutex, portMAX_DELAY);
    bool allowed = !config_locked;
    if (allowed) {
        preview[0] = steer_position;
        preview[1] = pan_position;
        preview_until_us = esp_timer_get_time() + PREVIEW_MS * 1000LL;
    }
    xSemaphoreGive(config_mutex);
    return allowed;
}

static void publish(const car_status_t *status)
{
    portENTER_CRITICAL(&status_lock);
    public_status = *status;
    portEXIT_CRITICAL(&status_lock);
}

static int32_t oriented_ticks(int32_t ticks, int reversed)
{
    return reversed ? (ticks == INT32_MIN ? INT32_MAX : -ticks) : ticks;
}

static void update_tick_status(controller_t *car, uint8_t raw)
{
    int left = car->config.swap_motors;
    car->status.forward_ticks[0] = oriented_ticks(car->status.raw_ticks[left],
                                                  car->config.left_encoder_rev);
    car->status.forward_ticks[1] = oriented_ticks(car->status.raw_ticks[left ^ 1],
                                                  car->config.right_encoder_rev);
    car->status.raw_track = raw;
    uint8_t a = car->history[0], b = car->history[1], c = car->history[2];
    uint8_t majority = (a & b) | (b & c) | (a & c);
    car->status.track = mission_track_normalize(majority, &car->config);
}

static int servo_pulse(float position, int left, int center, int right)
{
    float delta = position < 0 ? -position * (left - center) : position * (right - center);
    return center + lroundf(delta);
}

static esp_err_t set_servos(controller_t *car, float steer, int pan)
{
    const car_config_t *c = &car->config;
    car->status.steer_us = servo_pulse(steer, c->steer_left_us, c->steer_center_us,
                                       c->steer_right_us);
    car->status.pan_us = pan;
    return board_servo_output(car->status.steer_us, pan);
}

static esp_err_t set_motor_output(const car_config_t *c, float left, float right, bool brake)
{
    left = c->left_motor_rev ? -left : left;
    right = c->right_motor_rev ? -right : right;
    return c->swap_motors ? board_motor_output(right, left, brake) :
                            board_motor_output(left, right, brake);
}

static void stop_run(controller_t *car, int64_t now, const char *fault)
{
    const char *state = fault ? "fault" : mission_phase_name(car->mission.phase);
    car->final_trace = car->status.active;
    car->status.active = false;
    car->status.calibrating = false;
    if (fault) {
        mission_abort(&car->mission, car->status.ms, fault);
    } else if (car->status.laps > 0) {
        car->status.ms = car->status.lap_ms[car->status.laps - 1];
    }
    car->status.duty_pct[0] = car->status.duty_pct[1] = 0.0f;
    car->status.speed_mm_s[0] = car->status.speed_mm_s[1] = 0.0f;
    car->status.state = state;
    car->status.notice = fault ? fault : "";
    car->button.start_press = false;
    bool brake = board_motors_available() && (!fault || strcmp(fault, "pwm_io") != 0);
    if (set_motor_output(&car->config, 0, 0, brake) != ESP_OK) {
        board_motor_cutoff();
        mission_abort(&car->mission, car->status.ms, "pwm_io");
        car->status.state = "fault";
        car->status.notice = car->mission.fault;
        brake = false;
    }
    set_servos(car, car->mission.steering, car->config.pan_center_us);
    car->brake_until_us = now + (brake ? FINAL_BRAKE_MS * 1000LL : 0);
    car->restore_setup = true;
}

static void start_run(controller_t *car, uint8_t raw, bool encoders_ok)
{
    if (xSemaphoreTake(config_mutex, 0) != pdTRUE) {
        car->status.notice = "config_busy";
        return;
    }
    car->config = saved_config;
    update_tick_status(car, raw);
    const char *reason = NULL;
    if (!encoders_ok) {
        reason = "encoder_io";
    } else if (!board_motors_available()) {
        reason = "pwm_io";
    } else if (!car->config.calibrated) {
        reason = "needs_calibration";
    } else if (!mission_can_start(car->status.track, &car->config)) {
        reason = "bad_start";
    } else if ((preview[0] || preview[1]) && esp_timer_get_time() < preview_until_us) {
        reason = "preview_active";
    }
    if (reason) {
        xSemaphoreGive(config_mutex);
        car->status.notice = reason;
        return;
    }
    if (board_motor_output(0, 0, false) != ESP_OK ||
        set_servos(car, 0.0f, car->config.pan_center_us) != ESP_OK) {
        xSemaphoreGive(config_mutex);
        car->status.notice = "prestart_output";
        return;
    }
    config_locked = true;
    preview[0] = preview[1] = 0;
    preview_until_us = 0;
    xSemaphoreGive(config_mutex);

    car->status.state = "arming";
    car->status.notice = "";
    publish(&car->status);
    if (setup_radio_set(false) != ESP_OK) {
        stop_run(car, esp_timer_get_time(), "wifi_off_failed");
        return;
    }
    car->run_us = esp_timer_get_time();
    car->previous_us = car->run_us;
    mission_reset(&car->mission);
    car->drive = (drive_t){0};
    for (int i = 0; i < 2; ++i) {
        car->drive.origin[i] = car->status.forward_ticks[i];
        car->drive.sample[i] = car->status.forward_ticks[i];
        car->drive.observed[i] = car->status.forward_ticks[i];
        car->status.speed_mm_s[i] = 0;
    }
    car->rx_until_us = 0;
    car->ir_match = 0;
    car->status.active = true;
    car->status.ms = 0;
    car->status.laps = 0;
    car->status.shots = 0;
    car->status.replies = 0;
    car->status.last_addr = 0;
    car->status.last_patch = 0;
    car->status.distance_mm = 0;
    car->status.lap_source = car->config.lap_source;
    car->status.state = "follow";
    trace_start();
}

static void update_drive_position(controller_t *car, uint32_t ms)
{
    drive_t *drive = &car->drive;
    const int32_t *ticks = car->status.forward_ticks;
    const int32_t ticks_per_m[] = {car->config.left_ticks_per_m, car->config.right_ticks_per_m};
    float mean_mm = 0.0f;
    for (int i = 0; i < 2; ++i) {
        mean_mm += ((int64_t)ticks[i] - drive->origin[i]) * 500.0f / ticks_per_m[i];
        if (ticks[i] != drive->observed[i]) {
            drive->last_motion_ms = ms;
            drive->observed[i] = ticks[i];
        }
    }
    drive->distance_mm = fmaxf(drive->distance_mm, mean_mm);
    uint32_t elapsed = ms - drive->sample_ms;
    if (elapsed >= SPEED_SAMPLE_MS) {
        for (int i = 0; i < 2; ++i) {
            float speed = ((int64_t)ticks[i] - drive->sample[i]) * 1.0e6f /
                          (ticks_per_m[i] * (float)elapsed);
            drive->speed[i] += 0.35f * (speed - drive->speed[i]);
            drive->sample[i] = ticks[i];
        }
        drive->sample_ms = ms;
    }
}

static const char *drive_step(controller_t *car, mission_output_t out, float dt)
{
    drive_t *drive = &car->drive;
    const car_config_t *c = &car->config;
    drive->target_speed = fminf(out.speed_mm_s, drive->target_speed + 850.0f * dt);
    float shift = out.steering * c->wheel_mix_pct / 100.0f;
    for (int i = 0; i < 2; ++i) {
        float target = drive->target_speed * (i == 0 ? 1.0f + shift : 1.0f - shift);
        if (target <= 0.0f) {
            drive->duty[i] = drive->integral[i] = 0.0f;
            drive->no_motion_ms[i] = drive->backwards_ms[i] = 0;
            continue;
        }

        float error = (target - drive->speed[i]) / 1000.0f;
        float base = c->breakaway_pct + c->wheel_ff * target / 1000.0f + c->wheel_kp * error;
        float tentative = base + drive->integral[i];
        if ((tentative < c->max_duty_pct || error < 0.0f) && (tentative > 0.0f || error > 0.0f)) {
            drive->integral[i] = bound(drive->integral[i] + dt * c->wheel_ki * error,
                                      -0.65f * c->max_duty_pct, 0.65f * c->max_duty_pct);
        }
        drive->duty[i] = bound(base + drive->integral[i], 0.0f, c->max_duty_pct);
        uint32_t cycle = lroundf(dt * 1000.0f);
        if (target >= 28.0f && fabsf(drive->speed[i]) < fminf(18.0f, target * 0.5f)) {
            drive->no_motion_ms[i] += cycle;
        } else {
            drive->no_motion_ms[i] = 0;
        }
        if (drive->speed[i] < -40.0f) {
            drive->backwards_ms[i] += cycle;
        } else {
            drive->backwards_ms[i] = 0;
        }
        if (drive->no_motion_ms[i] > 780) {
            return i == 0 ? "left_stall" : "right_stall";
        }
        if (drive->backwards_ms[i] > 220) {
            return i == 0 ? "left_reverse" : "right_reverse";
        }
    }
    car->status.duty_pct[0] = drive->duty[0];
    car->status.duty_pct[1] = drive->duty[1];
    return set_motor_output(c, drive->duty[0], drive->duty[1], out.brake) == ESP_OK ?
           NULL : "pwm_io";
}

static void listen_ir(controller_t *car, int64_t now)
{
    static const uint8_t reply[] = {0x51, 0x01, 0x01};
    uint8_t buf[32];
    unsigned length = board_ir_read(buf, sizeof(buf));
    if (now >= car->rx_until_us) {
        return;
    }
    for (unsigned i = 0; i < length; ++i) {
        if (buf[i] == reply[car->ir_match]) {
            if (++car->ir_match == sizeof(reply)) {
                ++car->status.replies;
                car->rx_until_us = 0;
                car->ir_match = 0;
                return;
            }
        } else {
            car->ir_match = buf[i] == reply[0] ? 1 : 0;
        }
    }
}

static void record_trace(const controller_t *car, uint32_t ms, bool force)
{
    const trace_sample_t sample = {
        .ms = ms, .mm = lroundf(car->drive.distance_mm),
        .wheel_mm_s = {lroundf(bound(car->drive.speed[0], -32768, 32767)),
                        lroundf(bound(car->drive.speed[1], -32768, 32767))},
        .raw_gray = car->status.raw_track,
        .line_mask = car->status.track,
        .phase = car->mission.phase,
        .markers = car->mission.patch.bars | (car->mission.lap.phase << 2)
    };
    trace_sample(sample, force);
}

static void run_step(controller_t *car, int64_t now, float dt)
{
    uint32_t ms = (now - car->run_us) / 1000LL;
    car->status.ms = ms;
    update_drive_position(car, ms);
    bool still = ms - car->drive.last_motion_ms >= WHEEL_STILL_MS &&
                 fabsf(car->drive.speed[0]) <= 25.0f && fabsf(car->drive.speed[1]) <= 25.0f;
    mission_output_t out = mission_update(&car->mission, &car->config,
        (mission_input_t){.ms = ms, .distance_mm = car->drive.distance_mm,
                          .track = car->status.track, .wheels_still = still});
    car->status.laps = car->mission.lap_count;
    for (unsigned i = 0; i < car->status.laps; ++i) {
        car->status.lap_ms[i] = car->mission.lap_ms[i];
    }
    car->status.last_patch = car->mission.last_patch;
    car->status.distance_mm = car->drive.distance_mm;
    car->status.speed_mm_s[0] = car->drive.speed[0];
    car->status.speed_mm_s[1] = car->drive.speed[1];
    car->status.state = mission_phase_name(car->mission.phase);

    listen_ir(car, now);
    record_trace(car, ms, false);
    if (car->mission.phase == CAR_FINISHED || car->mission.phase == CAR_PARTIAL ||
        car->mission.phase == CAR_FAULT) {
        stop_run(car, now, car->mission.fault);
        return;
    }

    const char *error = drive_step(car, out, dt);
    if (!error && set_servos(car, out.steering, out.pan_us) != ESP_OK) {
        error = "servo_io";
    }
    if (!error && out.fire_addr) {
        if (board_ir_send(out.fire_addr) != ESP_OK) {
            error = "ir_io";
        } else {
            car->status.last_addr = out.fire_addr;
            ++car->status.shots;
            car->ir_match = 0;
            car->rx_until_us = now + 1400000LL;
        }
    }
    if (error) {
        stop_run(car, now, error);
    }
}

static void stopped_step(controller_t *car, int64_t now)
{
    if (car->restore_setup) {
        listen_ir(car, now);
        uint32_t trace_ms = car->final_trace ? (now - car->run_us) / 1000LL : 0;
        if (car->final_trace) {
            update_drive_position(car, trace_ms);
        }
        if (now < car->brake_until_us) {
            if (car->final_trace) {
                record_trace(car, trace_ms, false);
            }
            return;
        }
        if (!board_motors_available() || board_motor_output(0, 0, false) != ESP_OK) {
            car->status.state = "fault";
            if (board_motor_cutoff() != ESP_OK) {
                car->status.notice = "cutoff_failed";
                mission_abort(&car->mission, trace_ms, car->status.notice);
                car->brake_until_us = now + 100000;
                return;
            }
            car->status.notice = "pwm_io";
            mission_abort(&car->mission, trace_ms, car->status.notice);
        }
        if (car->final_trace) {
            record_trace(car, trace_ms, true);
            trace_stop();
            car->final_trace = false;
        }
        ESP_LOGI(TAG, "Stop: %s (%s), laps=%u, transmissions=%u",
                 car->status.state, car->status.notice, car->status.laps, car->status.shots);
        car->restore_setup = false;
        if (setup_radio_set(true) != ESP_OK && !*car->status.notice) {
            car->status.notice = "wifi_restore_failed";
        }
        xSemaphoreTake(config_mutex, portMAX_DELAY);
        config_locked = false;
        xSemaphoreGive(config_mutex);
    }

    int steer = 0, pan = 0;
    if (xSemaphoreTake(config_mutex, 0) != pdTRUE) {
        return;
    }
    car->config = saved_config;
    if (now < preview_until_us) {
        steer = preview[0];
        pan = preview[1];
    }
    xSemaphoreGive(config_mutex);
    car->status.calibrating = steer || pan;
    int target = servo_pulse(pan, car->config.pan_left_us, car->config.pan_center_us,
                            car->config.pan_right_us);
    if (set_servos(car, steer, target) != ESP_OK) {
        car->status.notice = "servo_io";
    }
}

static bool boot_event(controller_t *car, uint32_t uptime_ms, int64_t now)
{
    button_t *button = &car->button;
    bool pressed = board_boot_pressed();
    if (pressed != button->observed) {
        button->observed = pressed;
        button->change_ms = uptime_ms;
    }
    if (pressed == button->stable || uptime_ms - button->change_ms < BOOT_FILTER_MS) {
        return false;
    }
    button->stable = pressed;
    if (pressed) {
        button->press_ms = uptime_ms;
        button->start_press = !car->status.active && !car->restore_setup;
        if (car->status.active) {
            stop_run(car, now, "boot_stop");
        }
        return false;
    }
    bool short_press = button->start_press && uptime_ms - button->press_ms <= BOOT_MAX_MS;
    button->start_press = false;
    return short_press;
}

static void control_task(void *unused)
{
    (void)unused;
    controller_t car = {.status = {.state = "ready", .notice = ""}};
    uint32_t initial_revision;
    car_config_snapshot(&car.config, &initial_revision);
    uint8_t first_sample = board_track_raw();
    car.history[0] = car.history[1] = car.history[2] = first_sample;
    car.button.stable = car.button.observed = board_boot_pressed();
    car.previous_us = esp_timer_get_time();
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        esp_task_wdt_reset();
        int64_t now = esp_timer_get_time();
        float dt = (now - car.previous_us) / 1.0e6f;
        car.previous_us = now;

        uint8_t raw = board_track_raw();
        car.history[car.history_index] = raw;
        car.history_index = (car.history_index + 1) % 3;
        bool counts_ok = board_encoder_counts(car.status.raw_ticks) == ESP_OK;
        bool start = boot_event(&car, now / 1000LL, now);
        if (car.status.active) {
            update_tick_status(&car, raw);
            if (!counts_ok) {
                stop_run(&car, now, "encoder_io");
            } else if (dt > 0.075f) {
                stop_run(&car, now, "control_late");
            } else {
                run_step(&car, now, bound(dt, 0.001f, 0.025f));
            }
        } else {
            update_tick_status(&car, raw);
            stopped_step(&car, now);
            if (start && !car.restore_setup) {
                start_run(&car, raw, counts_ok);
                /* Radio shutdown happens with the wheels stopped. Reset the schedule after it. */
                wake = xTaskGetTickCount();
            }
        }
        publish(&car.status);
        if (xTaskGetTickCount() - wake > pdMS_TO_TICKS(CAR_CONTROL_MS * 2)) {
            wake = xTaskGetTickCount();
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(CAR_CONTROL_MS));
    }
}

void app_main(void)
{
    esp_err_t board_result = board_init();
    if (board_result != ESP_OK) {
        board_motor_cutoff();
        ESP_ERROR_CHECK(board_result);
    }
    ESP_ERROR_CHECK(nvs_flash_init());
    esp_err_t settings_result = settings_load(&saved_config);
    if (settings_result != ESP_OK && settings_result != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(TAG, "Stored configuration ignored: %s", esp_err_to_name(settings_result));
    }
    config_mutex = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(config_mutex ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(board_servo_output(saved_config.steer_center_us, saved_config.pan_center_us));
    esp_err_t web_result = setup_web_init();
    if (web_result != ESP_OK) {
        ESP_LOGE(TAG, "Setup Wi-Fi: %s", esp_err_to_name(web_result));
    }
    BaseType_t task_status = xTaskCreatePinnedToCore(control_task, "car_control", 6144, NULL, 8,
                                                     NULL, CONFIG_FREERTOS_NUMBER_OF_CORES - 1);
    ESP_ERROR_CHECK(task_status == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}
