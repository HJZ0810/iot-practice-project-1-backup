#include "board.h"
#include "ir_reply.h"
#include "pan_servo.h"
#include "white_exit.h"
#include "prepan_control.h"
#include "g2_inputs.h"
#include "ai_track.h"
#include "race_preview.h"
#include "cloud_control.h"
#include "course.h"
#include "race_nav.h"
#include "line_follow.h"
#include "mission.h"
#include "manual_drive.h"
#include "runtime_api.h"
#include "setup_web.h"
#include "lan_ota.h"
#include "servo_probe.h"
#include "imu.h"
#include "imu_health.h"

#include <math.h>
#include <string.h>
#include "esp_log.h"
#include "esp_attr.h"
#include "esp_random.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "race_lane.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs_flash.h"

enum {
    LOCAL_LEASE_US = 800000,
    RELAY_LEASE_US = 2000000,
    PREVIEW_TIMEOUT_US = 5000000,
    FINAL_BRAKE_US = 145000,
    CONTROL_LATE_US = 75000,
    TRACK_SAMPLE_US = 1000,
    TRACK_SAMPLE_CAPACITY = 8
};

typedef struct {
    test_action_t action;
    uint32_t epoch;
    int value, direction, aim, target_mm_s, laps, cruise_duty, right_addr;
    unsigned race_stop;
    bool relayed;
    bool prepan;
    int64_t deadline;
} test_command_t;

static const char *TAG = "gpio_test";
static portMUX_TYPE io_lock = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE track_samples_lock = portMUX_INITIALIZER_UNLOCKED;
static uint8_t track_samples[TRACK_SAMPLE_CAPACITY];
static uint32_t track_time_us[TRACK_SAMPLE_CAPACITY];
static uint32_t track_sample_sequence;
static car_status_t public_status = {.state = "startup", .notice = "waiting"};
static test_command_t remote;
static bool settings_busy;
static SemaphoreHandle_t config_mutex;
static car_config_t saved_config;
static course_profile_t saved_course;
static uint32_t config_revision = 1;

static bool drives(test_action_t action)
{
    return action == TEST_MOVE || action == TEST_TRACK || action == TEST_RACE || action == TEST_TARGET;
}

static bool patrols(test_action_t action)
{
    return action == TEST_TRACK || action == TEST_RACE;
}

static void invalidate_command(void)
{
    ++remote.epoch;
    remote.action = TEST_IDLE;
    public_status.ready = false;
}

bool car_race_active(void)
{
    portENTER_CRITICAL(&io_lock);
    bool race=remote.action==TEST_RACE || remote.action==TEST_TARGET ||
        ((public_status.competition==1 || public_status.competition==2) && !public_status.ready);
    portEXIT_CRITICAL(&io_lock);
    return race;
}

bool car_course_select(const char *body)
{
    course_profile_t candidate;
    if (!course_profile_parse(body, &candidate)) return false;
    portENTER_CRITICAL(&io_lock);
    bool ready = public_status.ready && remote.action == TEST_IDLE;
    if (ready) saved_course = candidate;
    portEXIT_CRITICAL(&io_lock);
    return ready;
}

bool car_test_command(test_action_t action, uint32_t epoch, int value, int direction, bool relayed)
{
    bool prepan=action==TEST_TARGET && (direction&TARGET_PREPAN);
    if(prepan) {
        if(!(direction&START_V2) || (direction&TARGET_FIXED))return false;
        direction &= ~TARGET_PREPAN;
    }
    unsigned race_stop=action==TEST_RACE ? 2 : 0;
    if (action==TEST_RACE && (direction&START_V2))
        direction &= ~(RACE_ANY|RACE_THROUGH|TRACK_TRACE);
    if (patrols(action) && (direction & TRACK_TRACE)) return false;
    if (action == TEST_TRACK && (direction & (TRACK_LEARN | TRACK_VERIFY)) && !course_record_available()) return false;
    int64_t now = esp_timer_get_time();
    int lease = relayed ? RELAY_LEASE_US : LOCAL_LEASE_US;
    bool boot_pressed = board_boot_pressed();
    bool accepted = false;
    portENTER_CRITICAL(&io_lock);
    if (action == TEST_STOP) {
        if (remote.action != TEST_STOP) {
            bool active = remote.action != TEST_IDLE;
            invalidate_command();
            if (active) {
                remote.action = TEST_STOP;
            }
        }
        accepted = true;
    } else if (epoch == remote.epoch && !boot_pressed) {
        if (action == TEST_KEEP) {
            accepted = (remote.action == TEST_MOVE && remote.relayed == relayed &&
                        now < remote.deadline && value == 0) || patrols(remote.action);
            if (accepted) {
                if (remote.action == TEST_MOVE) remote.deadline = now + lease;
                if (value != 0) {
                    remote.value = value;
                    remote.direction = (remote.direction & ~TRACK_DIFFERENTIAL) | (direction & TRACK_DIFFERENTIAL);
                }
            }
        } else if (action == TEST_SPEED) {
            if (direction==DUTY_UPDATE) {
                accepted=remote.action==TEST_TARGET && (remote.direction&START_V2);
                if (accepted) remote.cruise_duty=value;
            } else if (direction==2) {
                accepted = remote.action==TEST_TARGET && !(remote.direction&START_V2) && value>=10 && value<=public_status.target_max_cm_s;
                if (accepted) remote.target_mm_s = 10*value;
            } else {
                accepted = patrols(remote.action) && !(remote.direction & (TRACK_LEARN | TRACK_VERIFY));
                if (accepted) remote.value = value;
            }
        } else if (!settings_busy &&
                   (action!=TEST_MOVE || !manual_turn(direction) ||
                    (public_status.track_encoders==3 && public_status.imu_state==2)) &&
                   (action!=TEST_TARGET || (direction&START_V2) || value/10<=public_status.target_max_cm_s) &&
                   (action!=TEST_TARGET || !(direction&TARGET_FIXED) || public_status.imu_state==2) &&
                   ((!patrols(action) && action != TEST_TARGET) ||
                    ((!(direction & TRACK_VERIFY) || saved_course.id) &&
                     (!(direction & TRACK_MAP) || (saved_course.count && saved_course.verified)))) &&
                   ((action != TEST_RACE && action != TEST_TARGET) || public_status.track_encoders == 3) &&
                   ((public_status.ready && remote.action == TEST_IDLE) ||
                    (public_status.can_preview && (action == TEST_STEER || action == TEST_PAN || action == TEST_IR) &&
                     (remote.action == TEST_STEER || remote.action == TEST_PAN)))) {
            remote.aim = action == TEST_IR && remote.action == TEST_PAN ? remote.value : 0;
            remote.action = action;
            remote.prepan=prepan;
            // Target start: cm/s in the high decimal digits, left IR ID in units.
            // Legacy clients send only the ID, which keeps the configured speed.
            remote.value = action==TEST_TARGET ? value%10 : value;
            remote.target_mm_s = action==TEST_TARGET ? (value/10)*10 : 0;
            remote.laps=remote.cruise_duty=0;
            if (action==TEST_RACE && (direction & START_V2)) {
                remote.laps=(value-1)/100;
                remote.value=value-100*remote.laps;
            } else if (action==TEST_TARGET && (direction & START_V2)) {
                if(value>=1000) {
                    unsigned packed=value-1000;
                    remote.cruise_duty=packed/4;
                    remote.value=1+((packed%4)>>1);
                    remote.right_addr=1+(packed&1);
                } else {
                    remote.cruise_duty=(value-1)/2;
                    remote.value=value-2*remote.cruise_duty;
                    remote.right_addr=3-remote.value;
                }
                remote.target_mm_s=0;
            }
            remote.race_stop = race_stop;
            remote.direction = direction;
            remote.relayed = relayed;
            remote.deadline = now + (drives(action) ? lease :
                action==TEST_PAN && direction==1 ? 700000 : PREVIEW_TIMEOUT_US);
            public_status.ready = false;
            accepted = true;
        }
    }
    portEXIT_CRITICAL(&io_lock);
    return accepted;
}

void car_status_snapshot(car_status_t *status)
{
    portENTER_CRITICAL(&io_lock);
    *status = public_status;
    status->epoch = remote.epoch;
    portEXIT_CRITICAL(&io_lock);
}

void car_config_snapshot(car_config_t *config, uint32_t *revision)
{
    xSemaphoreTake(config_mutex, portMAX_DELAY);
    *config = saved_config;
    *revision = config_revision;
    xSemaphoreGive(config_mutex);
}

// Share the existing settings transaction. No new work in control_task.
bool car_flash_lock(void)
{
    if (xSemaphoreTake(config_mutex,0)!=pdTRUE) return false;
    portENTER_CRITICAL(&io_lock);
    bool ok=public_status.ready && remote.action==TEST_IDLE && !settings_busy;
    if (ok) {
        settings_busy=true;
        invalidate_command();
    }
    portEXIT_CRITICAL(&io_lock);
    if (!ok) xSemaphoreGive(config_mutex);
    return ok;
}

void car_flash_unlock(void)
{
    portENTER_CRITICAL(&io_lock);
    settings_busy=false;
    portEXIT_CRITICAL(&io_lock);
    xSemaphoreGive(config_mutex);
}

const char *car_config_commit(const car_config_t *candidate, uint32_t revision)
{
    xSemaphoreTake(config_mutex, portMAX_DELAY);
    portENTER_CRITICAL(&io_lock);
    bool ready = public_status.ready && remote.action == TEST_IDLE;
    settings_busy = ready;
    if (ready) {
        invalidate_command();
    }
    portEXIT_CRITICAL(&io_lock);
    const char *problem = NULL;
    if (!ready) {
        problem = "请停车后再保存参数";
    } else if (revision != config_revision) {
        problem = "参数已更新，请刷新后再保存";
    } else if (settings_save(candidate) == ESP_OK) {
        saved_config = *candidate;
        ++config_revision;
    } else {
        problem = "保存参数失败";
    }
    portENTER_CRITICAL(&io_lock);
    settings_busy = false;
    portEXIT_CRITICAL(&io_lock);
    xSemaphoreGive(config_mutex);
    return problem;
}

static test_command_t read_command(void)
{
    portENTER_CRITICAL(&io_lock);
    test_command_t command = remote;
    if (remote.action == TEST_STOP) {
        remote.action = TEST_IDLE;
    }
    portEXIT_CRITICAL(&io_lock);
    return command;
}

static void finish_command(uint32_t epoch)
{
    portENTER_CRITICAL(&io_lock);
    if (epoch == remote.epoch) {
        invalidate_command();
    }
    portEXIT_CRITICAL(&io_lock);
}

static void publish(car_status_t *status, uint32_t epoch)
{
    portENTER_CRITICAL(&io_lock);
    public_status = *status;
    public_status.ready &= !settings_busy && remote.action == TEST_IDLE && remote.epoch == epoch;
    public_status.can_preview &= !settings_busy && remote.epoch == epoch &&
        (remote.action == TEST_IDLE || remote.action == TEST_STEER || remote.action == TEST_PAN);
    portEXIT_CRITICAL(&io_lock);
}

static int pulse(float position, int left, int center, int right)
{
    return center + lroundf(position < 0 ? -position * (left - center) :
                                           position * (right - center));
}

/* A larger travel on one side should not also enlarge every central
   correction. Match the small-signal pulse slope, then continuously
   restore the calibrated travel as the command approaches full lock. */
static float steering_travel(float x, const car_config_t *c)
{
    float left = fabsf((float)c->steer_left_us - c->steer_center_us);
    float right = fabsf((float)c->steer_right_us - c->steer_center_us);
    float span = x < 0 ? left : right;
    float ratio = fmaxf(0.48f, fminf(left,right)/fmaxf(1,span));
    float t = fminf(1, fmaxf(0,(fabsf(x)-0.12f)/0.74f));
    return x * (ratio + (1-ratio)*t*t*(3-2*t));
}

typedef struct {
    float on_s, separate_s, clear_s;
    bool isolated;
} edge_monitor_t;

/* Require a stuck edge AND a spatially separate moving line. A real long
   bend or an isolated endpoint by itself must never disable a channel. */
static uint8_t isolate_edge(edge_monitor_t *m, uint8_t track, unsigned bit, float dt)
{
    if (!(track & bit)) {
        m->clear_s += dt;
        if (m->clear_s >= 0.055f) *m = (edge_monitor_t){0};
    } else {
        m->clear_s = 0;
        m->on_s = fminf(2, m->on_s+dt);
        if ((track & 0x3c) && !(track & (bit==1 ? 2 : 64)) && track!=0xff)
            m->separate_s = fminf(1,m->separate_s+dt);
        if (m->on_s >= 0.85f && m->separate_s >= 0.10f) m->isolated = true;
    }
    return m->isolated ? bit : 0;
}

static esp_err_t motors(const car_config_t *c, car_status_t *status,
                        const float duty[2], bool brake, unsigned wheel_brakes)
{
    status->duty_pct[0] = duty[0];
    status->duty_pct[1] = duty[1];
    float ab[2];
    g2_bridge_duty(c,duty,ab);
    return board_motor_output_mask(ab[0],ab[1],g2_brake_mask(c,wheel_brakes,brake));
}

static void listen_ir(car_status_t *status,ir_reply_t *rx,mission_t *mission)
{
    uint8_t data[16];
    // Bounded drain for a reply split across two UART reads.
    for (unsigned part=0;part<2;part++) {
        unsigned count = board_ir_read(data, sizeof(data));
        if (!count) break;
        uint32_t now=(uint32_t)(esp_timer_get_time()/1000);
        ir_reply_feed(rx,status->ir_rx,data,count,now);
        bool bound=status->competition==2 && mission->ir_started &&
            mission->ir_active && status->ir_attempt==mission->shot_count &&
            now-status->ir_tx_ms<=1500;
        if(rx->ack) {
            status->ir_ack_ms=now;
            status->ir_ack_count++;
            status->ir_ack_bound=bound;
            status->ir_ack_side=bound ? status->ir_side : 0;
            if(bound)mission->ir_acked=true;
        }
        if (count<sizeof(data)) break;
    }
}

static float mission_wheel_duty(const car_config_t *c, float speed, float actual, float dt,
                                float *integral)
{
    if (speed <= 0) {
        *integral = 0;
        return 0;
    }
    float error = (speed - actual) * 0.001f;
    float feed = c->breakaway_pct + c->wheel_ff * speed * 0.001f + c->wheel_kp * error;
    *integral = fminf(c->max_duty_pct, fmaxf(-c->breakaway_pct,
        *integral + c->wheel_ki * error * dt));
    float demand = feed + *integral;
    return fminf(c->max_duty_pct, fmaxf(0, demand));
}

static void capture_track_sample(void *unused)
{
    (void)unused;
    uint8_t raw = board_track_raw();
    uint32_t time_us = (uint32_t)esp_timer_get_time();
    portENTER_CRITICAL(&track_samples_lock);
    unsigned index = track_sample_sequence % TRACK_SAMPLE_CAPACITY;
    track_samples[index] = raw;
    track_time_us[index] = time_us;
    ++track_sample_sequence;
    portEXIT_CRITICAL(&track_samples_lock);
}

static size_t read_track_samples(uint32_t *cursor, uint8_t *output, uint32_t *time_us, unsigned *missed)
{
    portENTER_CRITICAL(&track_samples_lock);
    uint32_t end = track_sample_sequence;
    size_t count = end - *cursor;
    *missed = count > TRACK_SAMPLE_CAPACITY ? count - TRACK_SAMPLE_CAPACITY : 0;
    if (count > TRACK_SAMPLE_CAPACITY) {
        count = TRACK_SAMPLE_CAPACITY;
    }
    for (size_t i = 0; i < count; ++i) {
        unsigned index = (end - (uint32_t)count + (uint32_t)i) % TRACK_SAMPLE_CAPACITY;
        output[i] = track_samples[index];
        time_us[i] = track_time_us[index];
    }
    *cursor = end;
    portEXIT_CRITICAL(&track_samples_lock);
    return count;
}

static void IRAM_ATTR control_task(void *unused)
{
    ir_reply_t rx={0};
    (void)unused;
    car_config_t config = saved_config;
    float pan_position=config.pan_center_us;
    car_status_t status = {.state = "idle", .notice = ""};
    line_follower_t follower = {0};
    edge_monitor_t edges[2] = {0};
    ai_observer_t ai = {0};
    course_run_t course = {0};
    blank_nav_t blank={0};
    static race_memory_t memory;
    static race_nav_t navigator; /* single owner, off the control stack */
    bool navigating=false;
    course_profile_t profile = {0};
    mission_t mission = {0};
    uturn_t uturn={0};
    float last_rate=0;
    car_config_t competition_config = {0};
    float mission_distance = 0, mission_wheel_delta = 0, wheel_speed[2] = {0};
    float path_mm=0, yaw_mrad=0;
    imu_sample_t previous_imu={0};
    turn_heading_t heading={0};
    float pivot_drift=0,pivot_left=0,pivot_right=0;
    float integral[2] = {0}, mission_speed = 0;
    int64_t mission_started = 0, wheel_changed[2] = {0};
    int64_t demand_since=0;
    float wheel_turn_deg=0;
    gray_stream_t gray = {0};
    wheel_check_t wheels = {0};
    uint32_t track_cursor = 0;
    bool driving = false;
    int32_t previous_ticks[2] = {0};
    uint8_t previous_valid = 0;
    float ramp = 0;
    int64_t previous = esp_timer_get_time();
    int64_t lost_at = 0, brake_until = 0, ir_preview_until = 0;
    TickType_t wake = xTaskGetTickCount();
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

    for (;;) {
        esp_task_wdt_reset();
        int64_t now = esp_timer_get_time();
        int64_t dt = now - previous;
        previous = now;
        if (xSemaphoreTake(config_mutex, 0) == pdTRUE) {
            config = saved_config;
            xSemaphoreGive(config_mutex);
        }

        uint8_t raw_samples[TRACK_SAMPLE_CAPACITY];
        unsigned skipped;
        uint32_t sample_time_us[TRACK_SAMPLE_CAPACITY];
        size_t raw_count = read_track_samples(&track_cursor, raw_samples, sample_time_us, &skipped);
        size_t captured_count = raw_count;
        uint8_t unfiltered[TRACK_SAMPLE_CAPACITY];
        if (skipped) gray.ready = false;
        for (size_t i=0; i<captured_count; ++i) {
            uint8_t bits = raw_samples[i];
            unfiltered[i] = bits;
            raw_samples[i] = gray_push(&gray, bits, sample_time_us[i]);
        }
        if (!raw_count) raw_samples[raw_count++] = gray.out;
        status.raw_track = gray.last;
        uint8_t filtered = gray.out;
        status.track = mission_track_normalize(filtered, &config);
        line_observation_t line = {0};
        int32_t raw_ticks[2];
        uint8_t physical_encoders = board_encoder_counts(raw_ticks);
        uint8_t valid_encoders = g2_decode_wheels(&config,raw_ticks,physical_encoders,status.ticks);

        bool track_odometry = false, encoder_step_valid = false, signed_step_valid = false;
        float wheel_mm[2] = {0};
        float track_step_mm = 0, track_wheel_delta_mm = 0;
        if ((valid_encoders & previous_valid) == 3) {
            float left_mm = ((int64_t)status.ticks[0] - previous_ticks[0]) *
                            (1000.0f / config.left_ticks_per_m);
            float right_mm = ((int64_t)status.ticks[1] - previous_ticks[1]) *
                             (1000.0f / config.right_ticks_per_m);
            float max_mm = 2.0f + 0.0045f * dt;
            if (fabsf(left_mm) <= max_mm && fabsf(right_mm) <= max_mm) {
                signed_step_valid = true;
                wheel_mm[0] = left_mm;
                wheel_mm[1] = right_mm;
            }
            if (left_mm >= 0 && right_mm >= 0 && left_mm <= max_mm && right_mm <= max_mm) {
                encoder_step_valid = true;
                track_step_mm = 0.5f * (left_mm + right_mm);
                track_wheel_delta_mm = left_mm - right_mm;
                float faster = fmaxf(left_mm, right_mm);
                track_odometry = faster <= 1.0f || fminf(left_mm, right_mm) >= 0.18f * faster;
            }
        }
        previous_ticks[0] = status.ticks[0];
        previous_ticks[1] = status.ticks[1];
        previous_valid = valid_encoders;
        if (!wheel_check(&wheels, status.duty_pct, wheel_mm, dt)) {
            track_odometry = encoder_step_valid = false;
        }
        status.encoder_levels = board_encoder_levels();
        for (unsigned i = 0; i < 2; ++i) {
            if (wheel_mm[i] != 0) wheel_changed[i] = now;
        }

        int min_mark = config.lap_source ? config.bar_min_mm :
                       (int)fminf(config.bar_min_mm, config.gate_min_mm);
        status.target_max_cm_s = (uint8_t)fminf(70, min_mark*100 / CAR_MARK_OBSERVE_MS);
        test_command_t command = read_command();
        imu_stationary_allowed(command.action==TEST_IDLE && !driving && !wheel_mm[0] && !wheel_mm[1]);
        imu_sample_t imu=imu_snapshot();
        bool fresh=imu.state==2 && previous_imu.state==2 && imu.generation==previous_imu.generation;
        float gyro_step=fresh ? (imu.yaw_deg-previous_imu.yaw_deg)*17.453293f : 0;
        previous_imu=imu;
        status.imu_fault=imu.fault; status.imu_state=imu.state; status.yaw_rate=lroundf(imu.dps);
        status.turn_error=status.uturn_side ? 180-status.uturn_deg : 0;
        if (command.action != TEST_IR) ir_preview_until = 0;
        bool boot = board_boot_pressed();
        if (!driving || !patrols(command.action)) {
            line = line_observe(&config, status.track, 0, false);
        }
        bool motor_ok = board_motors_available();
        const char *stop = NULL;
        if (!motor_ok) {
            stop = "motor_fault";
        } else if (boot) {
            stop = "boot_stop";
        } else if (command.action == TEST_STOP) {
            stop = "stopped";
        } else if (drives(command.action)) {
            if (command.action == TEST_MOVE && now >= command.deadline) {
                stop = "link_timeout";
            } else if (dt > CONTROL_LATE_US) {
                stop = "control_late";
            }
        } else if (command.action != TEST_IDLE && now >= command.deadline) {
            stop = "preview_done";
        }

        if (!stop && drives(command.action) && !driving) {
            driving = true;
            lost_at = 0;
            ramp = 0;
            follower = (line_follower_t){0};
            wheels=(wheel_check_t){0};
            memset(edges, 0, sizeof(edges));
            ai = (ai_observer_t){0};
            if(command.action==TEST_RACE || command.action==TEST_TARGET)preview_reset();
            mission_reset(&mission);
            blank=(blank_nav_t){0};
            mission_started = now;
            uturn=(uturn_t){0}; last_rate=0;
            status.uturn_side=0; status.uturn_deg=0; status.turn_error=0;
            status.cruise_duty=0;
            status.race_stop=command.race_stop;
            status.race_through=false;
            demand_since=0;
            for (int i=0;i<3;i++) status.patch_mm[i]=-1;
            path_mm=yaw_mrad=0;
            status.path_epoch=command.epoch;
            status.finish_mm=-1;
            status.patch_wait=status.fixed_ir=false;
            pivot_drift=0; heading=(turn_heading_t){.seen=imu.state==2 ||
                (command.action==TEST_TARGET && (command.direction&TARGET_FIXED)) ||
                (command.action==TEST_MOVE && manual_turn(command.direction))};
            status.patch_run=command.action==TEST_TARGET ? command.epoch : 0;
            status.patch_left=command.action==TEST_TARGET ? command.value : 0;
            status.patch_travel=0;
            wheel_turn_deg=0;
            mission_distance = mission_speed = mission_wheel_delta = 0;
            for (unsigned i = 0; i < 2; ++i) {
                wheel_speed[i] = integral[i] = 0;
                wheel_changed[i] = now;
            }
            status.competition = command.action == TEST_TARGET ? 2 : (command.action == TEST_RACE ? 1 : 0);
            status.competition_goal = 0;
            status.elapsed_ms = status.lap_count = status.shots = status.last_patch = status.mission_phase = 0;
            memset(status.lap_ms, 0, sizeof(status.lap_ms));
            if (status.competition) {
                competition_config = config;
                competition_config.mode = status.competition == 2;
                if (command.laps) competition_config.race_laps=command.laps;
                if (command.action==TEST_RACE) mission_race_start(&mission);
                if (competition_config.mode) {
                    mission.target_laps=1+(command.direction & 7);
                    mission.ir_repeat=(command.direction&TARGET_REPEAT)!=0;
                    mission.prepan=command.prepan;
                    mission.fixed_ir=status.fixed_ir=(command.direction&TARGET_FIXED)!=0;
                    mission.pause_at_patch=mission.fixed_ir || mission.ir_repeat;
                    status.patch_wait=mission.pause_at_patch;
                    competition_config.left_addr = command.value;
                    competition_config.right_addr = (command.direction&START_V2) ?
                        command.right_addr : 3-command.value;
                    status.ir_addr = 0;
                    status.ir_rx[0] = '\0';
                }
                status.competition_goal = competition_config.mode ? mission.target_laps : (unsigned)competition_config.race_laps;
            }
            status.track_missed = status.track_loop_us = status.track_ai_peak_us = 0;
            bool course_allowed = patrols(command.action) || command.action == TEST_TARGET;
            if (course_allowed && (command.direction & (TRACK_LEARN | TRACK_VERIFY | TRACK_MAP))) {
                portENTER_CRITICAL(&io_lock);
                profile = saved_course;
                portEXIT_CRITICAL(&io_lock);
            } else profile.count = profile.id = 0;
            // Preserve the manually selected start. race_nav_start uses
            // the recorded direction and origin only for marked profiles.
            if (status.competition && profile.count) {
                competition_config.lap_length_mm = profile.count * COURSE_BIN_MM;
            }
            mission.prepan_deferred=command.action==TEST_TARGET && mission.prepan &&
                !mission.fixed_ir && (command.direction&TRACK_MAP) && profile.verified;
            if (command.action==TEST_RACE || command.action==TEST_TARGET) race_memory_start(&memory,competition_config.lap_length_mm);
            course_start(&course, course_allowed ? command.direction : 0, command.epoch);
            navigating=patrols(command.action) && course.mode==TRACK_MAP;
            if (navigating || (command.action==TEST_TARGET && course.mode==TRACK_MAP))
                race_nav_start(&navigator,&profile);
            if (command.action==TEST_TARGET && course.mode==TRACK_MAP)
                white_nav_prepare(&navigator,&profile);
            navigator.sprint=((navigating && mission.continuous_line) ||
                (command.action==TEST_TARGET && course.mode==TRACK_MAP && command.cruise_duty>=80)) &&
                profile.id==13 && profile.count==99;
            status.notice = "";
        }
        float steer = 0, pan = 0, left = 0, right = 0;
        int pan_override = 0;
        bool brake = now < brake_until;
        status.state = "idle";
        status.track_speed = config.track_straight_duty;
        status.requested_speed = config.track_straight_duty;
        status.track_differential = false;
        status.track_ai = false;
        status.track_ai_us = 0;
        status.track_ai_used = false;
        status.tail_active = false;
        status.drift_phase=status.drift_source=0;
        status.track_ai_inferred = false;
        status.track_preview_enabled = false;
        status.track_preview_slow = false;
        status.track_odometry = false;
        status.measured_mm_s = 0;
        status.track_rejoining = false;
        status.map_control = false;
        status.bridging=false;
        status.tail_remaining_mm=0;
        status.finish_extra_cm=config.finish_extra_cm;
        status.tail_offset_mm=config.tail_offset_mm;
        status.tail_clear_mm=config.tail_clear_mm;
        status.nav_direction = status.nav_confidence = status.nav_weight = 0;
        status.isolated_edges = 0;
        status.track_encoders = valid_encoders;
        status.pan_left_deg=config.pan_left_deg;
        status.pan_right_deg=config.pan_right_deg;
        status.pivot_left_deg=config.pivot_left_deg;
        status.pivot_right_deg=config.pivot_right_deg;
        status.ir_repeat=command.action==TEST_TARGET && mission.ir_repeat;
        status.prepan=command.action==TEST_TARGET && mission.prepan;
        status.prepan_side=status.prepan ? mission.prepan_side : 0;
        status.ir_frames=command.action==TEST_TARGET ? mission.frame_count : 0;
        status.pivot_rejoin=false;
        status.pivot_yaw=status.pivot_shift=0;
        float steer_request = 0, diff_request = 0;
        status.course_mode = (patrols(command.action) || command.action == TEST_TARGET) ? course.mode : 0;
        status.course_id = status.course_mode ? profile.id : 0;
        status.course_length_mm = profile.count * COURSE_BIN_MM;
        status.lap_length_mm = config.lap_length_mm;
        status.course_upload = course_upload_status();

        bool competing = command.action == TEST_RACE || command.action == TEST_TARGET;
        bool pivot=command.action==TEST_TARGET && mission_pivoting(&mission);
        bool rotating=command.action==TEST_MOVE && manual_turn(command.direction);
        if (fresh) last_rate=imu.dps;
        if (competing || rotating) {
            float delta=(pivot || rotating) ? spin_gap_mm(last_rate,heading.missing_us,dt) :
                wheel_mm[0]-wheel_mm[1];
            turn_heading_step(&heading,fresh,gyro_step,delta,dt);
        }
        bool imu_recovering=!fresh && heading.seen && heading.missing_us<=180000 &&
            imu.state!=1 && imu.fault!=IMU_TILT && imu.fault!=IMU_SATURATION;
        if (pivot) {
            pivot_left+=wheel_mm[0]; pivot_right+=wheel_mm[1];
            pivot_drift=.5f*(pivot_left+pivot_right);
            if (!stop && !signed_step_valid) stop="competition_encoder";
            wheel_mm[0]=wheel_mm[1]=0;
            track_step_mm=track_wheel_delta_mm=0;
        } else pivot_drift=pivot_left=pivot_right=0;
        float step_yaw=0;
        if (!stop && (competing || command.action==TEST_TRACK)) {
            // Passive estimate. Integrate by wheel distance at control rate,
            // so a missed browser poll does not discard a whole turn.
            float ds=fmaxf(0,.5f*(wheel_mm[0]+wheel_mm[1]));
            path_mm+=ds;
            float sa=.01f*status.steer_pct;
            float bend=copysignf(fmaxf(0,fabsf(sa)-.135f),sa);
            float delta=wheel_mm[0]-wheel_mm[1];
            if (command.action==TEST_TARGET)
                step_yaw=6.05f*bend*ds+7.f*delta;
            else
                step_yaw=2.2f*bend*ds+4.0f*delta;
            // The route is a centerline, not a log of stationary turns.
            if (fresh && !pivot && (config.imu_gain_pct || command.action==TEST_RACE)) step_yaw=gyro_step;
            yaw_mrad+=step_yaw;
            status.yaw_mrad=lroundf(yaw_mrad);
            status.path_mm=lroundf(path_mm);
        }
        if (!stop && (patrols(command.action) || (command.action==TEST_TARGET && !pivot))) {
            for (size_t i = 0; i < raw_count; ++i) {
                raw_samples[i] = mission_track_normalize(raw_samples[i], &config);
            }
            float elapsed = dt * 1.0e-6f;
            status.isolated_edges = isolate_edge(&edges[0],status.track,1,elapsed) |
                                    isolate_edge(&edges[1],status.track,128,elapsed);
            if (status.isolated_edges) {
                status.track &= ~status.isolated_edges;
                for (size_t i = 0; i < raw_count; ++i) raw_samples[i] &= ~status.isolated_edges;
            }
            status.track_missed = (uint16_t)fminf(UINT16_MAX, (unsigned)status.track_missed + skipped);
            status.track_loop_us = (uint16_t)fminf(UINT16_MAX, fmaxf(dt, status.track_loop_us));
        }
        mission_input_t mission_input = {0};
        if (!stop && competing) {
            float dt_s = dt * 1.0e-6f;
            mission_distance += encoder_step_valid ? track_step_mm : 0;
            if (encoder_step_valid) wheel_turn_deg+=(wheel_mm[0]-wheel_mm[1])*.36965f;
            // Equivalent differential travel across a 155 mm axle, including gap crossings.
            float equivalent=wheel_mm[0]-wheel_mm[1];
            if (fresh && config.imu_gain_pct && !pivot) equivalent=.85f*.155f*gyro_step+.15f*equivalent;
            mission_wheel_delta+=equivalent;
            for (unsigned i = 0; i < 2; ++i) {
                wheel_speed[i] += (wheel_mm[i] - wheel_speed[i] * dt_s) / (0.07f + dt_s);
            }
            mission_input = (mission_input_t){
                .ms = (uint32_t)((now - mission_started) / 1000),
                .distance_mm = mission_distance,
                .cruise_duty=command.cruise_duty,
                .pan_command_us=status.pan_us,
                .wheel_delta_mm = mission_wheel_delta,
                .imu_ok=fresh, .imu_recovering=imu_recovering,
                .yaw_deg=heading.degrees,.yaw_dps=imu.dps,
                .course_turn_deg=heading.degrees,
                .wheel_turn_deg=wheel_turn_deg,
                .encoders_ok=valid_encoders==3,.pivot_drift_mm=pivot_drift,
                .pivot_left_mm=pivot_left,.pivot_right_mm=pivot_right,
                .track = status.track,
                .wheels_still = now - wheel_changed[0] >= 120000 && now - wheel_changed[1] >= 120000,
            };
            if(pivot && mission.target_side>0 && mission.arc.leg==ARC_RETURN) {
                for(size_t j=0;j<captured_count;j++)
                    raw_samples[j]=mission_track_normalize(raw_samples[j],&config);
                mission_input.return_samples=raw_samples;
                mission_input.return_count=captured_count;
            }
            status.elapsed_ms = mission_input.ms;
            bool commanded_motion = status.duty_pct[0] >= 12 && status.duty_pct[1] >= 12;
            if (!commanded_motion) demand_since=0;
            else if (!demand_since) demand_since=now;
            bool stalled = commanded_motion && now-demand_since>950000 &&
                (now - wheel_changed[0] > 950000 || now - wheel_changed[1] > 950000);
            if (valid_encoders != 3 || stalled || (!pivot && wheels.unreliable)) stop = "competition_encoder";
            if (!pivot && course.mode==TRACK_MAP && !mission.continuous_line) {
                bool wide=mission_track_wide(status.track,&config);
                bool obscured=!status.track || (command.action==TEST_TARGET && wide);
                bool entry=(status.track&0x3c) && !(status.track&0x81) && !wide;
                bool follow=command.action==TEST_TARGET && mission.phase==CAR_FOLLOW &&
                    !mission.rejoining && !mission.patch.bars && !mission.patch.on_bar &&
                    mission.lap.phase==LAP_CLEAR && !wide;
                float speed=.5f*(wheel_speed[0]+wheel_speed[1]);
                if (follow) {
                    // Keep a valid two-channel bend entry. Only a brief
                    // move to the next single sensor may borrow its lock.
                    bool shoulder=(status.track==0x02 || status.track==0x40);
                    mission_input.map_bridge=white_nav_step(&blank,&navigator,&course,&profile,
                        !status.track,entry,shoulder,encoder_step_valid,dt_s,
                        track_step_mm,equivalent,speed,competition_config.gate_max_mm);
                } else {
                    mission_input.map_bridge=blank_nav_step(&blank,&navigator,&course,&profile,
                        obscured,entry,encoder_step_valid,dt_s,track_step_mm,equivalent,
                        speed,competition_config.gate_max_mm);
                }
                mission_input.straight_bridge=blank.anchored && blank.tangent;
                if (mission.white.active && mission.white.returned) mission_input.map_bridge=false;
                mission_input.gap_steer=blank.steer;
            }
        }
        if (!stop && patrols(command.action)) {
            status.state = "track";
            status.track_speed = command.value ? command.value : config.track_straight_duty;
            status.requested_speed = status.track_speed;
            status.track_differential = (command.direction & 1) != 0;
            status.track_ai = (command.direction & 2) != 0;
            float elapsed=dt*1e-6f;
            course_guidance_t guidance = {.speed = status.track_speed};
            bool map_odometry = encoder_step_valid && (follower.duty < 25 ||
                (now - wheel_changed[0] < 240000 && now - wheel_changed[1] < 240000));
            // Map turn samples are wheel-difference millimetres per 100 mm.
            // Substitute the measured rotation of the 155 mm axle when
            // available. Never integrate stale yaw across an IMU generation.
            float map_turn=(course.mode || command.action==TEST_RACE) ?
                nav_turn_mm(track_step_mm,track_wheel_delta_mm,imu.dps,
                    elapsed,fresh && config.imu_gain_pct && map_odometry) : 0;
            bool grip_run=command.action==TEST_RACE;
            bool clean=track_odometry && map_odometry && fresh && config.imu_gain_pct &&
                !status.isolated_edges && elapsed>0 && elapsed<=.020f;
            float preview_step=track_step_mm;
            if (grip_run && (!course.mode || navigator.sprint))
                preview_step=race_memory_step(&memory,track_step_mm,status.track,map_odometry);
            // The task-one switch only adds the original course_tail pulse.
            // Keep the same navigation, learning and exit controller in both runs.
            bool tail_enabled=grip_run && (command.direction&TRACK_TAIL) && clean &&
                status.track_differential && config.tail_peak_pct && !follower.rejoin_pending &&
                !follower.catch_s && !follower.loss_s && !follower.rebound_s &&
                !race_obscured(status.track) && !follower.patch_active &&
                !mission.parking && mission.lap.phase==LAP_CLEAR && !mission_input.map_bridge;
            if (course.mode || (command.direction & TRACK_TAIL)) {
                line_observation_t optics = line_observe(&config, status.track, 0, false);
                if (navigating) {
                    if (grip_run) {
                        guidance=race_map_step(&navigator,&course,&profile,status.track_speed,map_odometry,
                            elapsed,preview_step,map_turn,optics,follower.speed_mm_s,status.track,true);
                        if (race_obscured(status.track)) optics=(line_observation_t){0};
                    } else guidance=race_nav_update(&navigator,&course,&profile,status.track_speed,
                        map_odometry,elapsed,preview_step,map_turn,optics,follower.speed_mm_s);
                    guidance=course_tail(&course,guidance,tail_enabled,
                        track_odometry,elapsed,optics,follower.steering,follower.speed_mm_s,true);
                } else guidance = course_guidance(&course, &profile, status.track_speed,
                    tail_enabled, course.mode ? map_odometry : track_odometry,
                    dt * 1.0e-6f, track_step_mm, map_turn, optics,
                    follower.steering, follower.speed_mm_s);
            }
            bool learned=false;
            if (grip_run && !course.mode) {
                bool stable=clean && !follower.rejoin_pending && !follower.loss_s &&
                    !race_obscured(status.track) && !follower.patch_active && !follower.rebound_s &&
                    fabsf(imu.dps)<115 && status.track_differential && status.track_speed>=80;
                learned=race_memory_guide(&memory,mission.lap_count,track_step_mm,map_turn,
                    follower.steering,follower.speed_mm_s,stable,
                    line_observe(&config,status.track,0,false),&guidance);
            }
            if (course.capturing && course.complete) stop = "course_complete";
            if (course.capturing && course.invalid) stop = "course_invalid";
            status.track_speed = guidance.speed;
            status.map_control = guidance.locked;
            if (navigating) {
                status.nav_direction=navigator.direction;
                status.nav_confidence=(uint8_t)navigator.confidence;
            }
            bool feedback_odometry = guidance.locked ? map_odometry : track_odometry;
            line_feedback_t feedback = grip_run && navigating ?
                race_map_feedback(guidance,status.track_speed,status.track_differential,elapsed,
                    track_step_mm,track_wheel_delta_mm,imu.dps,fresh && config.imu_gain_pct>0,
                    track_odometry,map_odometry,status.isolated_edges) : (line_feedback_t){
                .traveled_mm = feedback_odometry ? track_step_mm : 0,
                .wheel_delta_mm = track_wheel_delta_mm,
                .yaw_dps=imu.dps, .gyro_valid=fresh && config.imu_gain_pct>0,
                .odometry_valid = feedback_odometry,
                .course_steer = guidance.steer, .course_curvature = guidance.curvature,
                .course_locked = guidance.locked, .course_assist = guidance.assist,
                .map_blend = guidance.blend,
                .recording = course.capturing, .tail_split = guidance.split,
                .race_patch=command.action==TEST_RACE && !status.isolated_edges,
                .sprint=grip_run &&
                    status.track_differential && status.track_speed>=80,
                .pace_lock=navigating && guidance.pace_lock && map_odometry && track_odometry &&
                    !status.isolated_edges && elapsed>0 && elapsed<=.020f,
                .learned=learned,.road_dps=guidance.road_dps,
                .unmapped_sprint=grip_run && !course.mode,
                .exit100=grip_run && !course.mode && !(command.direction&TRACK_MAP) &&
                    status.requested_speed==100 && status.track_differential,
            };
            race_optical_ai(&ai,&feedback,&follower,raw_samples,sample_time_us,captured_count,skipped,
                status.track_ai && !(feedback.race_patch && race_obscured(status.track)),
                &status.track_ai_us,&status.track_ai_peak_us);
            status.track_ai_inferred=ai.inferred;
            bool race_gap=false;
            if (command.action==TEST_RACE) {
                mission_count_race_lap(&mission,&competition_config,mission_input);
                race_gap=!status.track && !mission.seen_line && competition_config.launch_on_white &&
                    mission_input.ms<4800 && mission_distance<competition_config.gate_max_mm;
            }
            feedback.entry_pulse=tail_enabled && !race_gap && !mission.parking && status.track_speed>=70;
            if (!feedback.entry_pulse) feedback.tail_split=0;
            if (race_gap) {
                follower.tail_time=follower.tail_release=follower.tail_lock=follower.tail_split_used=0;
                follower.tail_spent=false;
            }
            // Do not train the recovery controller on the intentional gap.
            line_output_t output={0};
            if (!race_gap) output=race_lane_step(&follower, &config, status.track,
                raw_samples, raw_count, elapsed, status.track_speed, status.track_differential, feedback);
            // This tick belongs to the lap just sampled, even when the
            // lap counter advanced between guidance and actuation.
            if (grip_run && !course.mode && (output.recovering || follower.loss_s>0 ||
                follower.rebound_s>0 || follower.sway_s>0 || status.isolated_edges))
                memory.rejected=true;
            if (output.bridging) {
                status.bridging=true;
                status.state="race_gate";
                race_gap=true;
            }
            if (navigating) {
                status.nav_weight=(uint8_t)(100*output.route_weight);
                status.map_control=((navigator.direction!=0 || guidance.pace_lock) && status.nav_weight>4) ||
                    (feedback.sprint && follower.pace_carry && feedback.pace_lock);
            }
            if (grip_run && !course.mode)
                status.nav_weight=learned ? (uint8_t)(100*output.route_weight) : 0;
            status.track_ai_used = output.ai_used;
            if (output.tail_active && !course.tail_applied) ++course.tail_events;
            course.tail_applied = status.tail_active = output.tail_active;
            status.track_preview_enabled = status.track_differential && config.track_preview_cm > 0;
            status.track_preview_slow = status.track_preview_enabled && follower.preview_reducing;
            status.track_odometry = follower.odometry_s >= 0.040f;
            if (status.track_odometry)
                status.measured_mm_s = (uint16_t)fminf(9999, fmaxf(0, follower.speed_mm_s));
            status.track_rejoining = follower.rejoin_pending;
            steer_request = output.steering_target;
            diff_request = output.differential_target_duty * 0.01f;
            line = output.line;
            steer = output.steering;
            left = output.left_duty;
            right = output.right_duty;
            brake = output.brake;
            if (grip_run) {
                bool selected=preview_selected(true,course.mode!=0 || (command.direction&TRACK_MAP),
                    status.requested_speed,status.track_ai,status.track_differential);
                bool tail=(command.direction&TRACK_TAIL) && config.tail_peak_pct;
                if (selected && clean && !stop && !race_gap && !brake && !output.recovering &&
                    !output.bridging && !mission.parking && !follower.patch_active &&
                    !follower.rejoin_pending && !follower.loss_s && !follower.rebound_s &&
                    !status.isolated_edges && status.track_odometry && valid_encoders==3 &&
                    captured_count && !skipped && !race_obscured(status.track) &&
                    (uint32_t)(esp_timer_get_time()-imu.us)<20000 && config.left_ticks_per_m==7575 &&
                    config.right_ticks_per_m==7575 && config.dark_high && !config.reverse_sensors) {
                    preview_observation_t obs={
                        .steer=(int16_t)(steer_request*1000)*.001f,
                        .diff=(int16_t)(diff_request*1000)*.001f,
                        .yaw=(int16_t)(imu.dps*10)*.1f,.speed=status.measured_mm_s,
                        .left_ticks=status.ticks[0],.right_ticks=status.ticks[1],
                        .request=status.requested_speed,.line=line.mask,
                        .raw=unfiltered[captured_count-1],.pulse=output.tail_active};
                    preview_drive_t drive={steer,left,right};
                    unsigned cost;
                    bool release=follower.exit_gain>0 || follower.return_guard_s || follower.exit_guard_s || follower.sway_s ||
                        follower.catch_s || follower.reverse_catch_s || follower.gyro_trust<.9f;
                    if (race_preview_apply(obs,tail,release,.01f*config.track_diff_assist_pct,
                                     (uint32_t)now,(uint32_t)dt,&drive,&cost)) {
                        steer=drive.steer;left=drive.left;right=drive.right;
                        status.track_ai_used=true;
                    }
                    if(cost){
                        status.track_ai_inferred=true;
                        status.track_ai_us=(uint16_t)fminf(65535,status.track_ai_us+cost);
                        if(status.track_ai_us>status.track_ai_peak_us)status.track_ai_peak_us=status.track_ai_us;
                    }
                } else preview_gap();
            }
            if (brake || output.recovering) {
                status.state = output.recovering ? "recovering" : "seeking";
            }
            if (!race_gap && (brake || output.recovering || !line.mask)) {
                if (!lost_at) {
                    lost_at = now;
                }
                if (!guidance.locked && (output.exhausted || now - lost_at >= TRACK_LOSS_STOP_MS * 1000LL)) {
                    stop = "line_lost";
                }
            } else {
                lost_at = 0;
            }
            if (command.action == TEST_RACE) {
                mission.seen_line |= line.mask != 0;
                if (!mission.seen_line && !status.track && competition_config.launch_on_white &&
                    (mission_input.ms>=4800 || mission_distance>=competition_config.gate_max_mm))
                    stop="start_line_missing";
                if (race_gap && !output.bridging) {
                    // Configured launch on white is distinct from crossing at speed.
                    steer=0;
                    left=right=follower.duty=drive_ramp_duty(follower.duty,fminf(24,status.track_speed),
                        config.track_accel_pct_s,elapsed);
                    brake=false; status.bridging=true; status.state="race_gate";
                }
            }
        } else if (!stop && command.action == TEST_TARGET) {
            if (command.target_mm_s) competition_config.target_mm_s = command.target_mm_s;
            status.target_mm_s = competition_config.target_mm_s;
            status.cruise_duty=command.cruise_duty;
            if (command.cruise_duty) status.requested_speed=status.track_speed=command.cruise_duty;
            course_guidance_t guidance={0};
            status.measured_mm_s=(uint16_t)fminf(9999,fmaxf(0,.5f*(wheel_speed[0]+wheel_speed[1])));
            bool map_odometry=encoder_step_valid && (follower.duty<25 ||
                (now-wheel_changed[0]<240000 && now-wheel_changed[1]<240000));
            // Preview masks model input only. The optics still own marker detection.
            unsigned ahead_mm = 0;
            char preview = 0;
            line=line_observe(&competition_config,status.track,0,false);
            if (course.mode == TRACK_MAP && pivot) {
                status.nav_direction=navigator.direction;
                status.nav_confidence=(uint8_t)navigator.confidence;
            }
            if (course.mode == TRACK_MAP && !pivot) {
                float turn_mm=nav_turn_mm(track_step_mm,track_wheel_delta_mm,imu.dps,
                    dt*1e-6f,fresh && config.imu_gain_pct && map_odometry);
                float step=navigator.sprint ?
                    race_memory_step(&memory,track_step_mm,status.track,map_odometry) : track_step_mm;
                // B is a pair of bars; its saved position is the centre, not the first bar.
                // Use only centre-verified observations to correct the target map.
                guidance=race_map_step(&navigator,&course,&profile,status.track_speed,map_odometry,
                    dt*1e-6f,step,turn_mm,line,follower.speed_mm_s,status.track,false);
                status.nav_direction=navigator.direction;
                status.nav_confidence=(uint8_t)navigator.confidence;
                if (course.phase==COURSE_LOCKED && navigator.direction) {
                    int length=profile.count*COURSE_BIN_MM;
                    ahead_mm=length;
                    for (unsigned i=0;i<profile.patch_count;i++) {
                        int gap=((int)profile.patches[i].mm-(int)navigator.position)*navigator.direction;
                        if (gap<0) gap+=length;
                        if ((unsigned)gap<ahead_mm) {
                            ahead_mm=gap;
                            preview=profile.patches[i].kind;
                        }
                    }
                }
            }
            /*
             * Delay map pre-pan until the signed gyro motion agrees with
             * the map bend that precedes the next unseen target. This keeps
             * the straight approach visually neutral while leaving enough
             * distance to settle the selected servo angle.
             */
            if (mission.prepan_deferred && mission.phase==CAR_FOLLOW &&
                !mission.prepan_side && mission.finish_target_mm<=0 && encoder_step_valid && course.mode==TRACK_MAP &&
                course.phase==COURSE_LOCKED) {
                uint32_t hold=mission.prepan_turn_ms;
                int side=0;
                uint32_t tick_ms=(uint32_t)fminf(50.0f,fmaxf(1.0f,dt*0.001f));
                if (prepan_curve_entry(preview,ahead_mm,true,fresh,
                        config.imu_gain_pct>0, guidance.curvature,imu.dps,
                        mission.seen_targets,tick_ms,&hold,&side)) {
                    mission.prepan_side=side;
                    mission.prepan_turn_ms=0;
                } else {
                    mission.prepan_turn_ms=hold;
                }
            } else {
                mission.prepan_turn_ms=0;
            }
            // Map chooses a candidate, optics authorize the actual frame.
            // A moving single frame must not depend on a map, servo readiness
            // or a 100% request. Only the early trigger requires all three sensors.
            bool single=!mission.fixed_ir && !mission.ir_repeat && !mission.pause_at_patch;
            bool fast=single && !mission.rejoining && mission.lap.phase==LAP_CLEAR;
            mission_input.map_fast_target=fast;
            bool marker_zone=false,has_white=false,near_white=false;
            bool map_trusted=course.phase==COURSE_LOCKED && encoder_step_valid;
            // An uncertain pose can veto learning input, never arm a frame.
            if (course.mode==TRACK_MAP && navigator.direction && profile.count &&
                (map_trusted || course.phase==COURSE_DEGRADED)) {
                float length=profile.count*COURSE_BIN_MM;
                for (unsigned i=0;i<profile.patch_count;i++) {
                    char kind=profile.patches[i].kind;
                    float gap=(profile.patches[i].mm-navigator.position)*navigator.direction;
                    if (gap>.5f*length) gap-=length;
                    if (gap<-.5f*length) gap+=length;
                    float range=fabsf(gap);
                    // B and C are centered in a long gap. Include the entry
                    // and exit shoulders, in either direction across the seam.
                    if (kind=='C') {
                        has_white=true;
                        if (range<=500) near_white=true;
                    }
                    if (range<=(kind=='A' ? 260 : 500)) marker_zone=true;
                    if (map_trusted && fast && mission.prepan_deferred && mission.prepan_side &&
                        mission.phase==CAR_FOLLOW && mission.finish_target_mm<=0 &&
                        fresh && config.imu_gain_pct && range<=380 &&
                        prepan_target_side(kind)==mission.prepan_side)
                        mission_input.mark_side=mission.prepan_side;
                }
            }
            // blank_nav_step can predict through *any* loss. Its success is
            // not evidence of a C patch. Only a bound C entry owns the lane.
            if (has_white && !blank.anchored && !near_white && !mission.rejoining &&
                !mission.patch.bars && !mission.patch.on_bar && mission.lap.phase==LAP_CLEAR) {
                mission_input.map_bridge=false;
                mission_input.straight_bridge=false;
                blank=(blank_nav_t){0};
            }
            mission_input.away_from_white=has_white && !near_white && !mission_input.map_bridge;
            mission_input.turn_search=command.cruise_duty>=80 && !mission.fixed_ir &&
                course.mode==TRACK_MAP && mission.seen_line && !mission.rejoining &&
                mission.phase==CAR_FOLLOW && mission.lap.phase==LAP_CLEAR &&
                !mission.white.active && !mission_input.map_bridge && !mission.patch.bars &&
                !mission.patch.on_bar && !mission_input.track && fresh && config.imu_gain_pct &&
                encoder_step_valid && follower.recovery_can_move && follower.loss_s>0 &&
                follower.loss_s<.40f && fabsf(imu.dps)<145.f;
            mission_input.race_lane=single && command.cruise_duty && !mission.rejoining && !pivot;
            mission_input.straight_entry=near_white && map_trusted && !mission.rejoining && !pivot &&
                command.cruise_duty>=80 && !mission.white.active && !mission.patch.on_bar &&
                !mission.patch.bars && mission.phase==CAR_FOLLOW;
            unsigned before_b=mission.b_verified;
            int before_c=mission.patch_mm[2];
            // Read replies before scheduling the next frame or ending
            // this attempt. An ACK already waiting must win this tick.
            listen_ir(&status,&rx,&mission);
            mission_output_t output = mission_update(&mission, &competition_config, mission_input);
            // The known 445 mm gap itself can demote localization. Only let
            // a measured marker centre + a confirmed narrow exit clear that debt.
            bool blank_only=course.phase==COURSE_DEGRADED && course.loss_reason==MAP_LOSS_BLANK;
            if ((map_trusted || blank_only) && !pivot && course.mode==TRACK_MAP && navigator.direction &&
                ((!before_b && mission.b_verified) || (before_c<0 && mission.patch_mm[2]>=0))) {
                int k=(!before_b && mission.b_verified) ? 1 : 2;
                float passed=mission_distance-mission.patch_mm[k];
                bool narrow_exit=line.mask && (line.mask&0x3c) && !(line.mask&0x81) &&
                    line.width<=4 && fabsf(line.center)<=1.5f;
                if (mission.patch_mm[k]>=0 && narrow_exit && map_odometry && fresh && track_odometry &&
                    config.imu_gain_pct && !mission.fixed_ir && mission.phase==CAR_FOLLOW &&
                    target_map_fix(&navigator,&profile,k==1?'B':'C',passed) &&
                    navigator.sprint && passed>=65 && passed<=400 && course.bad_odom_s==0) {
                    course.loss_s=0;
                    // No map-only turn. Restore the normal gyro and optical
                    // controller on the next measured frame after the pair.
                    if (k==1) navigator.grip_weight=.50f;
                }
            }
            if (pivot && mission.phase==CAR_FOLLOW && mission.rejoining) {
                // Only the net displacement along the track counts toward the lap.
                float advance=fmaxf(0,mission.return_drift);
                mission_distance+=advance;
                path_mm+=advance;
                blank=(blank_nav_t){0};
                if(course.mode==TRACK_MAP && course.phase==COURSE_LOCKED &&
                   navigator.direction && profile.count) {
                    float length=profile.count*COURSE_BIN_MM;
                    navigator.position=fmodf(navigator.position+navigator.direction*advance,length);
                    if(navigator.position<0)navigator.position+=length;
                }
            }
            if (mission.finish_target_mm>0) preview=0;
            memcpy(status.patch_mm,mission.patch_mm,sizeof(status.patch_mm));
            status.patch_travel=lroundf(mission_distance);
            status.b_verified=mission.b_verified;
            if (preview && preview != 'C' && ahead_mm < 200 &&
                mission.phase == CAR_FOLLOW && !fast) {
                float ramp_mm = fmaxf(0, (float)ahead_mm - 50) / 150;
                float cruise = output.speed_mm_s;
                float slow = fmaxf(competition_config.crawl_mm_s, 0.82f * cruise);
                output.speed_mm_s = fminf(cruise, slow + (cruise - slow) * ramp_mm);
            }
            status.state = mission_phase_name(mission.phase);
            steer = output.steering;
            pan_override = output.pan_us;
            brake = output.brake;
            float dt_s = dt * 1.0e-6f;
            mission_speed = brake ? 0 : fminf(output.speed_mm_s, mission_speed + 500 * dt_s);
            if (mission_input.map_bridge && !pivot && !mission_pivoting(&mission) && !brake &&
                !mission.rejoining && !(mission.white.active && mission.white.straight)) steer=blank.steer;
            float shift = config.wheel_mix_pct * 0.01f * steer;
            if (!command.cruise_duty || pivot || mission_pivoting(&mission)) {
                left = mission_wheel_duty(&config, mission_speed * (1 + fminf(0, shift)),
                                          wheel_speed[0], dt_s, &integral[0]);
                right = mission_wheel_duty(&config, mission_speed * (1 - fmaxf(0, shift)),
                                           wheel_speed[1], dt_s, &integral[1]);
            }
            status.bridging=!status.track && !pivot && (mission.crossing_gap ||
                mission_input.map_bridge || mission.patch.bars || mission.patch.on_bar || mission.lap.phase==LAP_WHITE);
            status.map_control=mission_input.map_bridge && !brake;
            if (command.cruise_duty && !pivot && !mission_pivoting(&mission)) {
                bool narrow=status.track && !mission_track_wide(status.track,&competition_config);
                bool passage=fast && (mission.phase==CAR_FOLLOW ||
                    (mission.phase>=CAR_AIM && mission.phase<=CAR_RECENTER)) &&
                    !mission.recovering_line && !brake && mission.phase<CAR_FINISHED;
                // Run the same recovery every tick, even after tracked drops.
                // A directional search retains its yaw, slew and inner-wheel state.
                bool race_loss=command.cruise_duty>=80 && course.mode==TRACK_MAP &&
                    !mission.fixed_ir && !mission.rejoining && mission.phase==CAR_FOLLOW &&
                    mission.lap.phase==LAP_CLEAR && mission.seen_line && mission.line_lost &&
                    !status.track && !mission.white.active && !status.bridging &&
                    !mission_input.map_bridge && !mission.patch.bars && !mission.patch.on_bar &&
                    (follower.tracked || follower.loss_s>0 || follower.patch_active);
                bool short_loss=race_loss || (!status.track && mission.seen_line && follower.tracked &&
                    mission.phase==CAR_FOLLOW && !mission.recovering_line && !mission.white.active &&
                    !status.bridging && mission.line_lost && mission_input.ms-mission.lost_from_ms<=45 &&
                    mission_distance-mission.lost_from_mm<=50 && track_odometry);
                bool free_run=(narrow || short_loss) && !mission.rejoining && (mission.phase==CAR_FOLLOW || passage) &&
                    !mission.patch.bars &&
                    !mission.patch.on_bar && mission.lap.phase==LAP_CLEAR && !brake &&
                    !(preview && preview!='C' && ahead_mm<200 && !fast);
                bool returning=mission.rejoining && ((mission.target_side>0 && mission.b_verified) ||
                    (mission.target_side<0 && mission.arc.leg==ARC_CENTER));
                bool known_white=status.bridging && mission.seen_line && mission.phase!=CAR_APPROACH;
                bool second_loss=mission.white.active && mission.white.returned && !status.track &&
                    mission.phase==CAR_FOLLOW && mission.line_lost;
                bool shoulder=marker_zone && race_obscured(status.track) && status.track;
                bool stripe=passage && mission.seen_line && (shoulder || mission.patch.on_bar ||
                    mission.patch.bars || mission_track_wide(status.track,&competition_config));
                bool model_lane=free_run && !marker_zone && !stripe && !mission.white.active &&
                    !mission_input.map_bridge && !mission.crossing_gap && !mission.pending_gap &&
                    mission.phase==CAR_FOLLOW && !mission.recovering_line && !race_obscured(status.track) &&
                    !mission.on_wide_mark && mission_distance>=mission.patch.allow_from_mm;
                if (stripe) {
                    // Keep optical filter state through the bar. Blank travel
                    // still has the mission's time and distance limits.
                    float cap=.01f*config.track_diff_assist_pct;
                    float error=mission_input.wheel_delta_mm-mission.bridge_wheel_delta_mm;
                    steer=fminf(.29f,fmaxf(-.29f,-.021f*error-(fresh && config.imu_gain_pct ? .0031f*imu.dps : 0)));
                    float split=fminf(cap,fmaxf(-cap,.20f*steer));
                    float duty=fminf(command.cruise_duty,follower.duty+500*dt_s);
                    left=duty*(1+fminf(0,split));
                    right=duty*(1-fmaxf(0,split));
                    follower.duty=duty;
                    follower.steering=follower.wheel_steering=mission.steering=steer;
                    follower.derivative=follower.rear_assist=follower.split_cmd=0;
                    integral[0]=integral[1]=0;
                } else if ((returning || known_white || second_loss) && !mission.recovering_line && !brake && mission.phase<CAR_FINISHED) {
                    // On the return through white and wide black, keep the
                    // live slider and yaw correction, bypass the patch cap.
                    if (mission.white.active && (mission.white.straight || second_loss)) {
                        float cap=.01f*config.track_diff_assist_pct;
                        shift=fminf(cap,fmaxf(-cap,.22f*steer));
                    } else if (known_white && !returning && mission_input.map_bridge && blank.anchored) {
                        float cap=.01f*config.track_diff_assist_pct;
                        shift=fminf(cap,fmaxf(-cap,blank.mix));
                    }
                    float demand=command.cruise_duty;
                    if (second_loss) demand=fminf(demand,42);
                    if(returning && fabsf(mission.turn_error)>6) demand=fminf(demand,competition_config.max_duty_pct);
                    float duty=fminf(demand,follower.duty+1300*dt_s);
                    left=duty*(1+fminf(0,shift));
                    right=duty*(1-fmaxf(0,shift));
                    if (!second_loss || !follower.tracked) {
                        follower=(line_follower_t){.duty=duty,.steering=steer,.wheel_steering=steer,
                            .speed_mm_s=status.measured_mm_s,.recent_duty=duty,
                            .gyro_rate=fresh ? imu.dps : 0,.previous_rate=fresh ? imu.dps : 0};
                    } else {
                        follower.duty=duty;
                        follower.steering=steer;
                        follower.derivative=0;
                        follower.tracked=false;
                        follower.reacquire_samples=0;
                    }
                    integral[0]=integral[1]=0;
                } else if (free_run) {
                    line_feedback_t fb=race_map_feedback(guidance,command.cruise_duty,true,dt_s,
                        track_step_mm,track_wheel_delta_mm,imu.dps,fresh && config.imu_gain_pct>0,
                        track_odometry,map_odometry,status.isolated_edges);
                    // On visible unmarked track the race controller owns all outputs.
                    // The mission, not race_crossing, owns a real target or white gate.
                    fb.target_follow=!race_loss && (marker_zone || mission.white.active || short_loss || !narrow);
                    if (!course.mode) {
                        fb.unmapped_sprint=true;
                        fb.exit100=command.cruise_duty==100;
                    }
                    status.track_ai=model_lane;
                    race_optical_ai(&ai,&fb,&follower,raw_samples,sample_time_us,captured_count,skipped,
                        model_lane,&status.track_ai_us,&status.track_ai_peak_us);
                    status.track_ai_inferred=ai.inferred;
                    bool handoff=blank.anchored && blank.distance>=65 && blank.return_s>0;
                    float previous=follower.duty;
                    line_output_t o=race_lane_step(&follower,&config,status.track,
                        raw_samples,raw_count,dt_s,command.cruise_duty,true,fb);
                    status.track_ai_used=o.ai_used;
                    if (o.exhausted) stop="line_lost";
                    // Maintain the last bounded output for the two confirmation
                    // samples. Never synthesize a tracked line or bypass a fault.
                    if (handoff && o.brake && o.line.mask && !o.exhausted && !o.recovering &&
                        !follower.tracked && follower.reacquire_samples && follower.reacquire_samples<3) {
                        float duty=fminf(command.cruise_duty,previous);
                        float cap=.01f*config.track_diff_assist_pct;
                        float delta=fminf(cap,fmaxf(-cap,blank.mix));
                        o.left_duty=duty*(1+fminf(0,delta));
                        o.right_duty=duty*(1-fmaxf(0,delta));
                        o.steering=blank.steer;
                        o.brake=false;
                    }
                    white_exit_control(&mission,&follower,&o,&config,mission_distance,previous,dt_s,command.cruise_duty);
                    // Same temporal model, encoder calibration and deadline
                    // as task one. No tail pulse and no synthetic 100% input.
                    if (!course.mode && model_lane && fb.sprint && fb.gyro_valid && track_odometry &&
                        follower.odometry_s>=.04f && !o.brake && !o.recovering && !o.bridging &&
                        !follower.rejoin_pending && !follower.loss_s && !follower.rebound_s &&
                        captured_count && !skipped && valid_encoders==3 &&
                        (uint32_t)(esp_timer_get_time()-imu.us)<20000 &&
                        config.left_ticks_per_m==7575 && config.right_ticks_per_m==7575 &&
                        config.dark_high && !config.reverse_sensors) {
                        preview_observation_t obs={.target=true,.steer=o.steering_target,
                            .diff=.01f*o.differential_target_duty,.yaw=imu.dps,
                            .speed=follower.speed_mm_s,.left_ticks=status.ticks[0],.right_ticks=status.ticks[1],
                            .request=command.cruise_duty,.line=o.line.mask,.raw=unfiltered[captured_count-1]};
                        preview_drive_t drive={o.steering,o.left_duty,o.right_duty};
                        bool release=follower.exit_gain>0 || follower.return_guard_s || follower.exit_guard_s ||
                            follower.sway_s || follower.catch_s || follower.reverse_catch_s || follower.gyro_trust<.9f;
                        unsigned cost=0;
                        if (race_preview_apply(obs,false,release,.01f*config.track_diff_assist_pct,
                                              (uint32_t)now,(uint32_t)dt,&drive,&cost)) {
                            o.steering=drive.steer;o.left_duty=drive.left;o.right_duty=drive.right;
                            status.track_ai_used=true;
                        }
                        if (cost) {
                            status.track_ai_inferred=true;
                            status.track_ai_us=(uint16_t)fminf(65535,status.track_ai_us+cost);
                            if(status.track_ai_us>status.track_ai_peak_us)status.track_ai_peak_us=status.track_ai_us;
                        }
                    } else if (!course.mode && model_lane) preview_gap();
                    steer=o.steering; left=o.left_duty; right=o.right_duty; brake=o.brake;
                    line=o.line;
                    status.nav_weight=(uint8_t)(100*o.route_weight);
                    status.map_control=status.nav_weight>4;
                    mission.steering=steer;
                    integral[0]=integral[1]=0;
                } else {
                    left = mission_wheel_duty(&config, mission_speed * (1 + fminf(0, shift)),
                                              wheel_speed[0], dt_s, &integral[0]);
                    right = mission_wheel_duty(&config, mission_speed * (1 - fmaxf(0, shift)),
                                               wheel_speed[1], dt_s, &integral[1]);
                    float cap=brake ? 0 : fminf(command.cruise_duty,42);
                    left=fminf(left,cap); right=fminf(right,cap);
                    follower=(line_follower_t){.duty=fmaxf(left,right),.steering=steer};
                    integral[0]=integral[1]=0;
                }
                status.track_differential=true;
                status.track_odometry=track_odometry;
            }
            if (!status.track_ai) { ai=(ai_observer_t){0}; if (!course.mode) preview_gap(); }
            status.turn_error=lroundf(mission.turn_error);
            status.pivot_rejoin=mission.rejoining;
            if (mission.phase==CAR_AIM || mission.phase==CAR_IR_HOLD || mission.phase==CAR_RECENTER || mission.rejoining) {
                status.pivot_yaw=lroundf(heading.degrees-mission.entry_deg);
                status.pivot_shift=lroundf(mission.rejoining ? mission.return_drift : pivot_drift);
            }
            if (pivot || mission_pivoting(&mission)) {
                left=output.turn_left_pct; right=output.turn_right_pct;
                follower=(line_follower_t){0};
                mission_speed=integral[0]=integral[1]=wheel_speed[0]=wheel_speed[1]=0;
            }
            if (output.fire_addr) {
                if (output.first_frame) {
                    rx=(ir_reply_t){0};
                    status.ir_addr=0;
                    status.ir_rx[0]='\0';
                    status.ir_side=mission.target_side;
                    status.ir_attempt=mission.shot_count;
                    status.ir_lap=mission.lap_count+1;
                    status.ir_ack_bound=false;
                }
                status.ir_evaluated=config.ir_evaluated;
                esp_err_t sent=board_ir_frame(output.fire_addr,status.ir_evaluated,output.first_frame);
                if (sent==ESP_OK) {
                    status.ir_addr=output.fire_addr;
                    status.ir_tx_ms=(uint32_t)(esp_timer_get_time()/1000);
                }
                else {
                    if(output.first_frame) --mission.shot_count;
                    --mission.frame_count;
                    stop="ir_error";
                }
            }
        } else if (!stop && command.action == TEST_MOVE) {
            status.state = "manual";
            manual_plan_t plan=manual_plan(&uturn,command.direction,command.value,.01f*config.wheel_mix_pct,
                (uint32_t)((now-mission_started)/1000),valid_encoders==3 && (fresh || imu_recovering),
                heading.degrees,imu.dps,wheel_mm[0],wheel_mm[1]);
            stop=plan.stop;
            if (rotating) {
                status.uturn_side=command.direction>0?1:-1;
                status.uturn_deg=lroundf(status.uturn_side*heading.degrees);
                status.turn_error=180-status.uturn_deg;
                if (!fresh && stop && !strcmp(stop,"turn_done")) stop="turn_sensor";
            }
            steer=plan.steering;
            ramp=drive_ramp_duty(ramp,plan.limit,rotating ? fmaxf(90,config.track_accel_pct_s) :
                config.track_accel_pct_s,dt*1e-6f);
            float duty=copysignf(fminf(ramp,plan.limit),command.value);
            float shift=plan.split;
            left = duty * (1.0f + fminf(0, shift));
            right = duty * (1.0f - fmaxf(0, shift));
            if (plan.spin) {
                manual_spin_wheels(plan,ramp,&left,&right);
                if (!fresh || plan.brake) { brake=true; left=right=ramp=0; }
            }
        } else if (!stop && (command.action == TEST_STEER || command.action == TEST_PAN)) {
            status.notice = "";
            status.state = "preview";
            steer = command.action == TEST_STEER ? command.value : 0;
            pan = command.action == TEST_PAN ? command.value : 0;
            if (command.action==TEST_PAN && command.direction==1)
                pan_override=pan_jog_us(&config,command.value);
        } else if (!stop && command.action == TEST_IR) {
            status.state = "ir_hold";
            pan = command.aim;
            if (ir_preview_until && now >= ir_preview_until) {
                stop = "ir_sent";
                pan = 0;
            } else if (!ir_preview_until) {
                rx=(ir_reply_t){0};
                status.ir_rx[0] = '\0';
                status.ir_addr = 0;
                status.ir_evaluated=config.ir_evaluated;
                if (board_ir_frame(command.value,status.ir_evaluated,true) == ESP_OK) {
                    status.ir_addr = command.value;
                    ir_preview_until = now + 135000;
                } else stop = "ir_error";
            }
        }

        status.capture_laps = course.progress_laps;
        status.estimated_mm = course.estimated_lap * COURSE_BIN_MM;
        status.tail_events = course.tail_events;
        status.drift_brakes=status.drift_exits=status.drift_rejoins=0;
        status.course_phase = status.course_mode ? course.phase : 0;
        status.map_loss_reason = status.course_phase == COURSE_DEGRADED ? course.loss_reason : 0;
        status.course_mm = status.course_mode ? (uint16_t)fminf(course.total_mm, UINT16_MAX) : 0;
        status.course_position_mm = status.nav_direction ? (uint32_t)navigator.position :
            status.course_phase == COURSE_LOCKED ? course_position(&course, &profile) : 0;
        if (competing) {
            if (stop && strcmp(stop, "stopped") && strcmp(stop, "boot_stop") && mission.phase < CAR_FINISHED) {
                mission_abort(&mission, mission_input.ms, stop);
            }
            status.mission_phase = mission.phase;
            status.finish_mm=mission.finish_mm;
            status.lap_count = mission.lap_count;
            status.shots = mission.shot_count;
            status.last_patch = mission.last_patch;
            memcpy(status.lap_ms, mission.lap_ms, sizeof(status.lap_ms));
            if (mission.finish_target_mm>0 && !stop && mission.phase==CAR_FOLLOW)
                status.tail_remaining_mm=(uint16_t)ceilf(fmaxf(0,mission.finish_target_mm-mission_distance));
            if (mission.lap_count && !mission.parking && (mission.finish_target_mm>0 ||
                mission.phase == CAR_FINISHED || mission.phase == CAR_PARTIAL)) {
                status.elapsed_ms = mission.lap_ms[mission.lap_count - 1];
            }
            if (!stop && mission.phase == CAR_FAULT) stop = mission.fault;
            if (!stop && mission.phase == CAR_FINISHED) stop = mission.parking ? "white_parked" : "competition_finished";
            if (!stop && mission.phase == CAR_PARTIAL) stop = "competition_partial";
        }
        status.line_mask = line.mask;
        status.line_width = line.width;
        status.launch_ready = line_launch_ready(line);
        status.line_offset = line.center;
        if (patrols(command.action) || (command.action==TEST_TARGET && command.cruise_duty &&
            !mission.fixed_ir && (mission.phase==CAR_FOLLOW || (!mission.pause_at_patch &&
            mission.phase>=CAR_AIM && mission.phase<=CAR_RECENTER)))) steer = steering_travel(steer, &config);
        status.steer_pct = steer * 100.0f;
        status.steer_us = pulse(steer, config.steer_left_us, settings_steer_center(&config), config.steer_right_us);
        int pan_goal = pan_override ? pan_override :
            pulse(pan, pan_goal_us(&config,-1), config.pan_center_us, pan_goal_us(&config,1));
        bool moving_pan=command.action==TEST_TARGET && !mission.fixed_ir && !mission.pause_at_patch;
        status.pan_us=pan_slew(&pan_position,pan_goal,pan_rate(&config,moving_pan),dt);
        bool servo_ok = board_servo_output(status.steer_us, status.pan_us) == ESP_OK;
        status.servo_pwm_ok = servo_ok;
        servo_probe_t steering = servo_probe_read(0), pan_axis = servo_probe_read(1);
        status.steer_read_us = steering.pulse_us;
        status.steer_period_us = steering.period_us;
        status.pan_read_us = pan_axis.pulse_us;
        status.pan_period_us = pan_axis.period_us;
        if (!servo_ok && motor_ok) {
            stop = "servo_fault";
        }
        if (stop) {
            if(mission.ir_active && mission.ir_started) {
                mission.ir_active=false;
            }
            if (driving) {
                brake_until = now + FINAL_BRAKE_US;
            }
            if (command.action != TEST_IDLE || driving) {
                finish_command(command.epoch);
            }
            course_finish(&course, &profile, !strcmp(stop, "course_complete") || !strcmp(stop, "stopped") ||
                          !strcmp(stop, "course_invalid"));
            driving = false;
            brake = now < brake_until;
            left = right = 0;
            status.notice = stop;
            status.state = brake ? "braking" : "idle";
        } else if (brake && !driving) {
            status.state = "braking";
        }
        float duty[2] = {left, right};
        if (motor_ok && motors(&config, &status, duty, brake, 0) != ESP_OK) {
            board_motor_cutoff();
            finish_command(command.epoch);
            motor_ok = false;
        }
        if (!motor_ok) {
            status.state = "fault";
            status.notice = "motor_fault";
            status.duty_pct[0] = status.duty_pct[1] = 0;
        } else if (valid_encoders != 3 && !stop && !*status.notice) {
            status.notice = "encoder_io";
        }
        status.ready = motor_ok && servo_ok && !boot && !brake && !driving && command.action == TEST_IDLE;
        status.can_preview = motor_ok && servo_ok && !boot && !brake && !driving &&
            (command.action == TEST_IDLE || command.action == TEST_STEER || command.action == TEST_PAN);
        if (command.action!=TEST_TARGET || stop) listen_ir(&status,&rx,&mission);
        publish(&status, command.epoch);
        // Race-only model stays dormant until a race is explicitly started.
        // Skip expired deadlines, preserving the 5 ms clock. Do not add
        // another whole period after an overrun or emit catch-up bursts.
        const TickType_t period=pdMS_TO_TICKS(CAR_CONTROL_MS);
        TickType_t late=xTaskGetTickCount()-wake;
        if(late>=period)wake+=late-late%period;
        vTaskDelayUntil(&wake,period);
    }
}

void app_main(void)
{
    esp_err_t err = board_init();
    if (err != ESP_OK) {
        board_motor_cutoff();
        ESP_ERROR_CHECK(err);
    }
    esp_err_t rgb = board_rgb_off();
    if (rgb != ESP_OK) {
        ESP_LOGW(TAG, "RGB clear: %s", esp_err_to_name(rgb));
    }
    ESP_ERROR_CHECK(nvs_flash_init());
    err = settings_load(&saved_config);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(TAG, "Test settings ignored: %s", esp_err_to_name(err));
    }
    ESP_LOGI(TAG,"G2 quarters pair=%.2f/%.2f search=%.2f cross=%.2f/%.2f/%.2f/%.2f travel v21",
        Q_VALUE(&saved_config,pair_forward_q),Q_VALUE(&saved_config,pair_reverse_q),Q_VALUE(&saved_config,pair_search_q),
        Q_VALUE(&saved_config,cross_straight_q),Q_VALUE(&saved_config,cross_forward_q),
        Q_VALUE(&saved_config,cross_reverse_q),Q_VALUE(&saved_config,cross_search_q));
    ESP_LOGI(TAG,"G2 ticks/rev=%d/%d slew=%d ms repeat=%d ms",
        (int)saved_config.left_ticks_rev,(int)saved_config.right_ticks_rev,
        (int)saved_config.arc_steer_ms,(int)saved_config.ir_repeat_ms);
    ESP_LOGI(TAG,"G2 pan L/C/R=%d/%d/%d slew=%d us/s",(int)saved_config.pan_left_us,
        (int)saved_config.pan_center_us,(int)saved_config.pan_right_us,(int)saved_config.pan_slew_us_s);
    ESP_LOGI(TAG,"G2 tail offset=%d clear=%d coast=%d",
        (int)saved_config.tail_offset_mm,(int)saved_config.tail_clear_mm,(int)saved_config.brake_coast_mm);
    ESP_LOGI(TAG,"G2 settings laps=%d length=%d gap=%d pair=%d fixed=%d center=%d",
        (int)saved_config.race_laps,(int)saved_config.lap_length_mm,(int)saved_config.gate_max_mm,
        (int)saved_config.pair_gap_mm,(int)saved_config.fixed_ir_deg,(int)settings_steer_center(&saved_config));
    ESP_LOGI(TAG,"G2 motor_rev=%d/%d encoder_rev=%d/%d motor_swap=%d PCNT=L0/R1",
             (int)saved_config.left_motor_rev,(int)saved_config.right_motor_rev,
             (int)saved_config.left_encoder_rev,(int)saved_config.right_encoder_rev,
             (int)saved_config.swap_motors);
    config_mutex = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(config_mutex ? ESP_OK : ESP_ERR_NO_MEM);
    unsigned steer_center = settings_steer_center(&saved_config);
    ESP_ERROR_CHECK(board_steering_start(steer_center));
    ESP_ERROR_CHECK(board_servo_output(steer_center, saved_config.pan_center_us));
    esp_err_t probe = servo_probe_start();
    if (probe != ESP_OK) {
        ESP_LOGW(TAG, "Servo GPIO readback: %s", esp_err_to_name(probe));
    }
    esp_err_t inertial=imu_start();
    if (inertial!=ESP_OK) ESP_LOGW(TAG,"IMU disabled: %s",esp_err_to_name(inertial));
    remote.epoch = esp_random();
    ESP_ERROR_CHECK(setup_web_init());
    const esp_timer_create_args_t track_timer = {
        .callback = capture_track_sample,
        .name = "gray_capture",
        .skip_unhandled_events = true,
    };
    esp_timer_handle_t sampler;
    ESP_ERROR_CHECK(esp_timer_create(&track_timer, &sampler));
    ESP_ERROR_CHECK(esp_timer_start_periodic(sampler, TRACK_SAMPLE_US));
    BaseType_t created = xTaskCreatePinnedToCore(control_task, "line_control", 9216, NULL, 10, NULL,
                                                CONFIG_FREERTOS_NUMBER_OF_CORES - 1);
    ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    esp_err_t cloud = cloud_control_start();
    ota_boot_check();
    if (cloud != ESP_OK) {
        ESP_LOGW(TAG, "Cloud diagnostics unavailable: %s", esp_err_to_name(cloud));
    }
}

