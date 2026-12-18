#include "settings.h"
#include "pan_servo.h"

#include <string.h>

#ifndef CAR_HOST
#include "nvs.h"
#endif

static const parameter_t parameters[] = {
#define PARAM(field, value, min, max, group, label, unit) \
    {#field, offsetof(car_config_t, field), value, min, max, group, label, unit},
#include "parameters.def"
    PARAM(ir_evaluated,0,0,1,"patch","红外靶板协议","")
    PARAM(cross_reverse_q,2,0,INT32_MAX,"定向同轴 · 十字","③ 右满舵倒车补角 · 左轮上限","¼圈")
    PARAM(cross_search_q,6,0,INT32_MAX,"定向同轴 · 十字","④ 左满舵倒车回正 · 右轮上限","¼圈")
    PARAM(pan_left_deg,30,0,135,"servo","云台左转角度","°")
    PARAM(pan_right_deg,30,0,135,"servo","云台右转角度","°")
    PARAM(finish_extra_cm,0,0,500,"lap","满圈后循迹距离","cm")
    PARAM(exit_shot_cm,2,0,200,"patch","第一弯计距","cm")
    PARAM(exit_min_deg,80,30,149,"patch","起算转角下限","°")
    PARAM(exit_max_deg,95,31,150,"patch","起算转角上限","°")
    PARAM(exit_second_cm,13,0,200,"patch","第三弯计距","cm")
#undef PARAM
};

const parameter_t *settings_parameters(size_t *count)
{
    *count = sizeof(parameters) / sizeof(parameters[0]);
    return parameters;
}

int32_t *settings_value(car_config_t *config, const parameter_t *param)
{
    return (int32_t *)((unsigned char *)config + param->offset);
}

int32_t settings_read(const car_config_t *config, const parameter_t *param)
{
    if (param->offset == offsetof(car_config_t, steer_center_us)) {
        return settings_steer_center(config);
    }
    return *(const int32_t *)((const unsigned char *)config + param->offset);
}

void settings_defaults(car_config_t *config)
{
    memset(config,0,sizeof(*config));
    size_t count;
    const parameter_t *list = settings_parameters(&count);
    for (size_t i = 0; i < count; ++i) {
        *settings_value(config, &list[i]) = list[i].initial;
    }
}

int settings_q_index(const parameter_t *p)
{
    if(p->offset==offsetof(car_config_t,cross_reverse_q))return 5;
    if(p->offset==offsetof(car_config_t,cross_search_q))return 6;
    if(p->offset<offsetof(car_config_t,pair_forward_q) ||
       p->offset>offsetof(car_config_t,cross_forward_q))return -1;
    return (int)((p->offset - offsetof(car_config_t,pair_forward_q))/sizeof(int32_t));
}

int settings_parse_quarters(car_config_t *c,const parameter_t *p,const char *s)
{
    int index=settings_q_index(p);
    if(index<0 || !s || *s<'0' || *s>'9')return 0;
    int32_t whole=0;
    while(*s>='0' && *s<='9'){
        int digit=*s++-'0';
        if(whole>(INT32_MAX-digit)/10)return 0;
        whole=whole*10+digit;
    }
    unsigned frac=0;
    if(*s=='.'){
        ++s;
        if(*s<'0'||*s>'9')return 0;
        frac=10*(*s++-'0');
        if(*s>='0' && *s<='9')frac+=*s++-'0';
    }
    if(*s || whole<p->min || whole>p->max || (whole==p->max && frac))return 0;
    *settings_value(c,p)=whole;
    c->q_hundredths[index]=frac;
    return 1;
}

int settings_steer_center(const car_config_t *config)
{
    return config->steer_center_us;
}

static int center_is_between(int left, int center, int right)
{
    return (left < center && center < right) || (right < center && center < left);
}

const char *settings_validate(const car_config_t *config)
{
    for(size_t i=0;i<sizeof(config->q_hundredths);i++)
        if(config->q_hundredths[i]>99)return "轮程小数无效";
    if(Q_VALUE(config,cross_search_q)<=0)return "十字回程上限必须大于零";
    if(Q_VALUE(config,pair_search_q)<=0)return "双横杠倒车上限必须大于零";
    size_t count;
    const parameter_t *list = settings_parameters(&count);
    for (size_t i = 0; i < count; ++i) {
        int32_t value = settings_read(config, &list[i]);
        if (value < list[i].min || value > list[i].max) {
            return list[i].label;
        }
    }
    if (config->exit_min_deg>=config->exit_max_deg) return "起算转角下限必须小于上限";
    if (config->lap_window_mm * 2 >= config->lap_length_mm) {
        return "白线窗口的总宽度必须小于一圈里程";
    }
    if (config->gate_min_mm >= config->gate_max_mm || config->bar_min_mm >= config->bar_max_mm) {
        return "白线断口和横杠的最大宽度必须大于最小宽度";
    }
    int fastest = config->race_mm_s > config->target_mm_s ?
                  config->race_mm_s : config->target_mm_s;
    if (config->bar_min_mm * 1000 < fastest * CAR_MARK_OBSERVE_MS ||
        (!config->lap_source && config->gate_min_mm * 1000 < fastest * CAR_MARK_OBSERVE_MS)) {
        return "标记宽度与最高车速组合超出采样能力，请降低直道车速或按实际宽度调整阈值";
    }
    if (!(config->breakaway_pct || config->wheel_ff || config->wheel_kp || config->wheel_ki)) {
        return "至少一项电机起转补偿或速度环增益必须大于零";
    }
    if (config->track_width_channels + config->track_width_tolerance >= 8) {
        return "黑线占用与额外宽度之和最多为 7 路";
    }
    if (config->track_tight_steer_pct < config->track_steer_limit_pct) {
        return "急弯最大舵量必须大于或等于常规最大舵量";
    }
    if (config->breakaway_pct >= config->max_duty_pct) {
        return "起转补偿必须小于占空比上限";
    }
    int steer_center = settings_steer_center(config);
    if (!center_is_between(config->steer_left_us, steer_center, config->steer_right_us)) {
        return "转向中位必须在左右端点之间";
    }
    if (!center_is_between(config->pan_left_us, config->pan_center_us, config->pan_right_us)) {
        return "云台中位脉宽必须在左右脉宽之间";
    }
    for(int side=-1;side<=1;side+=2) {
        int us=pan_goal_us(config,side);
        if(us<500 || us>2500) return side<0 ? "左转角度超出云台标定脉宽" : "右转角度超出云台标定脉宽";
    }
    return NULL;
}

#ifndef CAR_HOST

#define SETTINGS_VERSION 34U
_Static_assert(offsetof(car_config_t,ir_evaluated)==offsetof(car_config_t,q_hundredths)+8,
               "Preserve v28 offsets");
#define SETTINGS_NAMESPACE "trail_gpio_test"

typedef struct {
    uint32_t version;
    car_config_t config;
} saved_config_t;

int settings_load(car_config_t *config)
{
    settings_defaults(config);
    nvs_handle_t handle;
    esp_err_t err = nvs_open(SETTINGS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        return err;
    }

    saved_config_t saved = {.config = *config};
    size_t bytes = sizeof(saved);
    err = nvs_get_blob(handle, "config", &saved, &bytes);
    nvs_close(handle);
    if (err != ESP_OK) {
        return err;
    }
    const size_t version_one_size = offsetof(saved_config_t, config) +
                                    offsetof(car_config_t, launch_on_white);
    const size_t version_two_size = offsetof(saved_config_t, config) +
                                    offsetof(car_config_t, track_width_channels);
    const size_t version_three_size = version_two_size + 4 * sizeof(int32_t);
    if (saved.version == 1U && bytes == version_one_size) {
        saved.config.launch_on_white = 0;
        saved.config.right_aim_advance_mm = saved.config.aim_advance_mm;
    } else if (saved.version == 3U && bytes == version_three_size) {
        /* Restore defaults over the four obsolete partial-wiring flags. */
        const size_t tail = offsetof(car_config_t, track_width_channels);
        memcpy((unsigned char *)&saved.config + tail, (const unsigned char *)config + tail,
               sizeof(*config) - tail);
    } else if (!(saved.version == 2U && bytes == version_two_size) &&
               !(saved.version == 4U && bytes == offsetof(saved_config_t, config) +
                                                  offsetof(car_config_t, track_tight_steer_pct)) &&
               !(saved.version == 5U && bytes == offsetof(saved_config_t, config) +
                                                  offsetof(car_config_t, drift_straight_1_mm)) &&
               !(saved.version == 6U && bytes == offsetof(saved_config_t, config) +
                                                  offsetof(car_config_t, drive_low_duty_trim)) &&
               !(saved.version == 7U && bytes == offsetof(saved_config_t, config) +
                                                  offsetof(car_config_t, track_decel_pct_s)) &&
               !(saved.version == 8U && bytes == offsetof(saved_config_t, config) +
                                                  offsetof(car_config_t, track_diff_assist_pct)) &&
               !(saved.version == 9U && bytes == offsetof(saved_config_t, config) +
                                                  offsetof(car_config_t, track_right_steer_pct)) &&
               !((saved.version == 10U || saved.version == 11U) && bytes == offsetof(saved_config_t, config) +
                                                  offsetof(car_config_t, track_split_bias_pct)) &&
               !(saved.version == 12U && bytes == offsetof(saved_config_t, config.imu_gain_pct)) &&
               !(saved.version>=13U && saved.version<=17U && bytes==offsetof(saved_config_t,config.tail_offset_mm)) &&
               !(saved.version==18U && bytes==offsetof(saved_config_t,config.tail_peak_pct)) &&
               !(saved.version==19U && bytes==offsetof(saved_config_t,config.pan_slew_us_s)) &&
               !(saved.version==20U && bytes==offsetof(saved_config_t,config.pivot_left_deg)) &&
               !((saved.version==21U || saved.version==22U) &&
                 bytes==offsetof(saved_config_t,config.target_advance_mm)) &&
               !((saved.version==23U || saved.version==24U) && bytes==offsetof(saved_config_t,config.pair_forward_q)) &&
               !(saved.version==25U && bytes==offsetof(saved_config_t,config.pair_rest_ms)) &&
               !(saved.version==26U && bytes==offsetof(saved_config_t,config.q_hundredths)) &&
               !(saved.version==27U && bytes==offsetof(saved_config_t,config.ir_evaluated)) &&
               !(saved.version==28U && bytes==offsetof(saved_config_t,config.cross_reverse_q)) &&
               !(saved.version==29U && bytes==offsetof(saved_config_t,config.finish_extra_cm)) &&
               !(saved.version==30U && bytes==offsetof(saved_config_t,config.exit_shot_cm)) &&
               !(saved.version==31U && bytes==offsetof(saved_config_t,config.exit_min_deg)) &&
               !(saved.version==32U && bytes==offsetof(saved_config_t,config.exit_second_cm)) &&
               !((saved.version==33U || saved.version==SETTINGS_VERSION) && bytes==sizeof(saved))) {
        return ESP_ERR_INVALID_STATE;
    }
    // Apply the track preset on upgrade, leaving calibrated pulse widths,
    // finish extension and steering alone. v34 saves retain later edits.
    if (saved.version<34U) {
        saved.config.exit_shot_cm=config->exit_shot_cm;
        saved.config.exit_second_cm=config->exit_second_cm;
        saved.config.exit_min_deg=config->exit_min_deg;
        saved.config.exit_max_deg=config->exit_max_deg;
        saved.config.pan_left_deg=config->pan_left_deg;
        saved.config.pan_right_deg=config->pan_right_deg;
    }
    if (saved.version < 30U) saved.config.finish_extra_cm=0;
    if (saved.version < 29U) {
        saved.config.q_hundredths[5]=saved.config.q_hundredths[6]=0;
        // Only replace the old slow factory timings. Retain custom values.
        if(saved.config.arc_rest_ms==400) saved.config.arc_rest_ms=config->arc_rest_ms;
        if(saved.config.arc_steer_ms==500) saved.config.arc_steer_ms=config->arc_steer_ms;
        if(saved.config.arc_hold_ms==400) saved.config.arc_hold_ms=config->arc_hold_ms;
    }
    if (saved.version < 6U && saved.config.track_accel_pct_s == 55) {
        saved.config.track_accel_pct_s = config->track_accel_pct_s;
    }
    if (saved.version < 8U && saved.config.drift_duty == 28) {
        saved.config.drift_duty = config->drift_duty;
    }
    if (saved.version < 8U && saved.config.left_ticks_per_m == 4000) {
        saved.config.left_ticks_per_m = config->left_ticks_per_m;
    }
    if (saved.version < 8U && saved.config.right_ticks_per_m == 4000) {
        saved.config.right_ticks_per_m = config->right_ticks_per_m;
    }
    if (saved.version < 11U) {
        /* Earlier releases ignored the stored center. Preserve the actual output. */
        saved.config.steer_center_us = (saved.config.steer_left_us + saved.config.steer_right_us + 1) / 2;
    }
    // Migrate only untouched G2 pairs. Preserve independent manual calibrations.
    if (saved.version == 13U) {
        if (!saved.config.left_motor_rev && !saved.config.right_motor_rev) {
            saved.config.left_motor_rev = saved.config.right_motor_rev = 1;
        }
        if (!saved.config.left_encoder_rev && saved.config.right_encoder_rev) {
            saved.config.left_encoder_rev = 1;
            saved.config.right_encoder_rev = 0;
        }
    }
    if (saved.version == 13U || saved.version == 14U) {
        // Existing polarity bits belong to the old PCNT channels, not motors.
        if (saved.config.swap_motors) {
            int32_t old_left = saved.config.left_encoder_rev;
            saved.config.left_encoder_rev = saved.config.right_encoder_rev;
            saved.config.right_encoder_rev = old_left;
        }
    }
    // Output harness changed on G2. Only correct the known previous G2
    // orientation; keep per-motor polarity and independent PCNT calibration.
    if (saved.version >= 13U && saved.version < 16U && saved.config.swap_motors &&
        saved.config.left_motor_rev && saved.config.right_motor_rev &&
        !saved.config.left_encoder_rev && saved.config.right_encoder_rev)
        saved.config.swap_motors=0;
    // Only migrate untouched defaults for the 445 mm course.
    if (saved.version<17U && saved.config.gate_max_mm==100) saved.config.gate_max_mm=600;
    if (saved.version<17U && saved.config.pair_gap_mm==115) saved.config.pair_gap_mm=560;
    if (saved.version<20U) {
        pan_from_legacy(&saved.config);
        saved.config.pan_slew_us_s=config->pan_slew_us_s;
    }
    // The old module orientation is no longer a body turn command.
    saved.config.fixed_ir_deg=0;
    if (saved.version<21U) {
        saved.config.pivot_left_deg=config->pivot_left_deg;
        saved.config.pivot_right_deg=config->pivot_right_deg;
    }
    // The first arc now starts at rest. Convert the previous stored distances
    // once; appended parameters already hold their defaults after the short read.
    if (saved.version<23U) {
        saved.config.aim_advance_mm=config->aim_advance_mm;
        saved.config.right_aim_advance_mm=config->right_aim_advance_mm;
    }
    // Replace the known old gimbal calibration before the very first PWM
    // output. Keep later manual trims and the independent steering servo.
    if (saved.version<24U && saved.config.pan_left_us==2150 &&
        saved.config.pan_center_us==1720 && saved.config.pan_right_us==850) {
        saved.config.pan_left_us=config->pan_left_us;
        saved.config.pan_center_us=config->pan_center_us;
        saved.config.pan_right_us=config->pan_right_us;
    }
    if (saved.version<25U) {
        saved.config.pan_slew_us_s=config->pan_slew_us_s;
        saved.config.arc_steer_ms=config->arc_steer_ms;
    }
    // The old field was a search ceiling. Convert the board's 2 and the
    // old factory ceiling of 10 to the new fixed travel only on upgrade.
    if (saved.version==25U && (saved.config.pair_search_q==2 || saved.config.pair_search_q==10))
        saved.config.pair_search_q=config->pair_search_q;
    saved.config.drive_low_duty_trim = 0;
    if (settings_validate(&saved.config)) {
        return ESP_ERR_INVALID_STATE;
    }
    *config = saved.config;
    return ESP_OK;
}

int settings_save(const car_config_t *config)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(SETTINGS_NAMESPACE, NVS_READWRITE, &handle);
    if (err == ESP_OK) {
        const saved_config_t saved = { .version = SETTINGS_VERSION, .config = *config };
        err = nvs_set_blob(handle, "config", &saved, sizeof(saved));
        if (err == ESP_OK) {
            err = nvs_commit(handle);
        }
        nvs_close(handle);
    }
    return err;
}

#endif
