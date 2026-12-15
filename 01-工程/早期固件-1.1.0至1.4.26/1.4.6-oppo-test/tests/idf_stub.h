#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef int esp_err_t;
enum { ESP_OK, ESP_FAIL, ESP_ERR_INVALID_ARG, ESP_ERR_INVALID_STATE };
#define ESP_RETURN_ON_ERROR(expr, tag, msg) do { \
    (void)(tag); (void)(msg); esp_err_t err = (expr); if (err != ESP_OK) return err; \
} while (0)

typedef struct { uint64_t pin_bit_mask; int mode, pull_up_en; } gpio_config_t;
enum { GPIO_MODE_INPUT, GPIO_MODE_OUTPUT, GPIO_PULLUP_ENABLE, SIG_GPIO_OUT_IDX = 256 };
esp_err_t gpio_config(const gpio_config_t *cfg);
esp_err_t gpio_set_level(int pin, uint32_t level);
esp_err_t gpio_set_direction(int pin, int mode);
int gpio_get_level(int pin);
void esp_rom_gpio_connect_out_signal(uint32_t pin, uint32_t signal, bool invert, bool oe_invert);
void esp_rom_delay_us(uint32_t us);

enum { LEDC_LOW_SPEED_MODE, LEDC_TIMER_0 = 0, LEDC_TIMER_1 = 1, LEDC_AUTO_CLK = 0,
       LEDC_TIMER_10_BIT = 10, LEDC_TIMER_14_BIT = 14 };
typedef struct { int speed_mode, duty_resolution, timer_num, freq_hz, clk_cfg; } ledc_timer_config_t;
typedef struct { int gpio_num, speed_mode, channel, timer_sel; uint32_t duty; } ledc_channel_config_t;
esp_err_t ledc_timer_config(const ledc_timer_config_t *cfg);
esp_err_t ledc_channel_config(const ledc_channel_config_t *cfg);
esp_err_t ledc_set_duty(int mode, int channel, uint32_t duty);
esp_err_t ledc_update_duty(int mode, int channel);
esp_err_t ledc_set_duty_and_update(int mode, int channel, uint32_t duty, uint32_t point);
esp_err_t ledc_stop(int mode, int channel, uint32_t idle);

typedef int pcnt_unit_handle_t, pcnt_channel_handle_t;
typedef struct { int low_limit, high_limit; struct {bool accum_count;} flags; } pcnt_unit_config_t;
typedef struct { uint32_t max_glitch_ns; } pcnt_glitch_filter_config_t;
typedef struct { int edge_gpio_num, level_gpio_num; } pcnt_chan_config_t;
enum { PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
       PCNT_CHANNEL_LEVEL_ACTION_INVERSE, PCNT_CHANNEL_LEVEL_ACTION_KEEP };
esp_err_t pcnt_new_unit(const pcnt_unit_config_t *cfg, pcnt_unit_handle_t *unit);
esp_err_t pcnt_unit_set_glitch_filter(pcnt_unit_handle_t unit, const pcnt_glitch_filter_config_t *cfg);
esp_err_t pcnt_new_channel(pcnt_unit_handle_t unit, const pcnt_chan_config_t *cfg, pcnt_channel_handle_t *ch);
esp_err_t pcnt_channel_set_edge_action(pcnt_channel_handle_t ch, int rising, int falling);
esp_err_t pcnt_channel_set_level_action(pcnt_channel_handle_t ch, int high, int low);
esp_err_t pcnt_unit_add_watch_point(pcnt_unit_handle_t unit, int limit);
esp_err_t pcnt_unit_enable(pcnt_unit_handle_t unit);
esp_err_t pcnt_unit_clear_count(pcnt_unit_handle_t unit);
esp_err_t pcnt_unit_start(pcnt_unit_handle_t unit);
esp_err_t pcnt_unit_get_count(pcnt_unit_handle_t unit, int *count);

enum { UART_NUM_1 = 1, UART_DATA_8_BITS = 8, UART_PARITY_DISABLE = 0, UART_STOP_BITS_1 = 1,
       UART_HW_FLOWCTRL_DISABLE = 0, UART_SCLK_DEFAULT = 0, UART_PIN_NO_CHANGE = -1 };
typedef struct { int baud_rate, data_bits, parity, stop_bits, flow_ctrl, source_clk; } uart_config_t;
esp_err_t uart_param_config(int port, const uart_config_t *cfg);
esp_err_t uart_set_pin(int port, int tx, int rx, int rts, int cts);
esp_err_t uart_driver_install(int port, int rx, int tx, int events, void *queue, int flags);
esp_err_t uart_flush_input(int port);
int uart_write_bytes(int port, const void *bytes, unsigned length);
int uart_read_bytes(int port, void *bytes, unsigned length, unsigned ticks);

#define IRAM_ATTR
#define DRAM_ATTR
typedef struct { int unused; } gpio_dev_t;
extern gpio_dev_t GPIO;
void gpio_ll_set_level(gpio_dev_t *dev, uint32_t pin, uint32_t level);
void gpio_ll_set_output_enable_ctrl(gpio_dev_t *dev, uint8_t pin, bool peripheral, bool inv);
void gpio_ll_set_output_signal_matrix_source(gpio_dev_t *dev, uint32_t pin, uint32_t signal, bool inv);
void gpio_ll_output_enable(gpio_dev_t *dev, uint32_t pin);
typedef int esp_timer_handle_t;
enum { ESP_TIMER_ISR = 1 };
typedef struct {
    void (*callback)(void *);
    void *arg;
    int dispatch_method;
    const char *name;
    bool skip_unhandled_events;
} esp_timer_create_args_t;
int64_t esp_timer_get_time(void);
esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *timer);
esp_err_t esp_timer_start_periodic(esp_timer_handle_t timer, uint64_t period_us);
