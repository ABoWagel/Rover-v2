// Host-side stand-in for ESP-IDF's driver/ledc.h. Only what ServoMotorDriver uses.
// It records the last duty written per channel so tests can read back the pulse width.
#pragma once
#include <cstdint>

typedef int esp_err_t;
#define ESP_OK 0

typedef enum { LEDC_LOW_SPEED_MODE = 0, LEDC_SPEED_MODE_MAX } ledc_mode_t;
typedef enum { LEDC_TIMER_0 = 0, LEDC_TIMER_1, LEDC_TIMER_2, LEDC_TIMER_3, LEDC_TIMER_MAX } ledc_timer_t;
typedef enum { LEDC_CHANNEL_0 = 0, LEDC_CHANNEL_1, LEDC_CHANNEL_2, LEDC_CHANNEL_3,
               LEDC_CHANNEL_4, LEDC_CHANNEL_5, LEDC_CHANNEL_6, LEDC_CHANNEL_7, LEDC_CHANNEL_MAX } ledc_channel_t;
typedef enum { LEDC_TIMER_10_BIT = 10, LEDC_TIMER_14_BIT = 14 } ledc_timer_bit_t;
typedef enum { LEDC_AUTO_CLK = 0 } ledc_clk_cfg_t;

struct ledc_timer_config_t   { ledc_mode_t speed_mode; ledc_timer_bit_t duty_resolution; ledc_timer_t timer_num; uint32_t freq_hz; ledc_clk_cfg_t clk_cfg; };
struct ledc_channel_config_t { int gpio_num; ledc_mode_t speed_mode; ledc_channel_t channel; ledc_timer_t timer_sel; uint32_t duty; int hpoint; };

inline uint32_t g_ledcDuty[LEDC_CHANNEL_MAX] = {};

inline esp_err_t ledc_timer_config(const ledc_timer_config_t*)       { return ESP_OK; }
inline esp_err_t ledc_channel_config(const ledc_channel_config_t*)   { return ESP_OK; }
inline esp_err_t ledc_set_duty(ledc_mode_t, ledc_channel_t ch, uint32_t d) { g_ledcDuty[ch] = d; return ESP_OK; }
inline esp_err_t ledc_update_duty(ledc_mode_t, ledc_channel_t)       { return ESP_OK; }
inline esp_err_t ledc_stop(ledc_mode_t, ledc_channel_t ch, uint32_t) { g_ledcDuty[ch] = 0; return ESP_OK; }
