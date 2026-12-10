#pragma once
#include <cstdint>
using esp_err_t = int;
constexpr esp_err_t ESP_OK = 0, ESP_ERR_INVALID_STATE = 0x103, ESP_ERR_INVALID_ARG = 0x102;
enum pcnt_unit_t { PCNT_UNIT_0, PCNT_UNIT_1, PCNT_UNIT_2, PCNT_UNIT_3 };
enum pcnt_channel_t { PCNT_CHANNEL_0, PCNT_CHANNEL_1 };
enum { PCNT_MODE_REVERSE, PCNT_MODE_KEEP, PCNT_COUNT_DEC, PCNT_COUNT_INC };
constexpr uint32_t PCNT_EVT_H_LIM = 32, PCNT_EVT_L_LIM = 16;
struct pcnt_config_t { int pulse_gpio_num, ctrl_gpio_num, lctrl_mode, hctrl_mode, pos_mode, neg_mode;
    int16_t counter_h_lim, counter_l_lim; pcnt_unit_t unit; pcnt_channel_t channel; };
esp_err_t pcnt_unit_config(const pcnt_config_t *);
esp_err_t pcnt_counter_pause(pcnt_unit_t);
esp_err_t pcnt_intr_disable(pcnt_unit_t);
esp_err_t pcnt_counter_clear(pcnt_unit_t);
esp_err_t pcnt_set_filter_value(pcnt_unit_t, uint16_t);
esp_err_t pcnt_filter_enable(pcnt_unit_t);
esp_err_t pcnt_event_enable(pcnt_unit_t, uint32_t);
esp_err_t pcnt_counter_resume(pcnt_unit_t);
esp_err_t pcnt_get_counter_value(pcnt_unit_t, int16_t *);
esp_err_t pcnt_get_event_status(pcnt_unit_t, uint32_t *);
