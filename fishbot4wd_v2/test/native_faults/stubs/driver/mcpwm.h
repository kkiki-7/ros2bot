#pragma once
#include "pcnt.h"
enum mcpwm_unit_t { MCPWM_UNIT_0, MCPWM_UNIT_1 };
enum mcpwm_timer_t { MCPWM_TIMER_0, MCPWM_TIMER_1, MCPWM_TIMER_2 };
enum mcpwm_io_signals_t { MCPWM0A, MCPWM0B, MCPWM1A, MCPWM1B, MCPWM2A, MCPWM2B };
enum mcpwm_operator_t { MCPWM_OPR_A, MCPWM_OPR_B };
enum { MCPWM_UP_COUNTER, MCPWM_DUTY_MODE_0 };
struct mcpwm_config_t { uint32_t frequency; float cmpr_a, cmpr_b; int counter_mode, duty_mode; };
esp_err_t mcpwm_gpio_init(mcpwm_unit_t, mcpwm_io_signals_t, int);
esp_err_t mcpwm_init(mcpwm_unit_t, mcpwm_timer_t, const mcpwm_config_t *);
esp_err_t mcpwm_set_signal_low(mcpwm_unit_t, mcpwm_timer_t, mcpwm_operator_t);
esp_err_t mcpwm_set_duty(mcpwm_unit_t, mcpwm_timer_t, mcpwm_operator_t, float);
esp_err_t mcpwm_set_duty_type(mcpwm_unit_t, mcpwm_timer_t, mcpwm_operator_t, int);
