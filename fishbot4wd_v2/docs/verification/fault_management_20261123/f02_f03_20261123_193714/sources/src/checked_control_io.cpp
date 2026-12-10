#include <Arduino.h>
#include "checked_control_io.h"

bool DiagnosticPcnt::init(int unit, int pin_a, int pin_b) {
    initialized_ = false;
    if (unit < 0 || unit >= 4) return false;
    unit_ = static_cast<pcnt_unit_t>(unit);
    pinMode(pin_a, INPUT_PULLUP); pinMode(pin_b, INPUT_PULLUP);
    pcnt_config_t cfg{};
    cfg.pulse_gpio_num = pin_a; cfg.ctrl_gpio_num = pin_b;
    cfg.lctrl_mode = PCNT_MODE_REVERSE; cfg.hctrl_mode = PCNT_MODE_KEEP;
    cfg.pos_mode = PCNT_COUNT_DEC; cfg.neg_mode = PCNT_COUNT_INC;
    cfg.counter_h_lim = 100; cfg.counter_l_lim = -100; // Inherited configuration, not a speed threshold.
    cfg.unit = unit_; cfg.channel = PCNT_CHANNEL_0;
    if (pcnt_unit_config(&cfg) != ESP_OK) return false;
    cfg.pulse_gpio_num = pin_b; cfg.ctrl_gpio_num = pin_a;
    cfg.channel = PCNT_CHANNEL_1; cfg.pos_mode = PCNT_COUNT_INC; cfg.neg_mode = PCNT_COUNT_DEC;
    if (pcnt_unit_config(&cfg) != ESP_OK || pcnt_counter_pause(unit_) != ESP_OK ||
        pcnt_intr_disable(unit_) != ESP_OK || pcnt_counter_clear(unit_) != ESP_OK ||
        pcnt_set_filter_value(unit_, 1000) != ESP_OK || pcnt_filter_enable(unit_) != ESP_OK ||
        pcnt_event_enable(unit_, PCNT_EVT_H_LIM) != ESP_OK ||
        pcnt_event_enable(unit_, PCNT_EVT_L_LIM) != ESP_OK || pcnt_counter_resume(unit_) != ESP_OK)
        return false;
    // No ISR service is installed. Raw values/events remain diagnostics only;
    // silently missing multiple limit crossings is not solved by this adapter.
    initialized_ = true; return true;
}

fishbot_safety::EncoderReading DiagnosticPcnt::read() {
    fishbot_safety::EncoderReading sample{};
    sample.captured_us = micros();
    if (!initialized_) { sample.error = ESP_ERR_INVALID_STATE; return sample; }
    int16_t raw = 0; uint32_t events = 0;
    const esp_err_t count_result = pcnt_get_counter_value(unit_, &raw);
    const esp_err_t event_result = pcnt_get_event_status(unit_, &events);
    sample.captured_us = micros();
    sample.error = count_result != ESP_OK ? count_result : event_result;
    sample.present = sample.error == ESP_OK;
    sample.ticks = raw;
    sample.limit_event = (events & (PCNT_EVT_H_LIM | PCNT_EVT_L_LIM)) != 0 || raw <= -100 || raw >= 100;
    // A successful register read is not a coherent accumulated encoder sample.
    sample.coherent = false; sample.trusted = false;
    return sample;
}

bool CheckedMotor::attachMotor(uint8_t id, uint8_t pin_a, uint8_t pin_b) {
    if (id >= 4) return false;
    attached_[id] = false;
    const auto unit = id / 3 == 1 ? MCPWM_UNIT_1 : MCPWM_UNIT_0;
    const auto timer = static_cast<mcpwm_timer_t>(id % 3);
    if (mcpwm_gpio_init(unit, static_cast<mcpwm_io_signals_t>((id % 3) * 2), pin_a) != ESP_OK ||
        mcpwm_gpio_init(unit, static_cast<mcpwm_io_signals_t>((id % 3) * 2 + 1), pin_b) != ESP_OK) return false;
    mcpwm_config_t cfg{};
    cfg.frequency = 5000; cfg.cmpr_a = 0; cfg.cmpr_b = 0;
    cfg.counter_mode = MCPWM_UP_COUNTER; cfg.duty_mode = MCPWM_DUTY_MODE_0;
    if (mcpwm_init(unit, timer, &cfg) != ESP_OK) return false;
    attached_[id] = true;
    return updateMotorSpeed(id, 0);
}

bool CheckedMotor::updateMotorSpeed(int8_t id, int16_t percent) {
    if (id < 0 || id >= 4 || !attached_[id] || percent < -100 || percent > 100) return false;
    const auto unit = id / 3 == 1 ? MCPWM_UNIT_1 : MCPWM_UNIT_0;
    const auto timer = static_cast<mcpwm_timer_t>(id % 3);
    const auto inactive = percent > 0 ? MCPWM_OPR_B : MCPWM_OPR_A;
    const auto active = percent > 0 ? MCPWM_OPR_A : MCPWM_OPR_B;
    // Execute all operations even if one fails; caller receives failure and
    // attempts zero on EVERY wheel. This is not a hardware-atomic group write.
    const esp_err_t low = mcpwm_set_signal_low(unit, timer, inactive);
    const esp_err_t duty = mcpwm_set_duty(unit, timer, active, percent > 0 ? percent : -percent);
    const esp_err_t mode = mcpwm_set_duty_type(unit, timer, active, MCPWM_DUTY_MODE_0);
    return low == ESP_OK && duty == ESP_OK && mode == ESP_OK;
}
