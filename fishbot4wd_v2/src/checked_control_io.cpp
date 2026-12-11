#include <Arduino.h>
#include "checked_control_io.h"

bool TrustedPcnt::init(int unit, int pin_a, int pin_b) {
    initialized_ = false;
    if (unit < 0 || unit >= 4) return false;
    unit_ = static_cast<pcnt_unit_t>(unit);
    pinMode(pin_a, INPUT_PULLUP); pinMode(pin_b, INPUT_PULLUP);
    pcnt_config_t cfg{};
    cfg.pulse_gpio_num = pin_a; cfg.ctrl_gpio_num = pin_b;
    cfg.lctrl_mode = PCNT_MODE_REVERSE; cfg.hctrl_mode = PCNT_MODE_KEEP;
    cfg.pos_mode = PCNT_COUNT_DEC; cfg.neg_mode = PCNT_COUNT_INC;   // 方向/倍频沿用原库配置（A/B 双通道 4 倍频）
    // 限值放到 16 位范围的最大值：软件在 |raw|>=kPcntRecenterAbs 时回中，计数器正常运行永远碰不到限值；
    // 限值事件仍保持使能，只作为“回中失效”的故障检测（置 limit_event -> COUNTER_LIMIT 锁存）。
    cfg.counter_h_lim = static_cast<int16_t>(fishbot_safety::kPcntHardwareLimit);
    cfg.counter_l_lim = static_cast<int16_t>(-fishbot_safety::kPcntHardwareLimit);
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
    // 毛刺滤波 1000 个 APB 周期(80 MHz -> 12.5 us)沿用原配置；最高边沿率 15840/s(63 us/边)远大于它。
    acc_.reset();
    initialized_ = true; return true;
}

fishbot_safety::EncoderReading TrustedPcnt::read() {
    if (!initialized_) {
        fishbot_safety::EncoderReading sample{};
        sample.captured_us = micros(); sample.error = ESP_ERR_INVALID_STATE; return sample;
    }
    int16_t raw = 0; uint32_t events = 0;
    const esp_err_t count_result = pcnt_get_counter_value(unit_, &raw);
    const esp_err_t event_result = pcnt_get_event_status(unit_, &events);
    const uint32_t captured = micros();   // 读取之后取时间戳，作为该样本的采集时刻
    const bool limit = (events & (PCNT_EVT_H_LIM | PCNT_EVT_L_LIM)) != 0;
    bool recenter = false;
    auto sample = acc_.step(count_result != ESP_OK ? count_result : event_result, raw, limit, captured, recenter);
    if (recenter) {
        // 回中：清零硬件计数器。读数->清零之间的脉冲会丢失（<= kRecenterLossBoundTicks，见 pcnt_accumulator.h）。
        const esp_err_t cleared = pcnt_counter_clear(unit_);
        if (cleared == ESP_OK) acc_.recentered();
        else {
            acc_.invalidate();
            sample.error = cleared; sample.present = false; sample.coherent = false; sample.trusted = false;
        }
    }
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
