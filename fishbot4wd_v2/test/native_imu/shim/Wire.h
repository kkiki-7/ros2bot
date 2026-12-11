#pragma once
#include "Arduino.h"
// 假 I2C：寄存器级模型由测试里的 FakeBus 提供回调。
struct FakeBus; // 在测试 cpp 里定义
struct TwoWire
{
    uint8_t addr_{0}, reg_{0};
    uint8_t rx_[32]; uint8_t rx_len_{0}, rx_pos_{0};
    bool tx_has_reg_{false};
    uint8_t tx_vals_[8]; uint8_t tx_n_{0};
    void begin(int, int) {}
    void setClock(uint32_t) {}
    void setTimeOut(uint16_t) {}
    void beginTransmission(uint8_t a) { addr_ = a; tx_has_reg_ = false; tx_n_ = 0; }
    size_t write(uint8_t v) { if (!tx_has_reg_) { reg_ = v; tx_has_reg_ = true; } else if (tx_n_ < 8) tx_vals_[tx_n_++] = v; return 1; }
    uint8_t endTransmission(bool stop = true);
    uint8_t requestFrom(uint8_t a, uint8_t n);
    int available() { return rx_len_ - rx_pos_; }
    int read() { return rx_pos_ < rx_len_ ? rx_[rx_pos_++] : -1; }
};
extern TwoWire Wire;
