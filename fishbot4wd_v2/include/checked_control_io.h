#pragma once
#include "control_faults.h"
#include "pcnt_accumulator.h"
#include <driver/pcnt.h>
#include <driver/mcpwm.h>

// 可信编码器计数后端（直接使用 legacy driver/pcnt.h，不链接旧 Esp32PcntEncoder，不装 ISR）。
// 累计逻辑在 pcnt_accumulator.h（纯逻辑，主机可测）；本类只负责 IDF 调用与时间戳。
// 判据：unit 初始化全部成功 + 读取无错 + 无限值事件 + 单次增量在物理上限内 + 时间戳有序，才 trusted。
// 仅由控制任务调用 read()（唯一写入者）。
class TrustedPcnt {
    pcnt_unit_t unit_ = PCNT_UNIT_0;
    bool initialized_ = false;
    fishbot_safety::PcntAccumulator acc_;
public:
    bool init(int unit, int pin_a, int pin_b);
    fishbot_safety::EncoderReading read();
};

// Same synchronous IDF operation order and motor pin mapping as the inherited
// library, but initialization/write errors are no longer discarded.
class CheckedMotor {
    bool attached_[4] = {};
public:
    bool attachMotor(uint8_t id, uint8_t pin_a, uint8_t pin_b);
    bool updateMotorSpeed(int8_t id, int16_t percent);
};
