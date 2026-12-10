#pragma once
#include "control_faults.h"
#include <driver/pcnt.h>
#include <driver/mcpwm.h>

// Diagnostic-only PCNT adapter: does NOT manufacture accumulated ticks from
// the unproved library ISR. No ISR accumulator, reset compensation or trust flag.
class DiagnosticPcnt {
    pcnt_unit_t unit_ = PCNT_UNIT_0;
    bool initialized_ = false;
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
