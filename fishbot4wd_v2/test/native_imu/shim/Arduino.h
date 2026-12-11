#pragma once
// 原生单测用的最小 Arduino 替身：假时钟，delay() 推进时间。
#include <cmath>
#include <cstddef>
#include <cstdint>
using byte = unsigned char;
extern uint32_t g_fake_ms;
extern void fake_on_delay(uint32_t ms); // 由测试定义：每次 delay 后让假传感器产生新样本
inline uint32_t millis() { return g_fake_ms; }
inline void delay(uint32_t ms) { g_fake_ms += ms; fake_on_delay(ms); }
