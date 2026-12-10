#pragma once
#include <cstdint>
#include <cstddef>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <string>
constexpr double PI = 3.14159265358979323846;
constexpr int INPUT_PULLUP = 2;
uint32_t micros();
uint32_t millis();
inline void pinMode(int, int) {}
struct FaultTestSerial {
    std::string output;
    void println(const char *s) { output += s; output += '\n'; }
    int printf(const char *fmt, ...) {
        char buf[512]; va_list args; va_start(args, fmt);
        int n = std::vsnprintf(buf, sizeof(buf), fmt, args); va_end(args); output += buf; return n;
    }
};
extern FaultTestSerial Serial;
