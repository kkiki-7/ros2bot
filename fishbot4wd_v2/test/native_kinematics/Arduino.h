#pragma once
#include <cmath>
#include <cstdint>
constexpr double PI = 3.14159265358979323846;
struct TestSerial {
    template<class... Args> int printf(const char *, Args...) { return 0; }
};
extern TestSerial Serial;
