#pragma once

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

constexpr double PI = 3.14159265358979323846;

class String
{
    std::string value_;

public:
    String() = default;
    String(const char *s) : value_(s ? s : "") {}
    explicit String(const std::string &s) : value_(s) {}

    const char *c_str() const { return value_.c_str(); }
    size_t length() const { return value_.size(); }
    bool startsWith(const char *prefix) const
    {
        if (!prefix)
            return false;
        const size_t n = std::strlen(prefix);
        return value_.size() >= n && value_.compare(0, n, prefix) == 0;
    }
    float toFloat() const { return std::strtof(value_.c_str(), nullptr); }
    long toInt() const { return std::strtol(value_.c_str(), nullptr, 10); }

    bool concat(const char *s)
    {
        if (s)
            value_ += s;
        return true;
    }
    bool concat(const String &s)
    {
        value_ += s.value_;
        return true;
    }
    bool concat(float v)
    {
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%.3f", static_cast<double>(v));
        value_ += buf;
        return true;
    }
    bool concat(uint32_t v)
    {
        value_ += std::to_string(v);
        return true;
    }
    bool concat(uint16_t v)
    {
        value_ += std::to_string(v);
        return true;
    }
};

struct TestSerial
{
    template <class... Args>
    int printf(const char *, Args...)
    {
        return 0;
    }
};

extern TestSerial Serial;

inline uint32_t millis()
{
    return 0;
}
