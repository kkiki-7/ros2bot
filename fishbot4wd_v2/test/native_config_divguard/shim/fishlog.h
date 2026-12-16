#pragma once

#include <cstdarg>
#include <cstdio>
#include <string>

struct FishLogTestSink
{
    unsigned debug_count = 0;
    unsigned warn_count = 0;
    std::string last_warn;

    void reset()
    {
        debug_count = 0;
        warn_count = 0;
        last_warn.clear();
    }

    void record_debug(const char *, const char *, ...)
    {
        ++debug_count;
    }

    void record_warn(const char *tag, const char *fmt, ...)
    {
        ++warn_count;
        char buf[256];
        va_list args;
        va_start(args, fmt);
        std::vsnprintf(buf, sizeof(buf), fmt, args);
        va_end(args);
        last_warn = std::string(tag ? tag : "") + ":" + buf;
    }
};

extern FishLogTestSink g_fishlog_sink;

#define fishlog_debug(log_name, fmt, ...) \
    g_fishlog_sink.record_debug((log_name), (fmt), ##__VA_ARGS__)

#define FISHLOG_WARN(log_name, fmt, ...) \
    g_fishlog_sink.record_warn((log_name), (fmt), ##__VA_ARGS__)
