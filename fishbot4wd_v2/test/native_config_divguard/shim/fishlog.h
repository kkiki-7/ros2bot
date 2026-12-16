#pragma once

#include "../../../include/fishlog.h"

#include <cstdint>
#include <string>

struct FishLogTestSink
{
    unsigned debug_count = 0;
    unsigned warn_count = 0;
    std::string last_warn;

    FishLogTestSink()
    {
        FishLog::getInstance().setNativeHook(&FishLogTestSink::on_log);
    }

    void reset()
    {
        debug_count = 0;
        warn_count = 0;
        last_warn.clear();
        FishLog::getInstance().setNativeHook(&FishLogTestSink::on_log);
    }

    static void on_log(uint8_t level, const char *tag, const char *msg);
};

extern FishLogTestSink g_fishlog_sink;

inline void FishLogTestSink::on_log(uint8_t level, const char *tag, const char *msg)
{
    if (level == LOG_LEVEL_DEBUG)
    {
        ++g_fishlog_sink.debug_count;
    }
    else if (level == LOG_LEVEL_WARN)
    {
        ++g_fishlog_sink.warn_count;
        g_fishlog_sink.last_warn = std::string(tag ? tag : "") + ":" + (msg ? msg : "");
    }
}
