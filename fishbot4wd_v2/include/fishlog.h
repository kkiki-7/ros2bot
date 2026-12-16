/**
 * @file fishlog.h
 * @author fishros (fishros@foxmail.com)
 * @brief 日志管理类
 * @version V1.0.0
 * @date 2023-01-04
 *
 * @copyright Copyright (c) fishros.com & fishros.org.cn 2023
 *
 */
#ifndef __FISHLOG_H__
#define __FISHLOG_H__

#define LOG_LEVEL_DEBUG 0
#define LOG_LEVEL_INFO 1
#define LOG_LEVEL_WARN 2
#define LOG_LEVEL_NONE 8

#ifdef FISHBOT_NATIVE_TEST

#include <cstdarg>
#include <cstdint>
#include <cstdio>

class FishLog
{
public:
    using NativeHook = void (*)(uint8_t level, const char *tag, const char *msg);

private:
    NativeHook hook_{nullptr};
    FishLog() = default;

public:
    static FishLog &getInstance()
    {
        static FishLog instance;
        return instance;
    }
    template <typename T>
    void setLogTarget(T &)
    {
    }
    void setLogTargetNull()
    {
    }
    void setNativeHook(NativeHook hook)
    {
        hook_ = hook;
    }
    ~FishLog() = default;
    FishLog(const FishLog &) = delete;
    FishLog &operator=(const FishLog &) = delete;

    int log(uint8_t level, const char *format, ...)
    {
        if (format == nullptr)
        {
            return 0;
        }
        char buf[256];
        va_list args;
        va_start(args, format);
        int len = std::vsnprintf(buf, sizeof(buf), format, args);
        va_end(args);
        if (hook_ != nullptr)
        {
            hook_(level, "", buf);
        }
        else if (level >= LOG_LEVEL_WARN)
        {
            std::fprintf(stderr, "%s", buf);
        }
        return len;
    }

    void nativeEmit(uint8_t level, const char *tag, const char *format, ...)
    {
        if (hook_ == nullptr && level < LOG_LEVEL_WARN)
        {
            return;
        }
        char buf[256];
        buf[0] = '\0';
        if (format != nullptr)
        {
            va_list args;
            va_start(args, format);
            std::vsnprintf(buf, sizeof(buf), format, args);
            va_end(args);
        }
        const char *safe_tag = (tag != nullptr) ? tag : "";
        if (hook_ != nullptr)
        {
            hook_(level, safe_tag, buf);
        }
        else if (level >= LOG_LEVEL_WARN)
        {
            std::fprintf(stderr, "W[%s]: %s\n", safe_tag, buf);
        }
    }
};

#define fishlog_set_target(stream) FishLog::getInstance().setLogTarget(stream)
#define fishlog_set_target_null() FishLog::getInstance().setLogTargetNull()

#define fishlog_debug(log_name, fmt, ...)                                                        \
    do                                                                                           \
    {                                                                                            \
        FishLog::getInstance().nativeEmit(LOG_LEVEL_DEBUG, (log_name), (fmt), ##__VA_ARGS__);    \
    } while (0)

#define FISHLOG_WARN(log_name, fmt, ...)                                                         \
    do                                                                                           \
    {                                                                                            \
        FishLog::getInstance().nativeEmit(LOG_LEVEL_WARN, (log_name), (fmt), ##__VA_ARGS__);     \
    } while (0)

#else

#include "Arduino.h"

class FishLog
{
private:
    char log_buff[512];
    Stream *target{nullptr};
    FishLog() = default;

public:
    static FishLog &getInstance()
    {
        static FishLog instance;
        return instance;
    }
    void setLogTarget(Stream &stream)
    {
        target = &stream;
    };
    void setLogTargetNull()
    {
        target = nullptr;
    }
    ~FishLog() = default;
    FishLog(const FishLog &) = delete;
    FishLog &operator=(const FishLog &) = delete;

public:
    int log(uint8_t level, const char *format, ...)
    {
        if (target != nullptr)
        {
            char loc_buf[64];
            char *temp = loc_buf;
            va_list arg;
            va_list copy;
            va_start(arg, format);
            va_copy(copy, arg);
            int len = vsnprintf(temp, sizeof(loc_buf), format, copy);
            va_end(copy);
            if (len < 0)
            {
                va_end(arg);
                return 0;
            };
            if (len >= sizeof(loc_buf))
            {
                temp = (char *)malloc(len + 1);
                if (temp == NULL)
                {
                    va_end(arg);
                    return 0;
                }
                len = vsnprintf(temp, len + 1, format, arg);
            }
            va_end(arg);
            len = target->write((uint8_t *)temp, len);
            if (temp != loc_buf)
            {
                free(temp);
            }
            return len;
        }
        return -1;
    }
};

#define fishlog_set_target(stream) FishLog::getInstance().setLogTarget(stream);
#define fishlog_set_target_null() FishLog::getInstance().setLogTargetNull();

#define fishlog_debug(log_name, fmt, arg...)                                                           \
    do                                                                                                 \
    {                                                                                                  \
        FishLog::getInstance().log(LOG_LEVEL_DEBUG, "[%d]@%d>D:" fmt "\n", millis(), __LINE__, ##arg); \
    } while (0);

#define FISHLOG_WARN(log_name, fmt, arg...)                                                            \
    do                                                                                                 \
    {                                                                                                  \
        FishLog::getInstance().log(LOG_LEVEL_WARN, "[%lu]@%d>W:" fmt "\n",                             \
                                   static_cast<unsigned long>(millis()), __LINE__, ##arg);             \
    } while (0)

#endif // FISHBOT_NATIVE_TEST

#endif // __FISHLOG_H__
