#pragma once

#include <cstdint>

struct TestWiFi
{
    void macAddress(uint8_t *mac)
    {
        for (int i = 0; i < 6; ++i)
            mac[i] = static_cast<uint8_t>(i);
    }
};

extern TestWiFi WiFi;
