#include "fishbot_internal.h"

std::atomic<fishbot_wifi_status_t> wifi_status{FISHBOT_WIFI_STATUS_WAIT_CONNECT};
static std::atomic<int> wifi_disconnect_reason{0};

// WiFiEventCB 的回调函数,捕获 ESP32 系统中的 WiFi 事件
void WiFiEventCB(WiFiEvent_t event, WiFiEventInfo_t info)
{
    // ESP event task must not mutate Arduino Strings owned by transport.
    switch (event)
    {
    case SYSTEM_EVENT_STA_DISCONNECTED:
        wifi_disconnect_reason.store(info.wifi_sta_disconnected.reason, std::memory_order_relaxed);
        if (info.wifi_sta_disconnected.reason == 15)
        {
            wifi_status = FISHBOT_WIFI_STATUS_PASD_ERROR;
        }
        else if (info.wifi_sta_disconnected.reason == 201)
        {
            wifi_status = FISHBOT_WIFI_STATUS_NO_FOUND;
        }
        else
        {
            wifi_status = FISHBOT_WIFI_STATUS_UNKNOW;
        }
        break;
    case SYSTEM_EVENT_STA_GOT_IP:
        wifi_status = FISHBOT_WIFI_STATUS_GOT_IP;
        break;
    case SYSTEM_EVENT_STA_LOST_IP:
        wifi_status = FISHBOT_WIFI_STATUS_WAIT_CONNECT;
        break;
    };
}

void longPressClick()
{
    fishlog_debug("key", "longPressClick() detected.");
    if (config.motion_mode() == CONFIG_MOTION_MODE_MECANUM)
    {
        config.config("motion", CONFIG_MOTION_MODE_DIFFERENTIAL);
    }
    else
    {
        config.config("motion", CONFIG_MOTION_MODE_MECANUM);
    }
    esp_restart();
}

void doubleClick()
{
    fishlog_debug("key", "doubleClick() detected.");
    if (config.microros_transport_mode() == CONFIG_TRANSPORT_MODE_WIFI_UDP_CLIENT)
    {
        config.config("microros_mode", "serial");
    }
    else
    {
        config.config("microros_mode", "udp_client");
    }
    esp_restart();
}

void oneClick()
{
    static uint8_t display_mode = 0;
    display.updateDisplayMode(display_mode++);
}

// SLOW_IO_BEGIN
void service_slow_io()
{
    // Called only by transport. All post-setup OLED/String/button/ADC access
    // stays here or in transport callbacks; Wire is never touched by control.
    const auto status = wifi_status.load(std::memory_order_acquire);
    static fishbot_wifi_status_t shown = FISHBOT_WIFI_STATUS_UNKNOW;
    if (status != shown)
    {
        shown = status;
        switch (status)
        {
        case FISHBOT_WIFI_STATUS_GOT_IP:
            display.updateWIFIInfo("got ip", status);
            display.updateWIFIIp(WiFi.localIP().toString());
            break;
        case FISHBOT_WIFI_STATUS_PASD_ERROR: display.updateWIFIInfo("password error", status); break;
        case FISHBOT_WIFI_STATUS_NO_FOUND: display.updateWIFIInfo("wifi not found", status); break;
        case FISHBOT_WIFI_STATUS_WAIT_CONNECT: display.updateWIFIInfo("wait connect", status); break;
        default:
            display.updateWIFIInfo(String("unknown:") + String(wifi_disconnect_reason.load()), status);
            break;
        }
    }
    SensorSnapshot snapshot{};
    bool stopped = false;
    if (portTRY_ENTER_CRITICAL(&sensor_snapshot_mux, portMUX_TRY_LOCK))
    {
        snapshot = sensor_snapshot;
        portEXIT_CRITICAL(&sensor_snapshot_mux);
        stopped = snapshot.valid && snapshot.outputs_zero &&
            static_cast<uint32_t>(millis() - snapshot.captured_ms) <= CMD_VEL_TIMEOUT_MS;
    }
    if (stopped)
    {
        battery_voltage = 5.02f * (analogReadMilliVolts(14) * 1e-3f);
        display.updateBatteryInfo(battery_voltage);
    }
    display.updateCurrentTime(rmw_uros_epoch_millis());
    display.updateDisplay();
    button.tick(); // NVS/restart callbacks remain non-real-time work.
}
// SLOW_IO_END
