/**
 * @file main.cpp
 * @brief 程序入口（setup/loop 双任务结构）
 *
 * 这份代码是整个固件的"起点"。理解它只需要记住一件事：
 *   ESP32 是双核的，这里用了"两个任务"：
 *     - 核心任务 loop()：只管控制（PID、电机输出），要求实时
 *     - 另一个任务 transport：只管 micro-ROS 通信，可能阻塞
 *   控制不主动等待通信/I/O；跨核 Flash/cache、驱动和调度时延仍需板端验证。
 */
#include <Arduino.h>        // Arduino 框架基础（pinMode/delay/millis 等）
#include "fishbot.h"        // FishBot 主类的声明：setup_fishbot / loop_fishbot_control 等
#include <atomic>

// STARTUP_STATE_BEGIN
static std::atomic<bool> startup_fault{false};
static bool control_ready = false; // Only setup()/loop() access this flag.
static std::atomic<uint32_t> control_deadline_misses{0}; // Debugger-visible, not a board measurement.

static void wait_control_period()
{
  static TickType_t last_wake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(10); // Preserve the original nominal 10ms budget.
  const TickType_t now = xTaskGetTickCount();
  if (static_cast<TickType_t>(now - last_wake) >= period)
  {
    ++control_deadline_misses;
    if (control_ready)
    {
      notify_control_deadline();
      stop_fishbot_motion(); // Reject the previous command, do not replay missed cycles.
    }
    last_wake = now;
  }
  vTaskDelayUntil(&last_wake, period);
}
// STARTUP_STATE_END

/**
 * @brief micro-ROS 通信任务（跑在另一个 FreeRTOS 任务里）
 * @param param FreeRTOS 任务参数，这里不用
 */
void fishbot_loop_transport_task(void *param)
{
  if (!setup_fishbot_transport())
  {
    startup_fault.store(true, std::memory_order_release);
    notify_control_startup_failure();
    Serial.println("transport setup failed; control locked until restart");
    vTaskDelete(nullptr);
    return;
  }
  while (true)                 // 通信任务永不退出
  {
    loop_fishbot_transport();  // 状态机：等待 agent / 建实体 / spin 收发数据
  }
}

/**
 * @brief Arduino 标准初始化函数，上电后只执行一次
 */
void setup()
{
  if (!setup_fishbot())
  {
    Serial.println("hardware setup failed; control not started");
    return;
  }
  control_ready = true;
  // 创建 FreeRTOS 任务，把通信逻辑放到"0 号核心"
  if (xTaskCreatePinnedToCore(
      fishbot_loop_transport_task,  // 任务函数
      "transport_task",             // 任务名字（调试用）
      10240,                        // 栈大小 10240 字节（micro-ROS 需要较大栈）
      NULL,                         // 传给任务的参数，无
      1,                            // 与 Arduino loopTask 同为优先级1；依靠双核隔离
      NULL,                         // 任务句柄，不需要
      0) != pdPASS)                  // 绑定到 CPU 核心 0
  {
    startup_fault.store(true, std::memory_order_release);
    notify_control_startup_failure();
    stop_fishbot_motion();
    Serial.println("transport task creation failed; control locked until restart");
  }
}

/**
 * @brief Arduino 主循环，setup 之后无限执行
 */
void loop()
{
  wait_control_period();       // Absolute tick cadence; no catch-up PWM burst after an overrun.
  if (!control_ready)
    return;
  if (startup_fault.load(std::memory_order_acquire))
  {
    process_control_safety_events();
    stop_fishbot_motion();
    return;
  }
  loop_fishbot_control();      // 读编码器 → 算里程计 → PID → 输出 PWM 到电机
}
