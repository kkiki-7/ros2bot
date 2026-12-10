/**
 * @file PidController.cpp
 * @brief 速度闭环 PID
 *
 * 一句话原理：
 *   目标速度 - 实测速度 = 误差
 *   误差越大，输出（PWM）越大；误差为 0 时输出保持不变（靠积分项维持）
 */
#include "PidController.h"     // 类声明：kp/ki/kd、target_、update() 等

/**
 * @brief 构造函数：可直接传 PID 三个参数
 */
PidController::PidController(float kp, float ki, float kd)
{
    update_pid(kp, ki, kd);    // 保存 kp/ki/kd 到成员变量
}

/**
 * @brief PID 核心计算，每 50ms 被调用一次
 * @param control 实测值（本工程里是轮子实际速度 mm/s）
 * @return 输出值（PWM，范围由 out_limit 设定，本工程 -100 ~ +100）
 */
float PidController::update(float control)
{
    float error = target_ - control;      // 误差 = 目标速度 - 实测速度
    derror_ = error_last_ - error;        // 误差变化量（注意这里是"上次-本次"，相当于取负的微分）
    error_last_ = error;                  // 记录本次误差，供下一轮使用

    error_sum_ += error;                  // 累积误差（积分项的核心）
    if (error_sum_ > intergral_up_)       // 积分限幅：防止长时间误差导致"积分饱和"
        error_sum_ = intergral_up_;       //   饱和后即使误差反向，也需要很久才能退出来
    if (error_sum_ < -1 * intergral_up_)  // 负方向同样限幅
        error_sum_ = -1 * intergral_up_;  //   （默认上限 2500，对应 50ms × 50mm/s 误差量级）

    // 三项相加：
    //   kp_ * error       比例项：误差大 → 推得猛，响应快，但太大会振荡
    //   ki_ * error_sum_  积分项：消除稳态误差（比如总差 10mm/s 永远补不上）
    //   kd_ * derror_     微分项：抑制变化率，起阻尼作用（本工程设为 0）
    float output = kp_ * error + ki_ * error_sum_ + kd_ * derror_;

    if (output > out_max_)                // 输出上限（本工程 100，对应最大 PWM）
        output = out_max_;                //   防止过冲损伤电机
    if (output < out_mix_)                // 输出下限（本工程 -100，允许反转）
        output = out_mix_;

    return output;                        // 交给 Es32McpwmMotor 去驱动电机
}

/**
 * @brief 更新目标速度
 * @param target 目标轮速，单位 mm/s（由 /cmd_vel 逆解得到）
 */
void PidController::update_target(float target)
{
    target_ = target;                     // 只改目标，不动积分项（避免抖动）
}

/**
 * @brief 更新 PID 三个参数
 */
void PidController::update_pid(float kp, float ki, float kd)
{
    kp_ = kp;                             // 比例系数
    ki_ = ki;                             // 积分系数
    kd_ = kd;                             // 微分系数
}

/**
 * @brief 复位控制器（清除运行状态，保留增益和限幅）
 */
void PidController::reset()
{
    last_output_ = 0.0f;                  // 上次输出清零
    target_ = 0.0f;                       // 目标速度清零
    // Preserve configured gains and output limits so a later command can restart.
    error_sum_ = 0.0f;                    // 积分累积清零（重要，否则残留积分会继续推）
    derror_ = 0.0f;                       // 误差变化清零
    error_last_ = 0.0f;                   // 上次误差清零
    error_pre_ = 0.0f;
}

/**
 * @brief 设置输出限幅
 * @param out_mix 下限（负值，允许反转）
 * @param out_max 上限（正值）
 */
void PidController::out_limit(float out_mix, float out_max)
{
    out_mix_ = out_mix;                   // 本工程传入 -100
    out_max_ = out_max;                   // 本工程传入 +100
}
