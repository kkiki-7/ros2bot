#ifndef __IMU_MATH_H__
#define __IMU_MATH_H__
// 纯计算部分：单位换算、WHO_AM_I 识别、陀螺零偏估计、零速判定。
// 不依赖 Arduino / Wire，主机原生单测直接包含本文件。
#include <stdint.h>
#include <cmath>

namespace imu_math
{
constexpr float kPi = 3.14159265358979f;
constexpr float kStandardGravity = 9.80665f; // m/s^2

// ---- LSM6DS3TR-C 寄存器（数据手册 DS12751）----
constexpr uint8_t kRegWhoAmI = 0x0F;
constexpr uint8_t kRegCtrl1Xl = 0x10; // 加速度 ODR/量程
constexpr uint8_t kRegCtrl2G = 0x11;  // 陀螺 ODR/量程
constexpr uint8_t kRegCtrl3C = 0x12;  // BDU / IF_INC / SW_RESET
constexpr uint8_t kRegStatus = 0x1E;  // XLDA=bit0, GDA=bit1
constexpr uint8_t kRegOutG = 0x22;    // OUTX_L_G，连续 12 字节 = gyro XYZ + acc XYZ
constexpr uint8_t kCtrl3cSwReset = 0x01;
constexpr uint8_t kCtrl3cBduIfInc = 0x44; // BDU=1(bit6) IF_INC=1(bit2)
// 208 Hz，陀螺 +-245 dps 档(FS_G=00,FS_125=0，额定量程 245 dps，灵敏度 8.75 mdps/LSB)；
// 加速度 208 Hz，+-2 g，抗混叠 400 Hz
constexpr uint8_t kCtrl2GValue = 0x50;
constexpr uint8_t kCtrl1XlValue = 0x50;
constexpr uint8_t kStatusXlda = 0x01;
constexpr uint8_t kStatusGda = 0x02;

// 灵敏度（手册 Table 3）：陀螺 245 dps 档 8.75 mdps/LSB；加速度 2 g 档 0.061 mg/LSB
constexpr float kGyroDpsPerLsb = 0.00875f;
constexpr float kAccGPerLsb = 0.000061f;

inline float gyro_raw_to_rads(int16_t raw)
{
    return static_cast<float>(raw) * kGyroDpsPerLsb * (kPi / 180.0f);
}

inline float acc_raw_to_ms2(int16_t raw)
{
    return static_cast<float>(raw) * kAccGPerLsb * kStandardGravity;
}

enum ChipType : uint8_t
{
    IMU_CHIP_NONE = 0,
    IMU_CHIP_LSM6DS3TRC = 1, // WHO_AM_I(0x0F)=0x6A，地址 0x6A/0x6B
    IMU_CHIP_LSM6DS3 = 2,    // WHO_AM_I(0x0F)=0x69
    IMU_CHIP_MPU6050 = 3,    // 地址 0x68，WHO_AM_I(0x75)=0x68
};

// 按 I2C 地址 + WHO_AM_I 返回值分类。注意 LSM6DSL 与 LSM6DS3TR-C 同为 0x6A，无法区分，
// 二者寄存器/量程兼容，按 TR-C 处理。
inline ChipType classify_chip(uint8_t address, uint8_t who_am_i)
{
    if (address == 0x6A || address == 0x6B)
    {
        if (who_am_i == 0x6A)
            return IMU_CHIP_LSM6DS3TRC;
        if (who_am_i == 0x69)
            return IMU_CHIP_LSM6DS3;
        return IMU_CHIP_NONE;
    }
    if (address == 0x68 && who_am_i == 0x68)
        return IMU_CHIP_MPU6050;
    return IMU_CHIP_NONE;
}

// 串口日志 / OLED 用的识别名。short_name 不超过 5 个字符。
inline const char *chip_name(ChipType chip)
{
    switch (chip)
    {
    case IMU_CHIP_LSM6DS3TRC: return "LSM6DS3TR-C";
    case IMU_CHIP_LSM6DS3: return "LSM6DS3";
    case IMU_CHIP_MPU6050: return "MPU6050";
    default: return "none";
    }
}

inline const char *chip_short_name(ChipType chip)
{
    switch (chip)
    {
    case IMU_CHIP_LSM6DS3TRC: return "LSMTR";
    case IMU_CHIP_LSM6DS3: return "LSM";
    case IMU_CHIP_MPU6050: return "MPU";
    default: return "noIMU";
    }
}

// ---- 零速判定 ----
// 轮速单位 mm/s（Kinematics::motor_speed）。outputs_zero 来自控制任务（四路 PWM 输出全 0），
// 不依赖编码器，防止编码器失效时误判静止。
constexpr float kWheelStillMmps = 1.0f;

inline bool wheels_still(const float wheel_mmps[4], bool outputs_zero)
{
    if (!outputs_zero)
        return false;
    for (int i = 0; i < 4; ++i)
    {
        if (!std::isfinite(wheel_mmps[i]) || std::fabs(wheel_mmps[i]) > kWheelStillMmps)
            return false;
    }
    return true;
}

// ---- 陀螺零偏估计 ----
// 阶段 1：上电静止采集 kCalibMs(2 s)，取均值；方差/幅值超限则判失败并重来。
// 阶段 2：零速更新(ZUPT)：四轮静止且 |gyro-bias| < 0.02 rad/s 持续 1 s 后，用慢 EMA 修正零偏。
class GyroBiasEstimator
{
public:
    static constexpr uint32_t kCalibMs = 2000;
    static constexpr uint32_t kZuptHoldMs = 1000;
    static constexpr float kZuptGyroLimit = 0.02f;   // rad/s
    static constexpr uint32_t kMaxGapMs = 200;       // 样本间隔超过它(掉线重连等)就重新计时
    static constexpr float kZuptTauMs = 30000.0f;    // EMA 时间常数 30 s
    static constexpr float kCalibMaxBias = 0.35f;    // rad/s(约 20 dps)，超出视为传感器异常
    static constexpr float kCalibMaxStd = 0.03f;     // rad/s，超出视为标定期间在动

    GyroBiasEstimator() { reset(); }

    void reset()
    {
        for (int i = 0; i < 3; ++i)
            bias_[i] = sum_[i] = sum_sq_[i] = 0.0f;
        count_ = 0;
        calib_start_ms_ = 0;
        calib_started_ = false;
        calibrated_ = false;
        still_since_ms_ = 0;
        still_active_ = false;
        last_ms_ = 0;
        zupt_updates_ = 0;
    }

    // 标定阶段喂样本(rad/s，未减零偏)。返回 true 表示标定窗口已结束(成功或失败见 calibrated())。
    // 标定失败时内部已清零累计量，调用者可继续喂样本以开始新一轮窗口。
    bool feed_calibration(const float gyro[3], uint32_t now_ms)
    {
        // 样本断档超过 kMaxGapMs：丢弃已累计的窗口重新开始(运行期补标定时调用间隔约 50 ms)。
        if (calib_started_ && static_cast<uint32_t>(now_ms - calib_last_ms_) > kMaxGapMs)
            calib_started_ = false;
        calib_last_ms_ = now_ms;
        if (!calib_started_)
        {
            calib_started_ = true;
            calib_start_ms_ = now_ms;
            count_ = 0;
            for (int i = 0; i < 3; ++i)
                sum_[i] = sum_sq_[i] = 0.0f;
        }
        for (int i = 0; i < 3; ++i)
        {
            sum_[i] += gyro[i];
            sum_sq_[i] += gyro[i] * gyro[i];
        }
        ++count_;
        if (static_cast<uint32_t>(now_ms - calib_start_ms_) < kCalibMs)
            return false;
        calib_started_ = false; // 窗口结束
        if (count_ < 10)
            return true; // 样本太少，失败
        float mean[3], worst_std = 0.0f, worst_bias = 0.0f;
        for (int i = 0; i < 3; ++i)
        {
            mean[i] = sum_[i] / count_;
            float var = sum_sq_[i] / count_ - mean[i] * mean[i];
            if (var < 0.0f)
                var = 0.0f;
            const float sd = std::sqrt(var);
            if (sd > worst_std)
                worst_std = sd;
            if (std::fabs(mean[i]) > worst_bias)
                worst_bias = std::fabs(mean[i]);
        }
        last_std_ = worst_std;
        last_bias_ = worst_bias;
        if (worst_std <= kCalibMaxStd && worst_bias <= kCalibMaxBias)
        {
            for (int i = 0; i < 3; ++i)
                bias_[i] = mean[i];
            calibrated_ = true;
            // 新零偏生效，零速更新状态重新开始
            still_active_ = false;
            last_ms_ = 0;
        }
        return true;
    }

    // 运行期补标定：车不再静止时放弃当前窗口。
    void abort_calibration() { calib_started_ = false; }
    bool window_open() const { return calib_started_; }
    // 运行期要求重新标定（保留旧零偏数值，直到新窗口成功）。
    void request_recalibration()
    {
        calibrated_ = false;
        calib_started_ = false;
    }

    // 运行期零速更新，每个新样本调用一次。gyro 为未减零偏的原始 rad/s。
    // 返回 true 表示本次样本参与了零偏修正。
    bool feed_zupt(const float gyro[3], bool wheels_stopped, uint32_t now_ms)
    {
        if (!calibrated_)
            return false;
        const uint32_t dt_ms = last_ms_ == 0 ? 0 : static_cast<uint32_t>(now_ms - last_ms_);
        last_ms_ = now_ms;
        if (dt_ms > kMaxGapMs)
        {
            // 长间隔(重连/任务停顿)：静止计时作废，且本次不做 EMA。
            still_active_ = false;
            return false;
        }
        float norm_sq = 0.0f;
        for (int i = 0; i < 3; ++i)
        {
            const float d = gyro[i] - bias_[i];
            norm_sq += d * d;
        }
        const bool quiet = wheels_stopped && norm_sq < kZuptGyroLimit * kZuptGyroLimit;
        if (!quiet)
        {
            still_active_ = false;
            return false;
        }
        if (!still_active_)
        {
            still_active_ = true;
            still_since_ms_ = now_ms;
            return false;
        }
        if (static_cast<uint32_t>(now_ms - still_since_ms_) < kZuptHoldMs || dt_ms == 0)
            return false;
        float alpha = static_cast<float>(dt_ms) / kZuptTauMs;
        if (alpha > 0.05f)
            alpha = 0.05f; // 长间隔(掉线重连)时限幅，避免一次大步长
        for (int i = 0; i < 3; ++i)
            bias_[i] += alpha * (gyro[i] - bias_[i]);
        ++zupt_updates_;
        return true;
    }

    bool calibrated() const { return calibrated_; }
    const float *bias() const { return bias_; }
    float last_calib_std() const { return last_std_; }
    float last_calib_bias() const { return last_bias_; }
    uint32_t zupt_updates() const { return zupt_updates_; }
    bool zupt_holding() const { return still_active_; }

private:
    float bias_[3];
    float sum_[3];
    float sum_sq_[3];
    uint32_t count_;
    uint32_t calib_start_ms_;
    uint32_t calib_last_ms_{0};
    bool calib_started_;
    bool calibrated_;
    uint32_t still_since_ms_;
    bool still_active_;
    uint32_t last_ms_;
    uint32_t zupt_updates_;
    float last_std_{0.0f};
    float last_bias_{0.0f};
};
} // namespace imu_math

#endif
