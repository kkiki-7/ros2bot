#ifndef __IMU_H__
#define __IMU_H__
#include "Wire.h"
#include "MPU6050_light.h"
#include "ImuMath.h"

typedef struct
{
    float w;
    float x;
    float y;
    float z;
} quaternion_imu_t;

typedef struct
{
    float x;
    float y;
    float z;
} vector_3d_t;

typedef struct
{
    quaternion_imu_t orientation;
    vector_3d_t orientation_euler;
    vector_3d_t angular_velocity;
    vector_3d_t linear_acceleration;
} imu_t;

/**
 * IMU 驱动。上电时按 I2C 地址 + WHO_AM_I 自动识别：
 *   0x6A/0x6B 返回 0x6A -> LSM6DS3TR-C（本驱动自己读写寄存器，208 Hz，+-245 dps 档，+-2 g）
 *   0x6A/0x6B 返回 0x69 -> LSM6DS3（同上）
 *   0x68 返回 0x68      -> MPU6050（沿用 MPU6050_light，作后备）
 *   都没有              -> isEnable()==false
 * 线程约束：begin() 在 setup 中调用；update()/getImuDriverData() 只能在 transport 核
 * （与 OLED 共用 Wire）调用。轮速信息由调用方通过 update(wheels_still, now_ms) 传入，
 * 驱动本身不访问控制核数据。
 */
class ImuDriver
{
private:
    MPU6050 *mpu_;
    bool imu_enable_{false};
    imu_math::ChipType chip_{imu_math::IMU_CHIP_NONE};
    uint8_t address_{0};
    int who_6a_{-1}, who_6b_{-1}, who_68_{-1}; // 探测原始返回值，-1 表示无应答
    imu_math::GyroBiasEstimator bias_;
    float gyro_[3]{0, 0, 0};     // rad/s，已减零偏
    float raw_gyro_[3]{0, 0, 0}; // rad/s，未减零偏
    float acc_[3]{0, 0, 0};      // m/s^2
    bool sample_valid_{false};
    uint8_t fail_count_{0};
    // 运行期自愈（只在 update() 内、即 transport 核执行；每项最多 10 s 一次）
    static constexpr uint8_t kReinitFailCount = 20;      // 连续读失败 20 次(约 1 s)后重新初始化
    static constexpr uint32_t kSelfHealIntervalMs = 10000;
    bool has_recal_{false}, has_reinit_{false};
    uint32_t last_recal_ms_{0}, last_reinit_ms_{0};
    uint32_t recal_ok_count_{0}, reinit_count_{0};
    const char *init_error_{"not_started"};

    bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len);
    bool readReg(uint8_t reg, uint8_t &value);
    bool writeReg(uint8_t reg, uint8_t value);
    int probeWhoAmI(uint8_t address, uint8_t reg);
    bool initLsm();
    bool readLsmSample(float gyro_rads[3], float acc_ms2[3]);
    bool selfHealDue(bool has, uint32_t last, uint32_t now) const;
    void runtimeCalibrate(const float gyro[3], bool wheels_still, uint32_t now_ms);

public:
    /**
     * @param mpu MPU6050 后备驱动引用（仅在 0x68 识别到 MPU6050 时使用）
     */
    ImuDriver(MPU6050 &mpu);

    ~ImuDriver() = default;

    /**
     * @brief 识别并初始化 IMU，LSM6DS3 系列还会静止采集 2 s 估计陀螺零偏（阻塞约 2~7.5 s）。
     *        必须在电机输出已确认为 0 之后调用（见 setup_fishbot）。
     *        标定失败时 isEnable() 仍为 true（芯片在、配置成功），update() 返回 false，
     *        运行期车静止满 2 s 会自动补标定。
     * @param sda GPIO12
     * @param scl GPIO13
     * @return 芯片就绪且零偏已标定（可以出数据）
     */
    bool begin(int sda, int scl);

    bool isEnable();

    float getYaw();

    /**
     * @brief 采样并做零速更新。transport 核调用。
     * @param wheels_still 四轮静止（由调用方根据快照里的轮速/输出判定）
     * @param now_ms       单调毫秒时钟（millis()）
     * @return 本次读取是否得到新的有效样本。读失败/无新数据/尚未标定时返回 false，
     *         调用方这一拍不得发布 /imu（不重复发旧数据）。
     */
    bool update(bool wheels_still, uint32_t now_ms);

    static void Euler2Quaternion(float roll, float pitch, float yaw, quaternion_imu_t &q);

    void getImuDriverData(imu_t &imu);

    imu_math::ChipType chip() const { return chip_; }
    const char *chipName() const { return imu_math::chip_name(chip_); }
    const char *chipShortName() const { return imu_math::chip_short_name(chip_); }
    const char *initError() const { return init_error_; }
    uint8_t address() const { return address_; }
    int who6a() const { return who_6a_; }
    int who6b() const { return who_6b_; }
    int who68() const { return who_68_; }
    const imu_math::GyroBiasEstimator &bias() const { return bias_; }
    uint32_t recalibrationCount() const { return recal_ok_count_; }
    uint32_t reinitCount() const { return reinit_count_; }
};

#endif
