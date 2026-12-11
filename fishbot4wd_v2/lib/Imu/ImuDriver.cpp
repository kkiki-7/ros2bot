#include "ImuDriver.h"

using namespace imu_math;

/**
 * @param mpu MPU6050 后备驱动引用
 */
ImuDriver::ImuDriver(MPU6050 &mpu)
{
    mpu_ = &mpu;
}

bool ImuDriver::readRegs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    Wire.beginTransmission(address_);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0)
        return false;
    if (static_cast<uint8_t>(Wire.requestFrom(address_, len)) != len)
        return false;
    for (uint8_t i = 0; i < len; ++i)
    {
        if (!Wire.available())
            return false;
        buf[i] = static_cast<uint8_t>(Wire.read());
    }
    return true;
}

bool ImuDriver::readReg(uint8_t reg, uint8_t &value)
{
    return readRegs(reg, &value, 1);
}

bool ImuDriver::writeReg(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(address_);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

// 返回寄存器值，无应答返回 -1。
int ImuDriver::probeWhoAmI(uint8_t address, uint8_t reg)
{
    address_ = address;
    uint8_t value = 0;
    return readReg(reg, value) ? static_cast<int>(value) : -1;
}

// LSM6DS3/TR-C 初始化：软复位 -> BDU+IF_INC -> 208 Hz，+-245 dps 档 / +-2 g，并读回校验。
bool ImuDriver::initLsm()
{
    if (!writeReg(kRegCtrl3C, kCtrl3cSwReset))
    {
        init_error_ = "reset_write";
        return false;
    }
    // SW_RESET 自清零，手册要求等待；超时 100 ms。
    bool reset_done = false;
    for (int i = 0; i < 20; ++i)
    {
        delay(5);
        uint8_t ctrl3 = 0xFF;
        if (readReg(kRegCtrl3C, ctrl3) && (ctrl3 & kCtrl3cSwReset) == 0)
        {
            reset_done = true;
            break;
        }
    }
    if (!reset_done)
    {
        init_error_ = "reset_timeout";
        return false;
    }
    if (!writeReg(kRegCtrl3C, kCtrl3cBduIfInc) || !writeReg(kRegCtrl1Xl, kCtrl1XlValue) ||
        !writeReg(kRegCtrl2G, kCtrl2GValue))
    {
        init_error_ = "config_write";
        return false;
    }
    uint8_t c3 = 0, c1 = 0, c2 = 0;
    if (!readReg(kRegCtrl3C, c3) || !readReg(kRegCtrl1Xl, c1) || !readReg(kRegCtrl2G, c2) ||
        c3 != kCtrl3cBduIfInc || c1 != kCtrl1XlValue || c2 != kCtrl2GValue)
    {
        init_error_ = "config_readback";
        return false;
    }
    delay(150); // 陀螺开机稳定时间（手册典型 <=80 ms），之前的样本不用
    return true;
}

// 读一帧：成功且有新数据返回 true，并输出 rad/s、m/s^2（未减零偏）。
bool ImuDriver::readLsmSample(float gyro_rads[3], float acc_ms2[3])
{
    uint8_t status = 0;
    if (!readReg(kRegStatus, status) || (status & (kStatusGda | kStatusXlda)) != (kStatusGda | kStatusXlda))
        return false;
    uint8_t buf[12];
    if (!readRegs(kRegOutG, buf, 12))
        return false;
    int16_t raw[6];
    for (int i = 0; i < 6; ++i)
        raw[i] = static_cast<int16_t>(static_cast<uint16_t>(buf[2 * i]) | (static_cast<uint16_t>(buf[2 * i + 1]) << 8));
    for (int i = 0; i < 3; ++i)
    {
        gyro_rads[i] = gyro_raw_to_rads(raw[i]);
        acc_ms2[i] = acc_raw_to_ms2(raw[3 + i]);
    }
    return true;
}

bool ImuDriver::begin(int sda, int scl)
{
    imu_enable_ = false;
    sample_valid_ = false;
    chip_ = IMU_CHIP_NONE;
    init_error_ = "no_device";
    Wire.begin(sda, scl);
    Wire.setClock(400000); // Adafruit_SSD1306 每次 display() 后会把时钟恢复为 100 kHz，update() 里会再次设回
    Wire.setTimeOut(20); // 总线异常时最多卡 20 ms，别拖死 transport 任务

    who_6a_ = probeWhoAmI(0x6A, kRegWhoAmI);
    who_6b_ = probeWhoAmI(0x6B, kRegWhoAmI);
    ChipType found = IMU_CHIP_NONE;
    uint8_t found_addr = 0;
    if (who_6a_ >= 0 && classify_chip(0x6A, static_cast<uint8_t>(who_6a_)) != IMU_CHIP_NONE)
    {
        found = classify_chip(0x6A, static_cast<uint8_t>(who_6a_));
        found_addr = 0x6A;
    }
    else if (who_6b_ >= 0 && classify_chip(0x6B, static_cast<uint8_t>(who_6b_)) != IMU_CHIP_NONE)
    {
        found = classify_chip(0x6B, static_cast<uint8_t>(who_6b_));
        found_addr = 0x6B;
    }
    who_68_ = probeWhoAmI(0x68, 0x75); // MPU6050 WHO_AM_I
    if (found == IMU_CHIP_NONE && who_68_ >= 0)
    {
        found = classify_chip(0x68, static_cast<uint8_t>(who_68_));
        found_addr = 0x68;
    }
    chip_ = found;
    address_ = found_addr;
    if (found == IMU_CHIP_NONE)
    {
        return false; // imu 不可用
    }

    if (found == IMU_CHIP_MPU6050)
    {
        if (mpu_->begin() != 0)
        {
            chip_ = IMU_CHIP_NONE;
            init_error_ = "mpu_begin";
            return false;
        }
        delay(1000);
        mpu_->calcOffsets();
        imu_enable_ = true;
        sample_valid_ = true;
        init_error_ = "ok";
        return true;
    }

    // LSM6DS3 / LSM6DS3TR-C
    imu_enable_ = false;
    if (!initLsm())
    {
        chip_ = IMU_CHIP_NONE;
        return false;
    }
    // 上电静止标定：最多 3 个 2 s 窗口（标定期间被碰动会重来）。
    bias_.reset();
    const uint32_t deadline = millis() + 3 * GyroBiasEstimator::kCalibMs + 1500;
    while (!bias_.calibrated() && static_cast<int32_t>(millis() - deadline) < 0)
    {
        float g[3], a[3];
        if (readLsmSample(g, a))
            bias_.feed_calibration(g, millis());
        delay(4); // 约 208 Hz 输出节拍
    }
    // 芯片在且配置成功：先置 enable，运行期可补标定（见 update()）。
    imu_enable_ = true;
    sample_valid_ = false; // 等第一次 update 才有样本
    fail_count_ = 0;
    has_recal_ = has_reinit_ = false;
    if (!bias_.calibrated())
    {
        init_error_ = "calib_fail"; // 零偏过大(>0.35 rad/s)或标定期间不静止；运行期静止 2 s 后重试
        has_recal_ = true;
        last_recal_ms_ = millis();
        return false;
    }
    init_error_ = "ok";
    return true;
}

float ImuDriver::getYaw()
{
    return mpu_->getAngleZ();
}

bool ImuDriver::isEnable()
{
    return imu_enable_;
}

bool ImuDriver::selfHealDue(bool has, uint32_t last, uint32_t now) const
{
    return !has || static_cast<uint32_t>(now - last) >= kSelfHealIntervalMs;
}

// 运行期补标定：仅在四轮静止时累计窗口，窗口失败后 10 s 内不再开新窗口。
void ImuDriver::runtimeCalibrate(const float gyro[3], bool wheels_still, uint32_t now_ms)
{
    if (!wheels_still)
    {
        bias_.abort_calibration();
        return;
    }
    if (!bias_.window_open() && !selfHealDue(has_recal_, last_recal_ms_, now_ms))
        return;
    if (bias_.feed_calibration(gyro, now_ms))
    {
        has_recal_ = true;
        last_recal_ms_ = now_ms;
        if (bias_.calibrated())
        {
            ++recal_ok_count_;
            init_error_ = "ok";
        }
    }
}

bool ImuDriver::update(bool wheels_still, uint32_t now_ms)
{
    if (!imu_enable_)
        return false;
    if (chip_ == IMU_CHIP_MPU6050)
    {
        mpu_->update();
        return true;
    }
    Wire.setClock(400000); // OLED 的 display() 之后总线会回到 100 kHz
    float g[3], a[3];
    if (!readLsmSample(g, a))
    {
        sample_valid_ = false; // 读失败的这一拍不发旧数据
        if (fail_count_ < 255)
            ++fail_count_;
        // 连续失败(IMU 掉电复位后寄存器回默认值等)：限速重新初始化，保留已有零偏。
        if (fail_count_ >= kReinitFailCount && selfHealDue(has_reinit_, last_reinit_ms_, now_ms))
        {
            has_reinit_ = true;
            last_reinit_ms_ = now_ms;
            ++reinit_count_;
            if (initLsm())
            {
                fail_count_ = 0;
                init_error_ = "ok";
            }
        }
        return false;
    }
    fail_count_ = 0;
    if (!bias_.calibrated())
    {
        runtimeCalibrate(g, wheels_still, now_ms);
        sample_valid_ = false; // 未标定不出数据
        return false;
    }
    bias_.feed_zupt(g, wheels_still, now_ms);
    for (int i = 0; i < 3; ++i)
    {
        raw_gyro_[i] = g[i];
        gyro_[i] = g[i] - bias_.bias()[i];
        acc_[i] = a[i];
    }
    sample_valid_ = true;
    return true;
}

/**
 * @brief 欧拉角转四元数
 */
void ImuDriver::Euler2Quaternion(float roll, float pitch, float yaw, quaternion_imu_t &q)
{
    double cr = cos(roll * 0.5);
    double sr = sin(roll * 0.5);
    double cy = cos(yaw * 0.5);
    double sy = sin(yaw * 0.5);
    double cp = cos(pitch * 0.5);
    double sp = sin(pitch * 0.5);
    q.w = cy * cp * cr + sy * sp * sr;
    q.x = cy * cp * sr - sy * sp * cr;
    q.y = sy * cp * sr + cy * sp * cr;
    q.z = sy * cp * cr - cy * sp * sr;
}

/**
 * @brief 取最新样本。LSM6DS3 系列：已减零偏的 rad/s、m/s^2，不估计姿态（orientation 为单位四元数，
 *        上层须把 orientation_covariance[0] 置 -1）。MPU6050 后备路径保持原行为。
 */
void ImuDriver::getImuDriverData(imu_t &imu)
{
    if (chip_ == IMU_CHIP_LSM6DS3TRC || chip_ == IMU_CHIP_LSM6DS3)
    {
        imu.angular_velocity.x = gyro_[0];
        imu.angular_velocity.y = gyro_[1];
        imu.angular_velocity.z = gyro_[2];
        imu.linear_acceleration.x = acc_[0];
        imu.linear_acceleration.y = acc_[1];
        imu.linear_acceleration.z = acc_[2];
        imu.orientation_euler.x = imu.orientation_euler.y = imu.orientation_euler.z = 0.0f;
        imu.orientation.w = 1.0f;
        imu.orientation.x = imu.orientation.y = imu.orientation.z = 0.0f;
        return;
    }
    // MPU6050_light 以 deg/s、g 为单位；sensor_msgs/Imu 需要 rad/s、m/s^2。
    imu.angular_velocity.x = mpu_->getGyroX() / RAD_2_DEG;
    imu.angular_velocity.y = mpu_->getGyroY() / RAD_2_DEG;
    imu.angular_velocity.z = mpu_->getGyroZ() / RAD_2_DEG;

    imu.linear_acceleration.x = mpu_->getAccX() * kStandardGravity;
    imu.linear_acceleration.y = mpu_->getAccY() * kStandardGravity;
    imu.linear_acceleration.z = mpu_->getAccZ() * kStandardGravity;

    imu.orientation_euler.x = (mpu_->getAngleX() / RAD_2_DEG);
    imu.orientation_euler.y = (mpu_->getAngleY() / RAD_2_DEG);
    imu.orientation_euler.z = (mpu_->getAngleZ() / RAD_2_DEG);

    Euler2Quaternion(imu.orientation_euler.x, imu.orientation_euler.y, imu.orientation_euler.z,
                     imu.orientation);
}
