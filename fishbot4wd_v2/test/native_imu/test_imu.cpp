// IMU 原生单测：假 I2C 寄存器模型 + 假时钟，不碰硬件。
// 覆盖：单位换算、WHO_AM_I 分支、初始化寄存器值、上电零偏标定、零速更新(ZUPT)、读失败、MPU6050 后备。
#include "ImuDriver.h"
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>
#include <cmath>

#define CHECK(c) do { if (!(c)) throw std::runtime_error(std::string(#c) + " @line " + std::to_string(__LINE__)); } while (0)
static bool near(float a, float b, float tol = 1e-5f) { return std::abs(a - b) < tol; }

// ---------------- 假总线 ----------------
uint32_t g_fake_ms = 1000;
TwoWire Wire;
struct FakeDev
{
    bool present = false;
    uint8_t who = 0;       // WHO_AM_I 返回值
    uint8_t who_reg = 0x0F;
    uint8_t regs[256] = {};
    bool ready = false;
    int16_t gyro_raw[3] = {0, 0, 0};
    int16_t acc_raw[3] = {0, 0, 16384};
    int noise = 0;         // 伪随机噪声幅度(LSB)
    uint32_t lcg = 12345;
    bool nack_all = false; // 模拟总线故障
    bool data_fail = false;      // 只让数据寄存器(>=0x1E)读失败，控制寄存器仍可读写
    int nack_write_reg = -1;     // 写该寄存器时 NACK
    int ignore_write_reg = -1;   // 写该寄存器被静默丢弃（读回不一致）
    bool reset_sticky = false;   // SW_RESET 位不自清零
};
static FakeDev g_dev[3]; // 0:0x6A 1:0x6B 2:0x68
static FakeDev *dev_at(uint8_t a) { return a == 0x6A ? &g_dev[0] : a == 0x6B ? &g_dev[1] : a == 0x68 ? &g_dev[2] : nullptr; }
static void reset_bus() { for (auto &d : g_dev) d = FakeDev(); g_fake_ms = 1000; }
void fake_on_delay(uint32_t) { for (auto &d : g_dev) d.ready = true; }
static int16_t noisy(FakeDev &d, int16_t v)
{
    d.lcg = d.lcg * 1664525u + 1013904223u;
    return d.noise ? static_cast<int16_t>(v + static_cast<int>((d.lcg >> 16) % (2 * d.noise + 1)) - d.noise) : v;
}

uint8_t TwoWire::endTransmission(bool)
{
    FakeDev *d = dev_at(addr_);
    if (!d || !d->present || d->nack_all) return 2;
    if (tx_n_ > 0) { // 写寄存器
        if (d->nack_write_reg == reg_) return 2;
        if (d->ignore_write_reg == reg_) return 0;
        d->regs[reg_] = tx_vals_[0];
        if (reg_ == 0x12 && (tx_vals_[0] & 0x01) && !d->reset_sticky) d->regs[0x12] = 0; // SW_RESET 自清零
    }
    return 0;
}
uint8_t TwoWire::requestFrom(uint8_t a, uint8_t n)
{
    FakeDev *d = dev_at(a);
    rx_len_ = rx_pos_ = 0;
    if (!d || !d->present || d->nack_all) return 0;
    if (d->data_fail && reg_ >= 0x1E) return 0;
    for (uint8_t i = 0; i < n; ++i)
    {
        const uint8_t r = static_cast<uint8_t>(reg_ + i);
        uint8_t v = d->regs[r];
        if (r == d->who_reg) v = d->who;
        else if (r == 0x1E && a != 0x68) v = d->ready ? 0x03 : 0x00;
        else if (r >= 0x22 && r <= 0x2D && a != 0x68)
        {
            const int k = (r - 0x22) / 2;
            const int16_t raw = k < 3 ? noisy(*d, d->gyro_raw[k]) : noisy(*d, d->acc_raw[k - 3]);
            v = (r - 0x22) % 2 == 0 ? static_cast<uint8_t>(raw & 0xFF) : static_cast<uint8_t>((raw >> 8) & 0xFF);
            if (r == 0x2D) d->ready = false;
        }
        rx_[rx_len_++] = v;
    }
    return rx_len_;
}

static void make_lsm(int idx, uint8_t who) { g_dev[idx].present = true; g_dev[idx].who = who; g_dev[idx].who_reg = 0x0F; }
// rad/s -> 原始 LSB
static int16_t gyro_lsb(float rads) { return static_cast<int16_t>(std::lround(rads / (0.00875f * imu_math::kPi / 180.0f))); }

// ---------------- 单位 / 识别 ----------------
static void unit_conversion()
{
    using namespace imu_math;
    CHECK(near(gyro_raw_to_rads(1000), 1000 * 0.00875f * kPi / 180.0f, 1e-6f)); // 8.75 dps
    CHECK(near(gyro_raw_to_rads(1000), 0.152716f, 1e-5f));
    CHECK(near(gyro_raw_to_rads(-32768), -286.72f * kPi / 180.0f, 1e-3f));
    CHECK(near(acc_raw_to_ms2(16384), 16384 * 0.000061f * 9.80665f, 1e-4f));
    CHECK(near(acc_raw_to_ms2(16384), 9.8008f, 1e-3f));
    CHECK(near(acc_raw_to_ms2(-1), -0.000598f, 1e-5f));
}
static void who_am_i_branches()
{
    using namespace imu_math;
    CHECK(classify_chip(0x6A, 0x6A) == IMU_CHIP_LSM6DS3TRC);
    CHECK(classify_chip(0x6B, 0x6A) == IMU_CHIP_LSM6DS3TRC);
    CHECK(classify_chip(0x6A, 0x69) == IMU_CHIP_LSM6DS3);
    CHECK(classify_chip(0x6B, 0x69) == IMU_CHIP_LSM6DS3);
    CHECK(classify_chip(0x68, 0x68) == IMU_CHIP_MPU6050);
    CHECK(classify_chip(0x68, 0x6A) == IMU_CHIP_NONE);
    CHECK(classify_chip(0x6A, 0x6C) == IMU_CHIP_NONE); // LSM6DSO 等不支持
    CHECK(classify_chip(0x6A, 0x00) == IMU_CHIP_NONE);
    CHECK(classify_chip(0x3C, 0x68) == IMU_CHIP_NONE);
    CHECK(std::strcmp(chip_name(IMU_CHIP_LSM6DS3TRC), "LSM6DS3TR-C") == 0);
    CHECK(std::strlen(chip_short_name(IMU_CHIP_LSM6DS3TRC)) <= 5);
}
static void wheels_still_rules()
{
    float w0[4] = {0, 0, 0, 0}, w1[4] = {0, 0.5f, 0, -0.9f}, w2[4] = {0, 0, 3.0f, 0}, w3[4] = {0, NAN, 0, 0};
    CHECK(imu_math::wheels_still(w0, true));
    CHECK(imu_math::wheels_still(w1, true));
    CHECK(!imu_math::wheels_still(w0, false)); // PWM 输出非零
    CHECK(!imu_math::wheels_still(w2, true));
    CHECK(!imu_math::wheels_still(w3, true));
}

// ---------------- begin() 各分支 ----------------
static void begin_lsm6ds3trc_at_6a()
{
    reset_bus(); make_lsm(0, 0x6A);
    g_dev[0].gyro_raw[2] = gyro_lsb(0.10f); g_dev[0].noise = 3;
    MPU6050 mpu; ImuDriver d(mpu);
    CHECK(d.begin(12, 13));
    CHECK(d.isEnable() && d.chip() == imu_math::IMU_CHIP_LSM6DS3TRC && d.address() == 0x6A);
    CHECK(std::strcmp(d.chipName(), "LSM6DS3TR-C") == 0 && std::strcmp(d.initError(), "ok") == 0);
    CHECK(g_dev[0].regs[0x10] == 0x50 && g_dev[0].regs[0x11] == 0x50 && g_dev[0].regs[0x12] == 0x44);
    CHECK(mpu.begin_calls == 0); // 不应动用 MPU 后备
    CHECK(d.bias().calibrated() && near(d.bias().bias()[2], 0.10f, 0.003f));
    CHECK(near(d.bias().bias()[0], 0.0f, 0.003f));
    CHECK(g_fake_ms - 1000 >= 2000 && g_fake_ms - 1000 < 3000); // 标定约 2 s
}
static void begin_lsm6ds3_at_6b()
{
    reset_bus(); make_lsm(1, 0x69);
    MPU6050 mpu; ImuDriver d(mpu);
    CHECK(d.begin(12, 13));
    CHECK(d.chip() == imu_math::IMU_CHIP_LSM6DS3 && d.address() == 0x6B && d.who6a() == -1 && d.who6b() == 0x69);
}
static void begin_mpu6050_fallback()
{
    reset_bus();
    g_dev[2].present = true; g_dev[2].who = 0x68; g_dev[2].who_reg = 0x75;
    MPU6050 mpu; ImuDriver d(mpu);
    CHECK(d.begin(12, 13));
    CHECK(d.chip() == imu_math::IMU_CHIP_MPU6050 && d.address() == 0x68 && d.who68() == 0x68);
    CHECK(mpu.begin_calls == 1 && mpu.calc_calls == 1);
    mpu.gyro[2] = 180; imu_t out{}; CHECK(d.update(false, 1)); d.getImuDriverData(out);
    CHECK(mpu.update_calls == 1 && near(out.angular_velocity.z, 3.14159265f));
}
static void begin_no_device()
{
    reset_bus();
    MPU6050 mpu; ImuDriver d(mpu);
    CHECK(!d.begin(12, 13));
    CHECK(!d.isEnable() && d.chip() == imu_math::IMU_CHIP_NONE && std::strcmp(d.initError(), "no_device") == 0);
    CHECK(!d.update(true, 5)); // 不可用时 update 不得访问总线并返回 false
    CHECK(d.who6a() == -1 && d.who6b() == -1 && d.who68() == -1);
}
static void begin_unknown_who()
{
    reset_bus(); make_lsm(0, 0x6C); // LSM6DSO，不支持
    MPU6050 mpu; ImuDriver d(mpu);
    CHECK(!d.begin(12, 13) && !d.isEnable());
}
static void begin_rejects_huge_bias()
{
    reset_bus(); make_lsm(0, 0x6A);
    g_dev[0].gyro_raw[2] = 32767; // 约 4.99 rad/s 的恒定假偏置，复现“静止 wz 垃圾”类故障
    MPU6050 mpu; ImuDriver d(mpu);
    CHECK(!d.begin(12, 13));
    // 芯片在、配置成功但零偏不可信：isEnable 仍为 true，但不出数据，等待运行期补标定
    CHECK(d.isEnable() && !d.bias().calibrated() && std::strcmp(d.initError(), "calib_fail") == 0);
    CHECK(!d.update(true, g_fake_ms));
}
static void begin_rejects_moving_calibration()
{
    reset_bus(); make_lsm(0, 0x6A);
    g_dev[0].noise = 2000; // 标定期间剧烈抖动，标准差超限
    MPU6050 mpu; ImuDriver d(mpu);
    CHECK(!d.begin(12, 13));
    CHECK(d.isEnable() && std::strcmp(d.initError(), "calib_fail") == 0 && !d.update(false, g_fake_ms));
}
static void init_fail_reset_write()
{
    reset_bus(); make_lsm(0, 0x6A); g_dev[0].nack_write_reg = 0x12;
    MPU6050 mpu; ImuDriver d(mpu);
    CHECK(!d.begin(12, 13) && !d.isEnable() && std::strcmp(d.initError(), "reset_write") == 0);
    CHECK(d.chip() == imu_math::IMU_CHIP_NONE && !d.update(true, 1));
}
static void init_fail_reset_timeout()
{
    reset_bus(); make_lsm(0, 0x6A); g_dev[0].reset_sticky = true;
    MPU6050 mpu; ImuDriver d(mpu);
    CHECK(!d.begin(12, 13) && !d.isEnable() && std::strcmp(d.initError(), "reset_timeout") == 0);
    CHECK(g_fake_ms - 1000 >= 100); // 确实等满约 100 ms
}
static void init_fail_config_readback()
{
    reset_bus(); make_lsm(0, 0x6A); g_dev[0].ignore_write_reg = 0x11; // CTRL2_G 写不进去
    MPU6050 mpu; ImuDriver d(mpu);
    CHECK(!d.begin(12, 13) && !d.isEnable() && std::strcmp(d.initError(), "config_readback") == 0);
}
static void init_fail_config_write()
{
    reset_bus(); make_lsm(0, 0x6A); g_dev[0].nack_write_reg = 0x10;
    MPU6050 mpu; ImuDriver d(mpu);
    CHECK(!d.begin(12, 13) && !d.isEnable() && std::strcmp(d.initError(), "config_write") == 0);
}
static void begin_bus_dead()
{
    reset_bus(); make_lsm(0, 0x6A);
    g_dev[0].nack_all = true; // 总线无应答等同无器件
    MPU6050 mpu; ImuDriver d(mpu);
    CHECK(!d.begin(12, 13) && d.who6a() == -1);
}

// ---------------- 运行期 ----------------
static void sample_si_output()
{
    reset_bus(); make_lsm(0, 0x6A);
    MPU6050 mpu; ImuDriver d(mpu); CHECK(d.begin(12, 13));
    g_dev[0].gyro_raw[0] = 1000; g_dev[0].gyro_raw[2] = gyro_lsb(0.5f);
    g_dev[0].acc_raw[0] = 8192; g_dev[0].acc_raw[1] = 0; g_dev[0].acc_raw[2] = 16384;
    delay(5);
    imu_t o{}; CHECK(d.update(false, g_fake_ms)); d.getImuDriverData(o);
    CHECK(near(o.angular_velocity.x, 0.152716f, 1e-4f));
    CHECK(near(o.angular_velocity.z, 0.5f, 2e-3f));
    CHECK(near(o.linear_acceleration.x, 8192 * 0.000061f * 9.80665f, 1e-3f));
    CHECK(near(o.linear_acceleration.z, 9.8008f, 1e-3f));
    CHECK(near(o.orientation.w, 1.0f) && o.orientation.x == 0 && o.orientation.y == 0 && o.orientation.z == 0);
}
static void zupt_converges_only_when_still()
{
    reset_bus(); make_lsm(0, 0x6A);
    g_dev[0].gyro_raw[2] = gyro_lsb(0.02f);
    MPU6050 mpu; ImuDriver d(mpu); CHECK(d.begin(12, 13));
    const float b0 = d.bias().bias()[2];
    CHECK(near(b0, 0.02f, 2e-3f));
    g_dev[0].gyro_raw[2] = gyro_lsb(0.035f); // 零漂 +0.015 rad/s（门限 0.02 rad/s 以内才会被零速更新吸收）
    // 1) 车在动：零偏不动
    for (int i = 0; i < 400; ++i) { delay(50); d.update(false, g_fake_ms); }
    CHECK(near(d.bias().bias()[2], b0, 1e-6f));
    // 2) 静止但未满 1 s：零偏不动
    for (int i = 0; i < 18; ++i) { delay(50); d.update(true, g_fake_ms); }
    CHECK(near(d.bias().bias()[2], b0, 1e-6f));
    // 3) 静止持续：慢收敛(tau=30 s)。300 s 后应基本追上
    for (int i = 0; i < 6000; ++i) { delay(50); d.update(true, g_fake_ms); }
    CHECK(near(d.bias().bias()[2], 0.035f, 2e-3f));
    CHECK(d.bias().zupt_updates() > 1000);
    imu_t o{}; d.getImuDriverData(o);
    CHECK(std::abs(o.angular_velocity.z) < 2e-3f); // 静止输出已被拉回 0
}
static void zupt_ignores_real_rotation_even_if_wheels_report_still()
{
    reset_bus(); make_lsm(0, 0x6A);
    MPU6050 mpu; ImuDriver d(mpu); CHECK(d.begin(12, 13));
    const float b0 = d.bias().bias()[2];
    g_dev[0].gyro_raw[2] = gyro_lsb(0.2f); // 真实转动 0.2 rad/s > 0.05 门限（例如轮子打滑/编码器失效）
    for (int i = 0; i < 2000; ++i) { delay(50); d.update(true, g_fake_ms); }
    CHECK(near(d.bias().bias()[2], b0, 1e-6f));
}
static void zupt_slow_step_bound()
{
    reset_bus(); make_lsm(0, 0x6A);
    MPU6050 mpu; ImuDriver d(mpu); CHECK(d.begin(12, 13));
    g_dev[0].gyro_raw[2] = gyro_lsb(0.035f);
    for (int i = 0; i < 30; ++i) { delay(50); d.update(true, g_fake_ms); } // 1.5 s，刚过 1 s 保持窗
    CHECK(d.bias().bias()[2] < 0.002f); // 每步 alpha=50/30000，0.5 s 内最多修正 ~0.0003 rad/s
}
static void bus_failure_invalidates_sample()
{
    reset_bus(); make_lsm(0, 0x6A);
    MPU6050 mpu; ImuDriver d(mpu); CHECK(d.begin(12, 13));
    delay(5); CHECK(d.update(false, g_fake_ms));
    g_dev[0].nack_all = true;
    delay(5); CHECK(!d.update(false, g_fake_ms)); // 失败的这一拍立即返回 false，不再发旧数据
    for (int i = 0; i < 4; ++i) { delay(5); CHECK(!d.update(false, g_fake_ms)); }
    g_dev[0].nack_all = false; delay(5);
    CHECK(d.update(false, g_fake_ms));                                         // 恢复
}
static void zupt_gyro_limit_is_0_02()
{
    reset_bus(); make_lsm(0, 0x6A);
    MPU6050 mpu; ImuDriver d(mpu); CHECK(d.begin(12, 13));
    const float b0 = d.bias().bias()[2];
    g_dev[0].gyro_raw[2] = gyro_lsb(0.03f); // 比零偏大 0.03 rad/s：旧门限 0.05 会吸收，新门限 0.02 不吸收
    for (int i = 0; i < 1000; ++i) { delay(50); d.update(true, g_fake_ms); }
    CHECK(near(d.bias().bias()[2], b0, 1e-6f) && d.bias().zupt_updates() == 0);
}
static void zupt_resets_after_long_gap()
{
    reset_bus(); make_lsm(0, 0x6A);
    MPU6050 mpu; ImuDriver d(mpu); CHECK(d.begin(12, 13));
    g_dev[0].gyro_raw[2] = gyro_lsb(0.01f);
    for (int i = 0; i < 100; ++i) { delay(50); d.update(true, g_fake_ms); }
    const uint32_t n = d.bias().zupt_updates();
    CHECK(n > 50 && d.bias().zupt_holding());
    g_fake_ms += 500; fake_on_delay(0); // 掉线重连：间隔 500 ms > 200 ms
    d.update(true, g_fake_ms);
    CHECK(!d.bias().zupt_holding() && d.bias().zupt_updates() == n);
    for (int i = 0; i < 18; ++i) { delay(50); d.update(true, g_fake_ms); } // 重新计时不足 1 s
    CHECK(d.bias().zupt_updates() == n);
    for (int i = 0; i < 10; ++i) { delay(50); d.update(true, g_fake_ms); }
    CHECK(d.bias().zupt_updates() > n);
}
static void runtime_recalibration_after_boot_failure()
{
    reset_bus(); make_lsm(0, 0x6A);
    g_dev[0].gyro_raw[2] = 32767; // 启动标定失败
    MPU6050 mpu; ImuDriver d(mpu); CHECK(!d.begin(12, 13) && d.isEnable());
    g_dev[0].gyro_raw[2] = gyro_lsb(0.03f); // 现在恢复正常
    // 10 s 限速：启动失败后 8 s 内即使静止也不开窗口
    for (int i = 0; i < 160; ++i) { delay(50); CHECK(!d.update(true, g_fake_ms)); }
    CHECK(!d.bias().window_open() && !d.bias().calibrated());
    // 过了 10 s：开窗口；中途一动就放弃
    for (int i = 0; i < 80; ++i) { delay(50); d.update(true, g_fake_ms); }
    CHECK(d.bias().window_open());
    delay(50); d.update(false, g_fake_ms);
    CHECK(!d.bias().window_open());
    // 再静止满 2 s：补标定成功，之后出数据
    bool got = false;
    for (int i = 0; i < 60 && !got; ++i) { delay(50); got = d.update(true, g_fake_ms); }
    CHECK(d.bias().calibrated() && d.recalibrationCount() == 1 && std::strcmp(d.initError(), "ok") == 0);
    CHECK(near(d.bias().bias()[2], 0.03f, 3e-3f));
    delay(50); CHECK(d.update(true, g_fake_ms)); // 已标定的下一拍有数据
}
static void runtime_recalibration_failure_rate_limited()
{
    reset_bus(); make_lsm(0, 0x6A);
    g_dev[0].noise = 2000;
    MPU6050 mpu; ImuDriver d(mpu); CHECK(!d.begin(12, 13));
    unsigned windows = 0; bool was_open = false;
    for (int i = 0; i < 1000; ++i) { // 50 s
        delay(50); d.update(true, g_fake_ms);
        if (d.bias().window_open() && !was_open) ++windows;
        was_open = d.bias().window_open();
    }
    CHECK(windows >= 3 && windows <= 5); // 约每 12 s 一次(2 s 窗口 + 10 s 间隔)，不是连续重试
    CHECK(!d.bias().calibrated());
}
static void reinit_after_consecutive_read_failures()
{
    reset_bus(); make_lsm(0, 0x6A);
    MPU6050 mpu; ImuDriver d(mpu); CHECK(d.begin(12, 13));
    const float b0 = d.bias().bias()[2];
    g_dev[0].regs[0x10] = 0; g_dev[0].regs[0x11] = 0; g_dev[0].regs[0x12] = 0; // 模拟 IMU 掉电复位
    g_dev[0].data_fail = true;
    for (int i = 0; i < 19; ++i) { delay(50); CHECK(!d.update(false, g_fake_ms)); }
    CHECK(d.reinitCount() == 0);
    delay(50); CHECK(!d.update(false, g_fake_ms)); // 第 20 次失败触发重新初始化
    CHECK(d.reinitCount() == 1 && g_dev[0].regs[0x10] == 0x50 && g_dev[0].regs[0x11] == 0x50 && g_dev[0].regs[0x12] == 0x44);
    // 仍在失败：10 s 内不会再次重新初始化
    for (int i = 0; i < 100; ++i) { delay(50); d.update(false, g_fake_ms); }
    CHECK(d.reinitCount() == 1);
    for (int i = 0; i < 120; ++i) { delay(50); d.update(false, g_fake_ms); }
    CHECK(d.reinitCount() == 2);
    g_dev[0].data_fail = false; delay(50);
    CHECK(d.update(false, g_fake_ms) && near(d.bias().bias()[2], b0, 1e-6f)); // 恢复，零偏保留
}
static void legacy_mpu_conversions()
{
    MPU6050 mpu; ImuDriver driver(mpu); imu_t data{};
    mpu.gyro[0] = 180; mpu.gyro[1] = -90; mpu.gyro[2] = 360;
    mpu.acc[0] = -.5f; mpu.acc[1] = .25f; mpu.acc[2] = 1; mpu.angle[2] = 90;
    driver.getImuDriverData(data);
    CHECK(near(data.angular_velocity.x, 3.14159265f) && near(data.angular_velocity.y, -1.57079633f) && near(data.angular_velocity.z, 6.28318531f));
    CHECK(near(data.linear_acceleration.x, -4.903325f) && near(data.linear_acceleration.z, 9.80665f));
    CHECK(near(data.orientation.w, .70710678f) && near(data.orientation.z, .70710678f));
    CHECK(near(driver.getYaw(), 90));
}

int main()
{
    struct Case { const char *name; void (*run)(); };
    const Case cases[] = {
        {"unit_conversion", unit_conversion}, {"who_am_i_branches", who_am_i_branches}, {"wheels_still_rules", wheels_still_rules},
        {"begin_lsm6ds3trc_at_6a", begin_lsm6ds3trc_at_6a}, {"begin_lsm6ds3_at_6b", begin_lsm6ds3_at_6b},
        {"begin_mpu6050_fallback", begin_mpu6050_fallback}, {"begin_no_device", begin_no_device},
        {"begin_unknown_who", begin_unknown_who}, {"begin_rejects_huge_bias", begin_rejects_huge_bias},
        {"begin_rejects_moving_calibration", begin_rejects_moving_calibration}, {"begin_bus_dead", begin_bus_dead},
        {"init_fail_reset_write", init_fail_reset_write}, {"init_fail_reset_timeout", init_fail_reset_timeout},
        {"init_fail_config_readback", init_fail_config_readback}, {"init_fail_config_write", init_fail_config_write},
        {"zupt_gyro_limit_is_0_02", zupt_gyro_limit_is_0_02}, {"zupt_resets_after_long_gap", zupt_resets_after_long_gap},
        {"runtime_recalibration_after_boot_failure", runtime_recalibration_after_boot_failure},
        {"runtime_recalibration_rate_limited", runtime_recalibration_failure_rate_limited},
        {"reinit_after_consecutive_read_failures", reinit_after_consecutive_read_failures},
        {"sample_si_output", sample_si_output}, {"zupt_converges_only_when_still", zupt_converges_only_when_still},
        {"zupt_ignores_real_rotation", zupt_ignores_real_rotation_even_if_wheels_report_still},
        {"zupt_slow_step_bound", zupt_slow_step_bound}, {"bus_failure_invalidates_sample", bus_failure_invalidates_sample},
        {"legacy_mpu_conversions", legacy_mpu_conversions}};
    unsigned failed = 0;
    for (const auto &test : cases) {
        try { test.run(); std::cout << "PASS " << test.name << '\n'; }
        catch (const std::exception &e) { ++failed; std::cout << "FAIL " << test.name << ": " << e.what() << '\n'; }
    }
    return failed ? 1 : 0;
}
