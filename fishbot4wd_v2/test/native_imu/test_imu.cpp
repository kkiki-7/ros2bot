#include "ImuDriver.h"
#include <iostream>
#include <stdexcept>
#include <cmath>
TwoWire Wire;
#define CHECK(c) do { if (!(c)) throw std::runtime_error(#c); } while (0)
static bool near(float a, float b) { return std::abs(a - b) < 1e-5f; }
static void gyro_rad() {
    MPU6050 mpu; ImuDriver driver(mpu); imu_t data{};
    mpu.gyro[0] = 180; mpu.gyro[1] = -90; mpu.gyro[2] = 360;
    driver.getImuDriverData(data);
    CHECK(near(data.angular_velocity.x, 3.14159265f) && near(data.angular_velocity.y, -1.57079633f) && near(data.angular_velocity.z, 6.28318531f));
}
static void acceleration_si() {
    MPU6050 mpu; ImuDriver driver(mpu); imu_t data{};
    mpu.acc[0] = -.5f; mpu.acc[1] = .25f; mpu.acc[2] = 1;
    driver.getImuDriverData(data);
    CHECK(near(data.linear_acceleration.x, -4.903325f) && near(data.linear_acceleration.y, 2.4516625f) && near(data.linear_acceleration.z, 9.80665f));
}
static void orientation_preserved() {
    MPU6050 mpu; ImuDriver driver(mpu); imu_t data{};
    mpu.angle[2] = 90; driver.getImuDriverData(data);
    CHECK(near(data.orientation_euler.z, 1.57079633f));
    CHECK(near(data.orientation.w, .70710678f) && near(data.orientation.z, .70710678f));
    CHECK(near(driver.getYaw(), 90)); // Legacy helper still returns library degrees.
}
static void zero_values() {
    MPU6050 mpu; ImuDriver driver(mpu); imu_t data{}; driver.getImuDriverData(data);
    CHECK(data.angular_velocity.x == 0 && data.linear_acceleration.z == 0 && near(data.orientation.w, 1));
}
int main() {
    struct Case { const char *name; void (*run)(); };
    const Case cases[] = {{"gyro_rad", gyro_rad}, {"acceleration_si", acceleration_si}, {"orientation_preserved", orientation_preserved}, {"zero_values", zero_values}};
    unsigned failed = 0;
    for (const auto &test : cases) {
        try { test.run(); std::cout << "PASS " << test.name << '\n'; }
        catch (const std::exception &e) { ++failed; std::cout << "FAIL " << test.name << ": " << e.what() << '\n'; }
    }
    return failed ? 1 : 0;
}
