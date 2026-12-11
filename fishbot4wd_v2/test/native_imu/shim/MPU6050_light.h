#pragma once
#include "Wire.h"
#define RAD_2_DEG 57.29578
// 与真实 fishros/MPU6050_light(d3e10a25) 一致的宏，确保主机测试能发现同名冲突（2026-12-10 首编踩坑）
#define CHIP_MPU6050 0x01
#define CHIP_LSM6DS3 0x02
// 假 MPU6050_light：只提供 ImuDriver 用到的接口。
class MPU6050
{
public:
    float gyro[3] = {}, acc[3] = {}, angle[3] = {};
    int begin_calls = 0, calc_calls = 0, update_calls = 0;
    byte begin(int = 1, int = 0) { ++begin_calls; return 0; }
    void calcOffsets() { ++calc_calls; }
    void update() { ++update_calls; }
    float getGyroX() { return gyro[0]; } float getGyroY() { return gyro[1]; } float getGyroZ() { return gyro[2]; }
    float getAccX() { return acc[0]; } float getAccY() { return acc[1]; } float getAccZ() { return acc[2]; }
    float getAngleX() { return angle[0]; } float getAngleY() { return angle[1]; } float getAngleZ() { return angle[2]; }
};
