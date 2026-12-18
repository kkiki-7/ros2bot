// /odom、/imu 协方差：直接编译 src/fishbot.cpp 里的 apply_static_covariances / set_odom_twist_covariance。
// 假消息结构只保留协方差数组，索引与 nav_msgs/Odometry、sensor_msgs/Imu 相同（6x6 行主序、3x3 行主序）。
#include <cmath>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>
#include "ImuMath.h"

struct CovBlock { double covariance[36]; };
static struct { CovBlock pose; CovBlock twist; } odom_msg;
static struct { double orientation_covariance[9], angular_velocity_covariance[9], linear_acceleration_covariance[9]; } imu_msg;
#ifndef FISHBOT_NATIVE_TEST
#define FISHBOT_NATIVE_TEST 1
#endif
#define FISHBOT_NATIVE_COVARIANCE_ONLY 1
#include "../../src/sensor_snapshot.cpp"
#undef FISHBOT_NATIVE_COVARIANCE_ONLY

#define CHECK(c) do { if (!(c)) throw std::runtime_error(std::string(#c) + " @line " + std::to_string(__LINE__)); } while (0)
static bool eq(double a, double b) { return std::fabs(a - b) < 1e-12; }
static int idx(int row, int col) { return row * 6 + col; }

static void pose_diagonal()
{
    for (double &v : odom_msg.pose.covariance) v = 123;
    apply_static_covariances();
    CHECK(eq(odom_msg.pose.covariance[idx(0, 0)], 0.05 * 0.05));  // x
    CHECK(eq(odom_msg.pose.covariance[idx(1, 1)], 0.05 * 0.05));  // y
    CHECK(odom_msg.pose.covariance[idx(2, 2)] == 1e6);            // z
    CHECK(odom_msg.pose.covariance[idx(3, 3)] == 1e6);            // roll
    CHECK(odom_msg.pose.covariance[idx(4, 4)] == 1e6);            // pitch
    CHECK(eq(odom_msg.pose.covariance[idx(5, 5)], 0.2 * 0.2));    // yaw
    for (int r = 0; r < 6; ++r)
        for (int c = 0; c < 6; ++c)
            if (r != c) CHECK(odom_msg.pose.covariance[idx(r, c)] == 0.0); // 非对角线清零(含之前的脏值)
}
static void twist_diagonal_and_still_switch()
{
    apply_static_covariances();
    CHECK(eq(odom_msg.twist.covariance[idx(0, 0)], 0.02 * 0.02)); // vx
    CHECK(eq(odom_msg.twist.covariance[idx(1, 1)], 0.01 * 0.01)); // vy
    CHECK(odom_msg.twist.covariance[idx(2, 2)] == 1e6);           // vz
    CHECK(odom_msg.twist.covariance[idx(3, 3)] == 1e6);           // wx
    CHECK(odom_msg.twist.covariance[idx(4, 4)] == 1e6);           // wy
    CHECK(eq(odom_msg.twist.covariance[idx(5, 5)], 0.3 * 0.3));   // wz
    set_odom_twist_covariance(true); // 静止
    CHECK(odom_msg.twist.covariance[idx(0, 0)] == 1e-6 && odom_msg.twist.covariance[idx(1, 1)] == 1e-6 &&
          odom_msg.twist.covariance[idx(5, 5)] == 1e-6);
    CHECK(odom_msg.twist.covariance[idx(2, 2)] == 1e6 && odom_msg.twist.covariance[idx(3, 3)] == 1e6 &&
          odom_msg.twist.covariance[idx(4, 4)] == 1e6); // 不可观测量不被误收紧
    set_odom_twist_covariance(false); // 回到运动
    CHECK(eq(odom_msg.twist.covariance[idx(0, 0)], 0.02 * 0.02) && eq(odom_msg.twist.covariance[idx(1, 1)], 0.01 * 0.01) &&
          eq(odom_msg.twist.covariance[idx(5, 5)], 0.3 * 0.3));
    CHECK(odom_msg.twist.covariance[idx(0, 1)] == 0.0);
}
static void still_follows_wheels_and_outputs()
{
    float w[4] = {0, 0, 0, 0};
    set_odom_twist_covariance(imu_math::wheels_still(w, true));
    CHECK(odom_msg.twist.covariance[0] == 1e-6);
    set_odom_twist_covariance(imu_math::wheels_still(w, false)); // 输出非零
    CHECK(eq(odom_msg.twist.covariance[0], 4e-4));
    w[2] = 5.0f; // 一个轮子在转
    set_odom_twist_covariance(imu_math::wheels_still(w, true));
    CHECK(eq(odom_msg.twist.covariance[35], 0.09));
}
static void imu_covariances()
{
    apply_static_covariances();
    CHECK(imu_msg.orientation_covariance[0] == -1.0);
    for (int i = 1; i < 9; ++i) CHECK(imu_msg.orientation_covariance[i] == 0.0);
    for (int i = 0; i < 9; ++i)
    {
        const bool diag = (i % 4 == 0);
        CHECK(eq(imu_msg.angular_velocity_covariance[i], diag ? 0.02 * 0.02 : 0.0));
        CHECK(eq(imu_msg.linear_acceleration_covariance[i], diag ? 0.1 * 0.1 : 0.0));
    }
}
int main()
{
    struct Case { const char *name; void (*run)(); };
    const Case cases[] = {{"pose_diagonal", pose_diagonal}, {"twist_diagonal_and_still_switch", twist_diagonal_and_still_switch},
                          {"still_follows_wheels_and_outputs", still_follows_wheels_and_outputs}, {"imu_covariances", imu_covariances}};
    unsigned failed = 0;
    for (const auto &c : cases)
    {
        try { c.run(); std::cout << "PASS " << c.name << '\n'; }
        catch (const std::exception &e) { ++failed; std::cout << "FAIL " << c.name << ": " << e.what() << '\n'; }
    }
    return failed ? 1 : 0;
}
