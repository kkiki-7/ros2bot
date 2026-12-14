// 主机原生测试：静摩擦前馈纯函数（include/turn_feedforward.h）。
// 编译：g++ -std=c++17 -Iinclude test/native_turn_ff/test_turn_ff.cpp -o test_turn_ff && ./test_turn_ff
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include "turn_feedforward.h"

#define CHECK(x) do { if (!(x)) throw std::runtime_error(std::string(#x) + " @line " + std::to_string(__LINE__)); } while (0)
using namespace fishbot_ff;

int main()
{
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    int n = 0;
    try {
        // 1 目标 42 mm/s、测速 0（PID 输出视为 0）-> 总输出 >= FF_PWM_MIN
        { float out = pid_with_feedforward(0.0f, 42.0f, 100.0f); CHECK(out >= kFfPwmMin); CHECK(std::fabs(out - (kFfPwmMin + kFfGain * 42.0f)) < 1e-4f); ++n; }
        // 2 目标 0 -> 前馈 0，总输出等于 PID 输出
        { CHECK(static_friction_feedforward(0.0f) == 0.0f); CHECK(pid_with_feedforward(0.0f, 0.0f, 100.0f) == 0.0f);
          CHECK(pid_with_feedforward(7.0f, 0.0f, 100.0f) == 7.0f); ++n; }
        // 3 死区：|目标| < 3 mm/s 不加前馈（含 -2.9），边界 3.0 起加
        { CHECK(static_friction_feedforward(2.9f) == 0.0f); CHECK(static_friction_feedforward(-2.9f) == 0.0f);
          CHECK(static_friction_feedforward(3.0f) > 0.0f); ++n; }
        // 4 负目标 -> 负前馈，且与正目标对称
        { CHECK(static_friction_feedforward(-42.0f) < 0.0f);
          CHECK(static_friction_feedforward(-42.0f) == -static_friction_feedforward(42.0f));
          CHECK(pid_with_feedforward(0.0f, -42.0f, 100.0f) <= -kFfPwmMin); ++n; }
        // 5 大目标 -> 前馈不超过 CAP；总输出不超过 out_limit
        { CHECK(static_friction_feedforward(1000.0f) == kFfPwmCap); CHECK(static_friction_feedforward(-1000.0f) == -kFfPwmCap);
          CHECK(pid_with_feedforward(100.0f, 1000.0f, 100.0f) == 100.0f);
          CHECK(pid_with_feedforward(-100.0f, -1000.0f, 100.0f) == -100.0f);
          CHECK(pid_with_feedforward(30.0f, 500.0f, 50.0f) == 50.0f);      // out_limit 小于 100 时按其钳位
          CHECK(pid_with_feedforward(-30.0f, -500.0f, 50.0f) == -50.0f); ++n; }
        // 6 非有限输入不产生前馈
        { CHECK(static_friction_feedforward(nan) == 0.0f); CHECK(static_friction_feedforward(inf) == 0.0f);
          CHECK(static_friction_feedforward(-inf) == 0.0f);
          CHECK(pid_with_feedforward(5.0f, nan, 100.0f) == 5.0f);
          CHECK(!std::isfinite(pid_with_feedforward(nan, 42.0f, 100.0f)));  // PID 非有限透传，交给上层故障锁存
          CHECK(!std::isfinite(pid_with_feedforward(inf, 42.0f, 100.0f))); ++n; }
        // 7 常量护栏：起始值与调参上限范围
        { CHECK(kFfPwmMin >= 0.0f && kFfPwmMin <= 40.0f); CHECK(kFfPwmCap <= 100.0f && kFfPwmCap >= kFfPwmMin); CHECK(kFfGain >= 0.0f); ++n; }
        // 8 单调性：目标增大，前馈不减
        { float prev = 0; for (float t = 3.0f; t < 600.0f; t += 1.0f) { float f = static_friction_feedforward(t); CHECK(f >= prev); prev = f; } ++n; }
    } catch (const std::exception &e) { std::cerr << "FAIL: " << e.what() << "\n"; return 1; }
    std::cout << "native_turn_ff: " << n << " groups passed\n";
    return 0;
}
