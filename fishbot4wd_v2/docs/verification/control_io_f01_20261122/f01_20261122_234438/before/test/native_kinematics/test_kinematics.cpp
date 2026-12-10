// Native arithmetic regression only. Does not emulate ESP32 scheduling/PCNT.
#include "Kinematics.h"
#include <cstdio>
#include <cstdlib>
TestSerial Serial;

static void close(float actual, float expected, const char *label) {
    if (std::abs(actual-expected) > 1e-5f) {
        std::fprintf(stderr, "%s: got %.9g expected %.9g\n", label, actual, expected);
        std::exit(1);
    }
}
static Kinematics make() {
    Kinematics value{};
    for (int i=0; i<4; ++i) value.set_motor_param(i, 103130);
    value.set_kinematic_param(170.f);
    value.set_kinematic_calib(1.f, 1.f, 1.f, 1.f);
    return value;
}
int main() {
    auto fraction = make();
    fraction.update_motor_ticks(15000, 2, 2, 2, 2);
    for (int i=0; i<4; ++i) close(fraction.motor_speed(i), 2.f*103130.f/15000.f, "fractional wheel speed");
    close(fraction.odom().x, .00020626f, "distance after fractional interval");

    auto sub_ms = make();
    sub_ms.update_motor_ticks(500, 1, 1, 1, 1);
    close(sub_ms.odom().x, .00010313f, "sub-millisecond odom integration");

    auto reverse = make();
    reverse.update_motor_ticks(15000, -2, -2, -2, -2);
    close(reverse.motor_speed(0), -2.f*103130.f/15000.f, "signed pulse delta");

    auto zero = make();
    zero.update_motor_ticks(10000, 1, 1, 1, 1);
    const float before = zero.motor_speed(0);
    zero.update_motor_ticks(10000, 2, 2, 2, 2);
    close(zero.motor_speed(0), before, "zero dt preserves previous sample");
    zero.update_motor_ticks(20000, 3, 3, 3, 3);
    close(zero.motor_speed(0), 20.626f, "zero dt does not consume pulse delta");

    auto wrap = make();
    wrap.update_motor_ticks(4294960000ULL, 0, 0, 0, 0);
    wrap.update_motor_ticks(2704, 1, 1, 1, 1);
    close(wrap.motor_speed(0), 10.313f, "32-bit micros wrap");

    auto independent = make();
    independent.update_motor_ticks(10000, 1, 2, 3, 4);
    for (int i=0; i<4; ++i) close(independent.motor_speed(i), (i+1)*10.313f, "four independent wheel values");
    std::puts("PASS: 6 native kinematics arithmetic cases (not a firmware/vehicle acceptance)");
}
