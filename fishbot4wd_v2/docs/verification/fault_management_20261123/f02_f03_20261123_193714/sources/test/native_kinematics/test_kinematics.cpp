// Native arithmetic regression only. Does not emulate ESP32 scheduling/PCNT.
#include "Kinematics.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
TestSerial Serial;

static bool finite_close(float actual, float expected) {
    return std::isfinite(actual) && std::isfinite(expected) && std::abs(actual-expected) <= 1e-5f;
}
static void close(float actual, float expected, const char *label) {
    if (!finite_close(actual, expected)) {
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
static void boundary_cases() {
    if (finite_close(std::numeric_limits<float>::quiet_NaN(), 0) ||
        finite_close(0, std::numeric_limits<float>::infinity())) std::exit(1);
    std::puts("PASS comparator_rejects_nonfinite");

    auto forward_wrap = make();
    forward_wrap.update_motor_ticks(10000, INT32_MAX, INT32_MAX, INT32_MAX, INT32_MAX);
    forward_wrap.update_motor_ticks(20000, INT32_MIN, INT32_MIN, INT32_MIN, INT32_MIN);
    for (int i = 0; i < 4; ++i) close(forward_wrap.motor_speed(i), 10.313f, "positive signed-count wrap");
    std::puts("PASS positive_encoder_wrap");

    auto reverse_wrap = make();
    reverse_wrap.update_motor_ticks(10000, INT32_MIN, INT32_MIN, INT32_MIN, INT32_MIN);
    reverse_wrap.update_motor_ticks(20000, INT32_MAX, INT32_MAX, INT32_MAX, INT32_MAX);
    for (int i = 0; i < 4; ++i) close(reverse_wrap.motor_speed(i), -10.313f, "negative signed-count wrap");
    std::puts("PASS negative_encoder_wrap");

    auto delayed = make();
    delayed.update_motor_ticks(1000000, 1, 1, 1, 1);
    close(delayed.motor_speed(0), .10313f, "longer interval arithmetic");
    close(delayed.odom().x, .00010313f, "longer interval distance");
    std::puts("PASS delayed_interval_arithmetic_only");
}
int main(int argc, char **argv) {
    if (argc > 1 && std::strcmp(argv[1], "--boundaries-only") == 0) { boundary_cases(); return 0; }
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
    const char *legacy_cases[] = {"fraction", "sub_ms", "reverse", "zero_dt", "micros_wrap", "four_wheels"};
    for (const char *name : legacy_cases)
        std::printf("PASS legacy_%s\n", name);
    boundary_cases();
}
