#include <cassert>
#include "PidController.h"

int main()
{
    PidController pid;
    pid.reset();
    pid.update_pid(.8f, .05f, 0);
    pid.out_limit(-100, 100);
    pid.update_target(50);
    assert(pid.update(0) > 0);
    pid.reset();
    assert(pid.target_ == 0 && pid.error_sum_ == 0);
    assert(pid.kp_ == .8f && pid.ki_ == .05f);
    assert(pid.out_mix_ == -100 && pid.out_max_ == 100);
    pid.update_target(50);
    assert(pid.update(0) > 0);
    pid.reset();
    pid.update_target(-50);
    assert(pid.update(0) < 0);
}
