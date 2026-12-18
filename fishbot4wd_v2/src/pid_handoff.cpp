#ifndef FISHBOT_NATIVE_TEST
#include "fishbot_internal.h"
#include <cmath>
#endif

// PID_CONFIGURATION_HANDOFF_BEGIN
// Only the control task may mutate live PID controllers after setup. Transport
// reads NVS outside the lock, then publishes one complete, latest-wins snapshot.
static portMUX_TYPE pid_configuration_mux = portMUX_INITIALIZER_UNLOCKED;
static struct PendingPidConfiguration {
    float kp, ki, kd, out_limit;
    bool pending;
} pending_pid_configuration{};

void stage_pid_configuration()
{
    const PendingPidConfiguration next = {
        config.kinematics_pid_kp(), config.kinematics_pid_ki(),
        config.kinematics_pid_kd(), config.kinematics_pid_out_limit(), true};
    portENTER_CRITICAL(&pid_configuration_mux);
    pending_pid_configuration = next;
    portEXIT_CRITICAL(&pid_configuration_mux);
}

void apply_pending_pid_configuration()
{
    PendingPidConfiguration next;
    if (!portTRY_ENTER_CRITICAL(&pid_configuration_mux, portMUX_TRY_LOCK))
        return; // Keep the last applied configuration; retry next cycle.
    next = pending_pid_configuration;
    pending_pid_configuration.pending = false;
    portEXIT_CRITICAL(&pid_configuration_mux);
    if (!next.pending)
        return;
    if (!std::isfinite(next.kp) || !std::isfinite(next.ki) || !std::isfinite(next.kd) ||
        !std::isfinite(next.out_limit) || next.out_limit <= 0.0f || next.out_limit > 100.0f)
        return; // Defensive handoff validation; retain the last valid PID set.
    // Apply all four before this cycle computes any wheel output. No NVS, I/O
    // or live PID computation runs in the cross-core critical section.
    for (size_t i = 0; i < 4; ++i)
    {
        pid_controller[i].update_pid(next.kp, next.ki, next.kd);
        pid_controller[i].out_limit(-next.out_limit, next.out_limit);
        live_pid_out_limit = next.out_limit;
    }
}
// PID_CONFIGURATION_HANDOFF_END
