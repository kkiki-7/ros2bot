#include "control_faults.h"

int main() {
    fishbot_safety::FaultManager manager;
    fishbot_safety::RearmEvidence evidence;
    evidence.generation = manager.status().generation;
    evidence.request_id = 1;
    evidence.issued_ms = 1;
    evidence.cause_cleared = true;
    evidence.encoders_valid = true;
    evidence.encoders_coherent = true;
    evidence.encoders_trusted = true;
    evidence.timing_approved = true;
    evidence.driver_initialized = true;
    evidence.zero_writes_succeeded = true;
    evidence.no_old_command = true;
    evidence.command_epoch_invalidated = true;
    evidence.pid_reset = true;
    evidence.no_pending_faults = true;
    evidence.control_snapshot_complete = true;
    evidence.no_active_motion_task = true;
    evidence.control_baseline_rebuilt = true;
    fishbot_safety::RearmPolicy policy;
    policy.approved = true;
    policy.max_request_age_ms = 10;

    if (manager.begin_rearm(evidence, 1, policy)) return 1;
    if (!manager.locked() || manager.permits_output()) return 2;
    return 0;
}
