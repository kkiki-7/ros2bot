#ifndef FISHBOT_NATIVE_TEST
#include "fishbot_internal.h"
#include "turn_feedforward.h"
#include <cmath>
#endif

#if !defined(FISHBOT_NATIVE_TEST) || !defined(FISHBOT_NATIVE_STOP_ONLY)
// Transport and motor control run on different cores. Keep one coherent
// command snapshot; the motor task independently enforces the timeout even
// when WiFi, executor, or the host stops making progress.
#ifdef FISHBOT_NATIVE_TEST
static constexpr uint32_t CMD_VEL_TIMEOUT_MS = 500;
struct MotionCommand {
    float wheel[4] = {0, 0, 0, 0};
    uint32_t received_ms = 0;
    uint32_t epoch = 0;
    bool valid = false;
};
#endif
static_assert(ATOMIC_INT_LOCK_FREE == 2, "Control invalidation requires lock-free atomics");
std::atomic<uint32_t> motion_command_epoch{0};
portMUX_TYPE motion_command_mux = portMUX_INITIALIZER_UNLOCKED;
MotionCommand motion_command;

void invalidate_motion_command()
{
    // Also usable on the control fault path while the other core holds the
    // mailbox lock. A callback that started before this invalidation stays old.
    motion_command_epoch.fetch_add(1, std::memory_order_acq_rel);
}
#endif

/**
 * @brief 【主控制循环】约 100Hz：读编码器 → 算里程计 → PID → 输出 PWM
 */
void stop_fishbot_motion()
{
    // Called by the control task only, after motor setup has returned success.
    invalidate_motion_command();
    uint8_t failed = 0;
    for (size_t i = 0; i < 4; ++i)
    {
        pid_controller[i].reset();
        pid_controller[i].update_target(0.0f);
        if (!motor.updateMotorSpeed(i, 0)) failed |= uint8_t{1} << i;
    }
    if (failed) record_control_fault(fishbot_safety::Reason::DRIVER_WRITE, failed);
    publish_fault_snapshot(); // A zero write is never described as power isolation.
}

#if !defined(FISHBOT_NATIVE_TEST) || !defined(FISHBOT_NATIVE_STOP_ONLY)
// A complete batch is the seam for offline fault injection; the real entry
// below obtains its batch from the TrustedPcnt backend.
static void run_control_cycle(const fishbot_safety::EncoderBatch &batch)
{
    using fishbot_safety::Phase;
    using fishbot_safety::Reason;
    process_control_safety_events();
    apply_pending_pid_configuration();
    static float out_motor_speed[4];
    static uint8_t index = 0;
    // 上一次写出的输出可能非零（进入写输出循环时置位；经 stop_fishbot_motion 确认归零后清除）。初值保守为 true。
    static bool outputs_possibly_nonzero = true;
    // 实测 dt/skew 统计（只读诊断，不参与判定；判定在 validate_batch）。
    timing_stats.add(batch.started_us, batch.finished_us, encoder_timing_policy);
    publish_timing_snapshot();
    // 零输出下的测量快照：本拍批次已通过全部校验且四轮写零成功时，/odom 照常交给通信核。
    // 已锁存（FAULT_LATCHED/REARM_*）时不发布：锁存原因可能正是计数器/里程计不可信，宁可无数据也不发错数据。
    auto publish_stationary = [&]() { if (!control_faults.latched()) update_sensor_snapshot(true); };
    // 空闲（无有效命令且输出已确认归零）时只重申四轮写零并复位 PID，不作废 epoch：
    // epoch 每拍自增会让通信核在取样 IMU 的间隙里反复使 /odom 快照二次校验失败，白白丢帧。
    // 写零失败仍按 DRIVER_WRITE 锁存并走完整停车。
    auto reassert_zero = [&]()
    {
        uint8_t failed = 0;
        for (size_t i = 0; i < 4; ++i)
        {
            pid_controller[i].reset();
            pid_controller[i].update_target(0.0f);
            if (!motor.updateMotorSpeed(i, 0)) failed |= uint8_t{1} << i;
        }
        if (failed)
        {
            record_control_fault(Reason::DRIVER_WRITE, failed);
            stop_fishbot_motion();
        }
    };
    const auto validation = fishbot_safety::validate_batch(batch, last_encoder_sample_us,
        have_encoder_baseline, micros(), encoder_timing_policy);
    if (!validation.valid())
    {
        for (size_t i = 0; i < fishbot_safety::reason_count; ++i)
            if (validation.reasons & (uint32_t{1} << i))
                record_control_fault(static_cast<Reason>(i), validation.wheel_masks[i]);
        have_encoder_baseline = false;
        boot_valid_cycles = 0;
        stop_fishbot_motion();
        return; // No partial group may reach Kinematics or any PID.
    }
    if (!have_encoder_baseline)
    {
        const int32_t ticks[4] = {batch.wheel[0].ticks, batch.wheel[1].ticks, batch.wheel[2].ticks, batch.wheel[3].ticks};
        kinematics.rebase_motor_ticks(batch.finished_us, ticks);
        last_encoder_sample_us = batch.finished_us; have_encoder_baseline = true;
        stop_fishbot_motion(); return; // Establish a baseline, never treat missing speed as zero speed.
    }
    last_encoder_sample_us = batch.finished_us;
    kinematics.update_motor_ticks(batch.finished_us, batch.wheel[0].ticks, batch.wheel[1].ticks,
                                  batch.wheel[2].ticks, batch.wheel[3].ticks);
    const odom_t &computed_odom = kinematics.odom();
    const float odom_values[] = {computed_odom.x, computed_odom.y, computed_odom.yaw,
        computed_odom.linear_x_speed, computed_odom.linear_y_speed, computed_odom.angular_speed,
        computed_odom.quaternion.w, computed_odom.quaternion.x, computed_odom.quaternion.y, computed_odom.quaternion.z};
    for (float value : odom_values)
        if (!std::isfinite(value))
        {
            record_control_fault(Reason::NONFINITE_ODOM, 0x0f);
            stop_fishbot_motion(); return;
        }
    for (size_t i = 0; i < 4; ++i)
        if (!std::isfinite(kinematics.motor_speed(i)))
        {
            record_control_fault(Reason::NONFINITE_WHEEL, uint8_t{1} << i);
            stop_fishbot_motion(); return;
        }
    if (control_faults.status().phase == Phase::BOOT_LOCKED)
    {
        // 开机放行（BOOT_LOCKED -> READY）：连续 kBootReleaseValidCycles 个完整有效批次，
        // 且开机后从未发生过严重故障（否则 phase 已是 FAULT_LATCHED，本分支不会进入）。
        if (boot_valid_cycles != UINT32_MAX) ++boot_valid_cycles;
        invalidate_motion_command(); // 放行后必须收到新的有效速度命令，不继承任何旧命令
        fishbot_safety::BootEvidence evidence;
        evidence.consecutive_valid_cycles = boot_valid_cycles;
        evidence.encoders_trusted = true;  // validate_batch 已逐轮检查 present/coherent/trusted/limit/error
        evidence.timing_approved = encoder_timing_policy.approved;
        evidence.baseline_established = have_encoder_baseline;
        evidence.odom_finite = true;       // 上面已逐项检查里程计与四轮速度有限
        evidence.zero_writes_succeeded = control_faults.status().counts[static_cast<size_t>(Reason::DRIVER_WRITE)] == 0;
        evidence.command_invalidated = true;
        evidence.no_pending_faults = pending_control_faults.load(std::memory_order_acquire) == 0;
        if (control_faults.boot_release(evidence, boot_policy)) publish_fault_snapshot();
    }
    if (control_faults.locked())
    {
        stop_fishbot_motion();
        publish_stationary();
        return;
    }
    control_faults.healthy_cycle();
    publish_fault_snapshot();
    MotionCommand command;
    if (!portTRY_ENTER_CRITICAL(&motion_command_mux, portMUX_TRY_LOCK))
    {
        record_control_fault(Reason::COMMAND_BUSY, 0x0f);
        stop_fishbot_motion();
        return;
    }
    command = motion_command;
    portEXIT_CRITICAL(&motion_command_mux);
    const bool command_fresh = command.valid && command.epoch == motion_command_epoch.load(std::memory_order_acquire) &&
        static_cast<uint32_t>(millis() - command.received_ms) <= CMD_VEL_TIMEOUT_MS;
    if (!command_fresh)
    {
        record_control_fault(Reason::COMMAND_STALE, 0x0f);
        if (outputs_possibly_nonzero)
        {
            stop_fishbot_motion(); // 刚从有输出状态退下来：完整停车（作废 epoch、复位 PID、写零）
            outputs_possibly_nonzero = false;
        }
        else
            reassert_zero();
        publish_stationary(); // 无命令的静止状态也要有 /odom（SLAM/EKF 需要）
        return;
    }
    for (int i = 0; i < 4; ++i)
    {
        const float target = command_fresh ? command.wheel[i] : 0.0f;
        if (!std::isfinite(target))
        {
            record_control_fault(Reason::NONFINITE_TARGET, uint8_t{1} << i);
            stop_fishbot_motion();
            return;
        }
        if (target == 0.0f && pid_controller[i].target_ != 0.0f)
            pid_controller[i].reset();
        pid_controller[i].update_target(target);
    }
    for (index = 0; index < 4; index++)
    {
        // 目标速度为0时停止控制，解决 #https://fishros.org.cn/forum/topic/1372 问题
        if (pid_controller[index].target_ == 0)
        {
            out_motor_speed[index] = 0;  // 目标为0时直接停，避免 PID 积分残留导致轮子蠕动
        }
        else
        {
            const float measured = kinematics.motor_speed(index);
            if (!std::isfinite(measured))
            {
                record_control_fault(Reason::NONFINITE_WHEEL, uint8_t{1} << index);
                stop_fishbot_motion();
                return;
            }
            // 使用 pid_controller 控制器对电机速度进行 PID 控制
            // 静摩擦前馈：PID + sign(目标)*min(FF_MIN+GAIN*|目标|, CAP)；之后仍走下面的有限性检查与 ±100 钳位
            out_motor_speed[index] = fishbot_ff::pid_with_feedforward(
                pid_controller[index].update(measured), pid_controller[index].target_, live_pid_out_limit);
        }
        if (!std::isfinite(out_motor_speed[index]))
        {
            record_control_fault(Reason::NONFINITE_OUTPUT, uint8_t{1} << index);
            stop_fishbot_motion();
            return;
        }
        // MCPWM duty is a percentage, independent of the configured PID limit.
        if (out_motor_speed[index] > 100.0f) out_motor_speed[index] = 100.0f;
        if (out_motor_speed[index] < -100.0f) out_motor_speed[index] = -100.0f;
    }
    // Validate all four before writing any nonzero output for this cycle.
    if (!control_faults.permits_output() || pending_control_faults.load(std::memory_order_acquire) != 0 ||
        command.epoch != motion_command_epoch.load(std::memory_order_acquire))
    {
        stop_fishbot_motion();
        return;
    }
    outputs_possibly_nonzero = true;
    for (index = 0; index < 4; ++index)
    {
        if (!motor.updateMotorSpeed(index, out_motor_speed[index]))
        {
            record_control_fault(Reason::DRIVER_WRITE, uint8_t{1} << index);
            stop_fishbot_motion(); return; // Best effort zero EVERY wheel, including failed one.
        }
    }
    update_sensor_snapshot(out_motor_speed[0] == 0 && out_motor_speed[1] == 0 &&
                           out_motor_speed[2] == 0 && out_motor_speed[3] == 0);
}

void loop_fishbot_control()
{
    fishbot_safety::EncoderBatch batch{};
    batch.started_us = micros();
    for (size_t i = 0; i < 4; ++i) batch.wheel[i] = encoders[i].read();
    batch.finished_us = micros();
    run_control_cycle(batch);
}
#endif
