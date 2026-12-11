#!/usr/bin/env python3
"""F01 production handoffs/control under mock stalls; never opens hardware/ROS."""
import argparse
import datetime
import hashlib
import json
from pathlib import Path
import re
import subprocess
import tempfile
from verify_config_service import function_source


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path)
    parser.add_argument('--audit-only', action='store_true')
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    source = args.source or root / 'src/fishbot.cpp'
    text = source.read_text(encoding='utf-8')
    control = function_source(source, 'static void run_control_cycle(') + function_source(source, 'void loop_fishbot_control()')
    snapshot = function_source(source, 'static void update_sensor_snapshot(')
    stop = function_source(source, 'static void invalidate_motion_command()')
    pid = function_source(source, 'static void apply_pending_pid_configuration()')
    wifi = function_source(source, 'void WiFiEventCB(')
    wifi = re.sub(r'//[^\n]*|/\*.*?\*/', '', wifi, flags=re.S)
    checks = {
        'no_slow_io_in_control': not any(s in control + snapshot for s in (
            'display.', 'imu.', 'button.', 'analogRead', 'rmw_', 'Serial.', 'config.', 'String', 'new ', 'malloc', 'delay(')),
        'no_unbounded_control_lock': 'portENTER_CRITICAL(' not in control + snapshot + stop + pid,
        'bounded_uart_batch': 'bytes < 128 && Serial.available()' in text,
        'wifi_display_single_owner': 'display.' not in wifi and 'String(' not in wifi,
        'synchronous_validated_pwm': control.index('isfinite(out_motor_speed') < control.index('motor.updateMotorSpeed(index, out_motor_speed'),  # 只约束“计算出的输出”的写入；写零(停车/空闲重申)本就无需先验证
        # The existing config "system=restart" creates one deferred restart task.
        'no_new_task_or_queue': 'xQueueCreate' not in text and text.count('xTaskCreate(') == 1,
    }
    args.output_dir.mkdir(parents=True, exist_ok=False)
    report = {'started': datetime.datetime.now().astimezone().isoformat(), 'static_checks': checks,
              'scope': 'Actual functions + std::mutex/host threads. No FreeRTOS/driver WCET proof.',
              'source_sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
              'queue_creation_full_output_backlog': 'N/A: no queue or output task; fixed latest-value mailbox and direct PWM',
              'wire_order': 'Twist has no source sequence/stamp; only local receipt order is known. Network replay/order cannot be proven.',
              'board_timing': None, 'hardware_status': 'BLOCKED_HARDWARE', 'returncode': 0}
    if not all(checks.values()):
        report['returncode'] = 1
    elif not args.audit_only:
        with tempfile.TemporaryDirectory(prefix='fishbot_f01_') as tmp:
            scratch = Path(tmp)
            start = text.index('static constexpr uint32_t CMD_VEL_TIMEOUT_MS')
            (scratch / 'fault.inc').write_text(text.split('// FAULT_MANAGEMENT_BEGIN', 1)[1].split('// FAULT_MANAGEMENT_END', 1)[0])
            (scratch / 'command.inc').write_text(text[start:text.index('// 初始化失败', start)])
            (scratch / 'handoff.inc').write_text(text.split('// PID_CONFIGURATION_HANDOFF_BEGIN', 1)[1].split('// PID_CONFIGURATION_HANDOFF_END', 1)[0])
            (scratch / 'control.inc').write_text('\n'.join(function_source(source, s) for s in (
                'void stop_fishbot_motion()', 'static void run_control_cycle(', 'void loop_fishbot_control()', 'void callback_twist_subscription_(const void *msgin)')))
            command = ['g++', '-std=c++11', '-DFISHBOT_NATIVE_TEST=1', '-DFISHBOT_TEST_REARM_SEAM=1',
                       '-Wall', '-Wextra', '-Werror', '-Wno-unused-variable',
                       '-g', '-fsanitize=address,undefined,float-cast-overflow', '-fno-omit-frame-pointer',
                       '-pthread', '-I', str(scratch), '-I', str(root / 'include'), str(root / 'test/native_control_io/test_io.cpp'), '-o', str(scratch / 'io')]
            build = subprocess.run(command, capture_output=True, text=True, timeout=60)
            (args.output_dir / 'build.log').write_text(build.stdout + build.stderr)
            report.update(compile_command=command, returncode=build.returncode)
            if build.returncode == 0:
                run = subprocess.run([str(scratch / 'io')], capture_output=True, text=True, timeout=30)
                (args.output_dir / 'tests.log').write_text(run.stdout + run.stderr)
                report.update(returncode=run.returncode, passed_groups=run.stdout.count('PASS '), failed_groups=run.stdout.count('FAIL '))
    report.update(ended=datetime.datetime.now().astimezone().isoformat(), status='PASS' if report['returncode'] == 0 else 'FAIL')
    (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))
    return report['returncode']


if __name__ == '__main__':
    raise SystemExit(main())
