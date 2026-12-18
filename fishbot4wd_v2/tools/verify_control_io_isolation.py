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
    parser.add_argument('--src-dir', type=Path, help='Optional firmware src/ directory for red proof')
    parser.add_argument('--source', type=Path, help='Deprecated: use --src-dir instead')
    parser.add_argument('--audit-only', action='store_true')
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    if args.source is not None:
        parser.error('--source is no longer supported after the firmware split; use --src-dir <dir> instead')
    root = Path(__file__).resolve().parents[1]
    src_dir = args.src_dir.resolve() if args.src_dir else root / 'src'
    control_src = src_dir / 'control_loop.cpp'
    snapshot_src = src_dir / 'sensor_snapshot.cpp'
    pid_src = src_dir / 'pid_handoff.cpp'
    slow_io_src = src_dir / 'slow_io.cpp'
    transport_src = src_dir / 'transport_uros.cpp'
    fault_src = src_dir / 'fault_manager.cpp'
    fishbot_src = src_dir / 'fishbot.cpp'
    all_sources = (fishbot_src, fault_src, snapshot_src, pid_src, control_src, transport_src, slow_io_src)
    missing = [str(p) for p in all_sources if not p.is_file()]
    if missing:
        args.output_dir.mkdir(parents=True, exist_ok=False)
        now = datetime.datetime.now().astimezone().isoformat()
        report = {'started': now, 'ended': now, 'error': 'missing required firmware sources: ' + ', '.join(missing),
                  'returncode': 1, 'status': 'FAIL'}
        (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
        print(json.dumps(report, indent=2))
        return 1
    all_text = '\n'.join(p.read_text(encoding='utf-8') for p in all_sources)
    control = function_source(control_src, 'static void run_control_cycle(') + function_source(control_src, 'void loop_fishbot_control()')
    snapshot = function_source(snapshot_src, 'void update_sensor_snapshot(')
    stop = function_source(control_src, 'void invalidate_motion_command()')
    pid = function_source(pid_src, 'void apply_pending_pid_configuration()')
    wifi = function_source(slow_io_src, 'void WiFiEventCB(')
    wifi = re.sub(r'//[^\n]*|/\*.*?\*/', '', wifi, flags=re.S)
    checks = {
        'no_slow_io_in_control': not any(s in control + snapshot for s in (
            'display.', 'imu.', 'button.', 'analogRead', 'rmw_', 'Serial.', 'config.', 'String', 'new ', 'malloc', 'delay(')),
        'no_unbounded_control_lock': 'portENTER_CRITICAL(' not in control + snapshot + stop + pid,
        'bounded_uart_batch': 'bytes < 128 && Serial.available()' in transport_src.read_text(encoding='utf-8'),
        'wifi_display_single_owner': 'display.' not in wifi and 'String(' not in wifi,
        'synchronous_validated_pwm': control.index('isfinite(out_motor_speed') < control.index('motor.updateMotorSpeed(index, out_motor_speed'),  # 只约束“计算出的输出”的写入；写零(停车/空闲重申)本就无需先验证
        # The existing config "system=restart" creates one deferred restart task.
        'no_new_task_or_queue': 'xQueueCreate' not in all_text and all_text.count('xTaskCreate(') == 1,
    }
    args.output_dir.mkdir(parents=True, exist_ok=False)
    report = {'started': datetime.datetime.now().astimezone().isoformat(), 'static_checks': checks,
              'scope': 'Actual functions + std::mutex/host threads. No FreeRTOS/driver WCET proof.',
              'sources': {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in all_sources},
              'queue_creation_full_output_backlog': 'N/A: no queue or output task; fixed latest-value mailbox and direct PWM',
              'wire_order': 'Twist has no source sequence/stamp; only local receipt order is known. Network replay/order cannot be proven.',
              'board_timing': None, 'hardware_status': 'BLOCKED_HARDWARE', 'returncode': 0}
    if not all(checks.values()):
        report['returncode'] = 1
    elif not args.audit_only:
        with tempfile.TemporaryDirectory(prefix='fishbot_f01_') as tmp:
            scratch = Path(tmp)
            command = ['g++', '-std=c++11', '-DFISHBOT_NATIVE_TEST=1', '-DFISHBOT_TEST_REARM_SEAM=1',
                       '-Wall', '-Wextra', '-Werror', '-Wno-unused-variable',
                       '-g', '-fsanitize=address,undefined,float-cast-overflow', '-fno-omit-frame-pointer',
                       '-pthread', '-I', str(root / 'include'), str(root / 'test/native_control_io/test_io.cpp'), '-o', str(scratch / 'io')]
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
