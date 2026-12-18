#!/usr/bin/env python3
"""Compile production fault/control/IDF adapters + real PID/kinematics under fake peripherals."""
import argparse
import datetime
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--no-sanitize', action='store_true', help='工具链缺 libasan/libubsan（如 CLion mingw）时使用')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    args.output_dir.mkdir(parents=True, exist_ok=False)
    paths = [root / 'src/fault_manager.cpp', root / 'src/pid_handoff.cpp',
             root / 'src/control_loop.cpp', root / 'src/transport_uros.cpp',
             root / 'src/checked_control_io.cpp', root / 'include/checked_control_io.h',
             root / 'include/control_faults.h', root / 'lib/Kinematics/Kinematics.cpp',
             root / 'lib/Kinematics/Kinematics.h', root / 'lib/PidController/PidController.cpp',
             root / 'test/native_faults/test_faults.cpp',
             root / 'test/native_faults/test_rearm_production_lock.cpp']
    paths += list((root / 'test/native_faults/stubs').rglob('*.h'))
    report = {'started': datetime.datetime.now().astimezone().isoformat(),
              'scope': 'Real production control/functions/headers, checked IDF adapter, PID and Kinematics; fake IDF/clock/RTOS. Synthetic trust/timing/rearm evidence is test-only.',
              'hardware_status': 'BLOCKED_HARDWARE', 'real_authorization_interface': False,
              'sources': {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}}
    with tempfile.TemporaryDirectory(prefix='fishbot_faults_') as tmp:
        scratch = Path(tmp)
        binary = str(scratch / 'faults')
        command = ['g++', '-std=c++11', '-DFISHBOT_NATIVE_TEST=1', '-DFISHBOT_TEST_REARM_SEAM=1', '-Wall', '-Wextra', '-Werror', '-g'] + ([] if args.no_sanitize else ['-fsanitize=address,undefined,float-cast-overflow']) + [
                   '-fno-omit-frame-pointer', '-pthread', '-I', str(root / 'test/native_faults/stubs'),
                   '-I', str(root / 'include'), '-I', str(root / 'lib/Kinematics'), '-I', str(root / 'lib/PidController'),
                   str(root / 'src/checked_control_io.cpp'), str(root / 'lib/Kinematics/Kinematics.cpp'),
                   str(root / 'lib/PidController/PidController.cpp'), str(root / 'test/native_faults/test_faults.cpp'), '-o', binary]
        build = subprocess.run(command, capture_output=True, text=True, timeout=60)
        (args.output_dir / 'compile.log').write_text(build.stdout + build.stderr)
        report.update(compile_command=command, returncode=build.returncode)
        if build.returncode == 0:
            run = subprocess.run([binary], capture_output=True, text=True, timeout=40)
            (args.output_dir / 'tests.log').write_text(run.stdout + run.stderr)
            report.update(returncode=run.returncode, passed_groups=run.stdout.count('PASS '), failed_groups=run.stdout.count('FAIL '))
            production_binary = str(scratch / 'production_rearm_lock')
            production_command = ['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-I', str(root / 'include'),
                                  str(root / 'test/native_faults/test_rearm_production_lock.cpp'), '-o', production_binary]
            production_build = subprocess.run(production_command, capture_output=True, text=True, timeout=60)
            (args.output_dir / 'production_lock_compile.log').write_text(production_build.stdout + production_build.stderr)
            report['production_lock_compile_command'] = production_command
            report['production_lock_compile_returncode'] = production_build.returncode
            if production_build.returncode == 0:
                production_run = subprocess.run([production_binary], capture_output=True, text=True, timeout=10)
                (args.output_dir / 'production_lock_tests.log').write_text(production_run.stdout + production_run.stderr)
                report['production_lock_returncode'] = production_run.returncode
                if production_run.returncode != 0:
                    report['returncode'] = production_run.returncode
            else:
                report['returncode'] = production_build.returncode
    report.update(ended=datetime.datetime.now().astimezone().isoformat(), status='PASS' if report['returncode'] == 0 else 'FAIL')
    (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))
    return report['returncode']


if __name__ == '__main__':
    raise SystemExit(main())
