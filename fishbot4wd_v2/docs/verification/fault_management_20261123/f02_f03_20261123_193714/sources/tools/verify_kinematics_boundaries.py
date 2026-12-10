#!/usr/bin/env python3
"""Only new F09 arithmetic/F18 comparator checks; never samples encoders."""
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
    parser.add_argument('--all-cases', action='store_true', help='Include the six affected arithmetic regressions')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    paths = [root / p for p in ('lib/Kinematics/Kinematics.cpp', 'lib/Kinematics/Kinematics.h',
                                'test/native_kinematics/test_kinematics.cpp', 'test/native_kinematics/Arduino.h')]
    args.output_dir.mkdir(parents=True, exist_ok=False)
    report = {'started': datetime.datetime.now().astimezone().isoformat(),
              'scope': 'Actual Kinematics.cpp with fake Arduino. Only new cases, not wheel accuracy or anomaly protection.',
              'sources': {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},
              'portability_limit': 'Modular delta now converts through explicit int64 range; PCNT trust/physical pulse bounds still unproved.',
              'hardware_status': 'BLOCKED_HARDWARE'}
    with tempfile.TemporaryDirectory(prefix='fishbot_f09_') as tmp:
        binary = str(Path(tmp) / 'kinematics')
        command = ['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-variable',
                   '-g', '-fsanitize=address,undefined,float-cast-overflow', '-fno-omit-frame-pointer',
                   '-I', str(root / 'test/native_kinematics'), '-I', str(root / 'lib/Kinematics'),
                   str(paths[0]), str(paths[2]), '-o', binary]
        build = subprocess.run(command, capture_output=True, text=True, timeout=60)
        (args.output_dir / 'build.log').write_text(build.stdout + build.stderr)
        report.update(compile_command=command, returncode=build.returncode)
        if build.returncode == 0:
            run = subprocess.run([binary] + ([] if args.all_cases else ['--boundaries-only']), capture_output=True, text=True, timeout=20)
            (args.output_dir / 'tests.log').write_text(run.stdout + run.stderr)
            report.update(returncode=run.returncode, passed_groups=run.stdout.count('PASS '), failed_groups=run.stdout.count('FAIL '))
    report.update(ended=datetime.datetime.now().astimezone().isoformat(), status='PASS' if report['returncode'] == 0 else 'FAIL')
    (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))
    return report['returncode']


if __name__ == '__main__':
    raise SystemExit(main())
