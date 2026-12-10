"""Offline evidence collection only. No upload/serial/ROS/service operations."""
from pathlib import Path
import datetime
import difflib
import hashlib
import json
import re
import shutil
import subprocess
import sys

root = Path('/home/kiki/fishbot4wd_v2')
run = root / 'docs/verification/fault_management_20261123/f02_f03_20261123_193714'
build = root / '.pio/build/fishbot_motion_control_four_driver_v2'
old = root / 'docs/verification/control_io_f01_20261122/f01_20261122_234438'
now = lambda: datetime.datetime.now(datetime.timezone(datetime.timedelta(hours=8))).isoformat()
sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
def dump(name, obj):
    (run / name).write_text(json.dumps(obj, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
def command(args, dest):
    result = subprocess.run(args, capture_output=True, text=True)
    (run / dest).write_text(result.stdout + result.stderr, encoding='utf-8')
    return result

production = ['src/fishbot.cpp', 'src/main.cpp', 'include/fishbot.h',
              'lib/Kinematics/Kinematics.cpp', 'lib/Kinematics/Kinematics.h',
              'src/checked_control_io.cpp', 'include/checked_control_io.h', 'include/control_faults.h']
files = set(production)
for d in ('src', 'include', 'lib/Kinematics', 'lib/PidController', 'lib/MicroRosRwm', 'lib/Imu',
          'test/native_faults', 'test/native_control', 'test/native_control_io',
          'test/native_sensor_snapshot', 'test/native_startup', 'test/native_config_service', 'test/native_kinematics'):
    files.update(str(p.relative_to(root)) for p in (root / d).rglob('*') if p.is_file() and '__pycache__' not in str(p))
tools = ['verify_fault_management.py', 'verify_pcnt_original_failures.py', 'verify_control_boundary.py',
         'verify_control_io_isolation.py', 'verify_sensor_snapshot.py', 'verify_firmware_startup.py',
         'verify_config_service.py', 'verify_kinematics_boundaries.py']
files.update('tools/' + t for t in tools)
files.update(['platformio.ini', 'extra_packages/fishbot_interfaces/srv/FishBotConfig.srv',
              'docs/FISHBOT4WD_ARCHITECTURE_AND_OPTIMIZATION_STATUS_2026-11-22.md'])
source_map = []
for relative in sorted(files):
    p = root / relative
    target = run / 'sources' / relative
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(p, target)
    source_map.append(dict(path=relative, actual_path=str(p), sha256=sha(p), size=p.stat().st_size,
                           role='modified_or_new_production' if relative in production else 'test_or_context'))
dump('source_map.json', dict(generated=now(), build_root=str(root), files=source_map))

for p in (run / 'firmware').glob('firmware.*'):
    target = run / 'firmware_intermediate' / p.name
    target.parent.mkdir(exist_ok=True)
    if not target.exists(): shutil.copy2(p, target)
for ext in ('bin', 'elf', 'map'):
    shutil.copy2(build / ('firmware.' + ext), run / 'firmware' / ('firmware.' + ext))
if not (run / 'build_before_final.log').exists(): shutil.copy2(run / 'build.log', run / 'build_before_final.log')
shutil.copy2(run / 'build_final.log', run / 'build.log')
log = (run / 'build.log').read_text(encoding='utf-8')
ram = re.search(r'RAM:.*used (\d+) bytes from (\d+)', log)
flash = re.search(r'Flash:.*used (\d+) bytes from (\d+)', log)
warnings = [s for s in log.splitlines() if 'warning:' in s.lower()]
dump('build_metrics.json', dict(status='PASS' if '[SUCCESS]' in log else 'FAIL',
    command='/home/kiki/.platformio/penv/bin/pio run', upload=False,
    elapsed_s=float(re.search(r'Took ([\d.]+) seconds', log).group(1)),
    ram_used_bytes=int(ram[1]), ram_capacity_bytes=int(ram[2]),
    flash_used_bytes=int(flash[1]), flash_capacity_bytes=int(flash[2]),
    warning_lines=warnings, warning_count=len(warnings),
    artifacts={p.name: dict(sha256=sha(p), size=p.stat().st_size) for p in (run / 'firmware').iterdir()}))

review = run / 'review'; review.mkdir(exist_ok=True)
tc = '/home/kiki/.platformio/packages/toolchain-xtensa-esp32s3/bin/xtensa-esp32s3-elf-'
elf = str(run / 'firmware/firmware.elf')
symbols = command([tc+'nm', '-C', '-S', '--size-sort', elf], 'review/symbols_final.txt').stdout
raw = command([tc+'nm', '--defined-only', elf], 'review/symbols_raw.txt').stdout
command([tc+'objdump', '-h', elf], 'review/sections.txt')
patterns = ('_Z4loopv', 'run_control_cycle', 'loop_fishbot_control', 'stop_fishbot_motion', 'record_control_fault',
            'CheckedMotor', 'DiagnosticPcnt', 'process_control_safety_events', 'pcnt_get_counter_value',
            'pcnt_get_event_status', 'mcpwm_set_duty', 'mcpwm_set_signal_low', 'mcpwm_set_duty_type')
disassembly = []
for line in raw.splitlines():
    cols = line.split()
    if len(cols) == 3 and cols[1].upper() == 'T' and any(p in cols[2] for p in patterns):
        result = subprocess.run([tc+'objdump', '-d', '-C', '--disassemble='+cols[2], elf], capture_output=True, text=True)
        disassembly.append(result.stdout + result.stderr)
(review / 'control_paths.disassembly.txt').write_text('\n'.join(disassembly), encoding='utf-8')
dump('review/symbol_checks.json', dict(
    no_linked_rearm_entry=('begin_rearm' not in symbols and 'commit_rearm' not in symbols),
    no_linked_stock_encoder=('Esp32PcntEncoder::' not in symbols),
    no_out_of_line_atomic_helper=('__atomic_' not in symbols),
    note='Symbol absence is not timing or authentication proof. SDK locks/logging remain.'))
deps = []
for p in build.rglob('*.d'):
    if any(x in p.name for x in ('fishbot.cpp', 'main.cpp', 'checked_control_io.cpp', 'Kinematics.cpp')):
        target = run / 'dependency_evidence/build_dependencies' / p.relative_to(build)
        target.parent.mkdir(parents=True, exist_ok=True); shutil.copy2(p, target)
        deps.append(dict(path=str(p), sha256=sha(p)))
dump('review/build_dependencies.json', deps)

selected = {'faults_06':49,'control_03':11,'f01_04':11,'sensor_02':9,'config_02':26,'startup_02':8,'kinematics_01':10}
reports = []
for name, count in selected.items():
    p = run / 'tests' / name / 'report.json'; data = json.loads(p.read_text(encoding='utf-8'))
    assert data['status'] == 'PASS' and data['passed_groups'] == count and data['failed_groups'] == 0, name
    reports.append(dict(suite=name, passed=count, failed=0, path=str(p.relative_to(run)), sha256=sha(p)))
assert sum(x['passed'] for x in reports) == 124
dump('tests/final_selection.json', dict(selected=reports, total_unique_groups=124, newly_added_groups=51,
    affected_regression_groups=73, static_checks=6,
    classification='49 new faults + 1 new control + 1 new snapshot; 4 kinematics boundaries already existed in F01',
    original_pcnt_red='pcnt_red_corrected_masks/report.json', hardware='BLOCKED_HARDWARE'))

baseline = json.loads((run / 'baseline.json').read_text(encoding='utf-8'))
changes=[]; patch=[]
for relative in sorted(files):
    before = run / 'before' / relative; after = root / relative
    if before.exists() and sha(before) != sha(after):
        changes.append(dict(path=relative, kind='modified', before_sha256=sha(before), after_sha256=sha(after)))
        patch.extend(difflib.unified_diff(before.read_text(encoding='utf-8').splitlines(True),
                     after.read_text(encoding='utf-8').splitlines(True), fromfile='before/'+relative, tofile='after/'+relative))
    elif not before.exists() and (relative in production or 'native_faults/' in relative or relative in ('tools/verify_fault_management.py','tools/verify_pcnt_original_failures.py')):
        changes.append(dict(path=relative, kind='new', before_sha256=None, after_sha256=sha(after)))
dump('changes.json', dict(production_paths=production, files=changes,
    supplemental_backups='Some local before/ test backups were made before their edits and copied to Ubuntu later; ubuntu_before/ only contains initial 15-file baseline.'))
(run / 'changes.patch').write_text(''.join(patch), encoding='utf-8')

sys.path.insert(0, str(root / 'tools'))
from verify_config_service import function_source
reuse=[]
for signature in ('bool setup_fishbot_transport()', 'void callback_config_service_(const void *req, void *res)'):
    before = function_source(run / 'before/src/fishbot.cpp', signature)
    after = function_source(root / 'src/fishbot.cpp', signature)
    reuse.append(dict(function=signature, unchanged=before==after,
        before_sha256=hashlib.sha256(before.encode()).hexdigest(), after_sha256=hashlib.sha256(after.encode()).hexdigest()))
previous_map = json.loads((old / 'source_map.json').read_text(encoding='utf-8'))
dump('review/f01_source_map_reference.json', previous_map)
old_sources=old / 'sources'
for relative in ('lib/MicroRosRwm/micro_ros_transport_wifi_udp.cpp','lib/Imu/ImuDriver.cpp','lib/PidController/PidController.cpp','src/fishbot_config.cpp'):
    p=old_sources/relative; q=root/relative
    if not p.exists() and (run / 'before' / relative).exists(): p = run / 'before' / relative
    reuse.append(dict(path=relative, prior_path=str(p), prior_exists=p.exists(),
        prior_sha256=sha(p) if p.exists() else None, current_sha256=sha(q), unchanged=p.exists() and sha(p)==sha(q)))
dump('evidence_reuse.json', dict(prior_run=str(old), items=reuse,
    not_recounted='Unchanged UDP/parser/IMU historical suites are not part of current 124 groups; parser dispatcher gained read_fault and was re-tested in config_02.'))
environment = command(['docker','inspect','--format','name={{.Name}} running={{.State.Running}} started={{.State.StartedAt}} restarts={{.RestartCount}}','micro_ros'], 'review/agent_read_only.txt')
command(['date','--iso-8601=seconds'], 'review/ubuntu_time.txt')
dump('summary.json',dict(run_id=run.name, finished_evidence=now(), F02='PARTIAL', F03='PARTIAL', F10='PARTIAL',
    hardware='BLOCKED_HARDWARE', software_native_tests='PASS', build='PASS', source_consistency='PENDING',
    tests_passed=124, new_groups=51, affected_regressions=73,
    firmware_sha256=sha(run/'firmware/firmware.bin'), production_motion_capable=False,
    trusted_counter_backend=False, approved_timing_policy=False, real_rearm_interface=False,
    deployed=False, flashed=False, powered_on=False, serial_connected=False, ros_stack_started=False,
    agent_restarted=False, motion_sent=False, cmd_vel=None, tf=None, battery=None, board_timing=None,
    reason='Diagnostic PCNT always untrusted; timing policy unapproved; no production rearm caller.'))
print(json.dumps(dict(firmware_sha256=sha(run/'firmware/firmware.bin'), native_groups=124,
    warning_count=len(warnings), symbol_checks=json.loads((review/'symbol_checks.json').read_text()),
    inherited=reuse, archive=str(run)),indent=2))
