"""Build evidence metadata; no hardware access or business process changes."""
from pathlib import Path
import datetime
import hashlib
import json
import re
import subprocess

root = Path('/home/kiki/fishbot4wd_v2')
run = root / 'docs/verification/fault_management_20261123/f02_f03_20261123_193714'
old = root / 'docs/verification/control_io_f01_20261122/f01_20261122_234438'
tc = '/home/kiki/.platformio/packages/toolchain-xtensa-esp32s3/bin/xtensa-esp32s3-elf-'
sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
def dump(name, value):
    (run / name).write_text(json.dumps(value, ensure_ascii=False, indent=2)+'\n',encoding='utf-8')

atomic={}; refs={}
for label,p in [('F01',old/'firmware_f01/firmware.elf'),('candidate',run/'firmware/firmware.elf')]:
    symbols=subprocess.run([tc+'nm','-C',str(p)],capture_output=True,text=True,check=True).stdout
    atomic[label]=[s for s in symbols.splitlines() if '__atomic_' in s]
    dis=subprocess.run([tc+'objdump','-d','-C',str(p)],capture_output=True,text=True,check=True).stdout.splitlines()
    context=''; calls=[]
    for line in dis:
        if re.match(r'^[0-9a-f]+ <',line): context=line
        if 'call' in line and '__atomic_' in line: calls.append(dict(function=context,call=line))
    refs[label]=calls
dump('review/atomic_helpers.json',dict(symbols=atomic,direct_call_references=refs,
    scope='32-bit/bool new handoff has no linked out-of-line atomic helper; whole ELF contains inherited 64-bit helpers. Indirect calls are not exhaustively resolved.'))

import sys
sys.path.insert(0,str(root/'tools'))
from verify_config_service import function_source
before=run/'before/src/fishbot.cpp'; after=root/'src/fishbot.cpp'
preserved={}
for a,b,name in [('// PID_CONFIGURATION_HANDOFF_BEGIN','// PID_CONFIGURATION_HANDOFF_END','pid_configuration_handoff'),
                 ('// SLOW_IO_BEGIN','// SLOW_IO_END','slow_io')]:
    x=before.read_text(encoding='utf-8').split(a,1)[1].split(b,1)[0]
    y=after.read_text(encoding='utf-8').split(a,1)[1].split(b,1)[0]
    preserved[name]=dict(unchanged=x==y,before_sha256=hashlib.sha256(x.encode()).hexdigest(),after_sha256=hashlib.sha256(y.encode()).hexdigest())
source=(root/'src/fishbot.cpp').read_text(encoding='utf-8')
setup=function_source(root/'src/fishbot.cpp','bool setup_fishbot()')
old_setup=function_source(before,'bool setup_fishbot()')
pins={}
for kind,pattern in [('motor',r'motor\.attachMotor\((\d+),\s*(\d+),\s*(\d+)\)'),
                     ('encoder',r'encoders\[\d+\]\.init\((\d+),\s*(\d+),\s*(\d+)\)')]:
    old_pins=[[int(v) for v in x] for x in re.findall(pattern,old_setup)]
    match=re.search(r'const uint8_t '+kind+r'_pins\[4\]\[2\]\s*=\s*\{(.*?)\};',setup,re.S)
    pairs=re.findall(r'\{\s*(\d+)\s*,\s*(\d+)\s*\}',match.group(1))
    new_pins=[[i,int(a),int(b)] for i,(a,b) in enumerate(pairs)]
    pins[kind]=dict(before=old_pins,after=new_pins,unchanged=old_pins==new_pins)
    assert old_pins==new_pins and len(new_pins)==4,kind
dump('review/static_review.json',dict(regions=preserved,
    pins=pins,
    production_rearm_callers=[str(p.relative_to(root)) for d in ('src','lib') for p in (root/d).rglob('*')
        if p.suffix in ('.cpp','.h') and re.search(r'\b(?:begin_rearm|commit_rearm)\s*\(',p.read_text(encoding='utf-8',errors='replace'))],
    no_threshold_setter='encoder_timing_policy{}' in source,
    note='Manual review plus source hashes; native static checks cover six application conditions. No WCET or physical guarantee.'))

summary=json.loads((run/'summary.json').read_text(encoding='utf-8'))
consistency=json.loads((run/'consistency.json').read_text(encoding='utf-8'))
summary['source_consistency']=consistency['status']
summary['finished_evidence']=datetime.datetime.now(datetime.timezone(datetime.timedelta(hours=8))).isoformat()
dump('summary.json',summary)
entries=[]
for p in sorted(run.rglob('*')):
    if p.is_file() and p.name!='manifest.json' and '__pycache__' not in p.parts:
        entries.append(dict(path=str(p.relative_to(run)),sha256=sha(p),size=p.stat().st_size))
dump('manifest.json',dict(run_id=run.name,generated=summary['finished_evidence'],
    scope='All archive files except manifest.json itself and Python caches; raw/intermediate failures retained.',files=entries))
print(json.dumps(dict(files=len(entries),consistency=summary['source_consistency'],firmware=summary['firmware_sha256'],
    static_review=json.loads((run/'review/static_review.json').read_text(encoding='utf-8'))),indent=2))
