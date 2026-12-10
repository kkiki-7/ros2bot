#!/usr/bin/env python3
"""Red proof using inherited PCNT getTicks/ISR bodies; no actual PCNT access."""
import argparse
import datetime
import json
from pathlib import Path
import subprocess
import tempfile
from verify_config_service import function_source


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)
    report = {'started': datetime.datetime.now().astimezone().isoformat(), 'scope': 'Inherited actual getTicks/ISR with deterministic injected read/ISR interleavings; red evidence only.'}
    prelude = r'''
#include <cstdint>
#include <climits>
#include <iostream>
#include <string>
constexpr int PCNT_EVT_H_LIM=32, PCNT_EVT_L_LIM=16;
constexpr int EC11_PCNT_DEFAULT_HIGH_LIMIT=100, EC11_PCNT_DEFAULT_LOW_LIMIT=-100;
class Esp32PcntEncoder { public: int pcntUnit=0; int32_t _ticks=0; int accumu_count=0; int32_t getTicks(); };
static Esp32PcntEncoder encoder;
static int mode=0;
static int pcnt_get_counter_value(int, int16_t *p) {
    if(mode==1) return -1;
    *p=99; encoder.accumu_count=100; return 0; // Limit/reset/ISR after raw read, before software cumulative read.
}
static int pcnt_get_event_status(int, uint32_t *p) { *p=PCNT_EVT_H_LIM;return 0; }
'''
    main_text = r'''
int main(int argc, char **argv) {
    const std::string name=argc>1?argv[1]:"";
    if(name=="ignored_read_error") { mode=1; auto value=encoder.getTicks(); std::cout<<"FAIL read failure returned count "<<value<<" with no error channel\n";return 1; }
    if(name=="torn_count") { const auto value=encoder.getTicks(); std::cout<<(value==100?"PASS ":"FAIL ")<<"expected coherent count 100, observed "<<value<<"\n";return value==100?0:1; }
    encoder.accumu_count=INT_MAX-50; pcnt_overflow_handler(&encoder); std::cout<<"FAIL overflow was not rejected\n";return 1;
}
'''
    with tempfile.TemporaryDirectory(prefix='fishbot_pcnt_red_') as tmp:
        source = Path(tmp) / 'red.cpp'; binary = str(Path(tmp) / 'red')
        source.write_text(prelude + '\n' + function_source(args.source, 'static void pcnt_overflow_handler(void *arg)') + '\n' +
                          function_source(args.source, 'int32_t Esp32PcntEncoder::getTicks()') + '\n' + main_text)
        command = ['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror', '-g', '-fsanitize=address,undefined', '-fno-sanitize-recover=undefined', str(source), '-o', binary]
        build = subprocess.run(command, capture_output=True, text=True)
        (args.output_dir / 'compile.log').write_text(build.stdout + build.stderr)
        report.update(compile_command=command, compile_returncode=build.returncode, cases={})
        if build.returncode == 0:
            for name in ['ignored_read_error', 'torn_count', 'signed_accumulator_overflow']:
                run = subprocess.run([binary, name], capture_output=True, text=True, timeout=10)
                (args.output_dir / (name + '.log')).write_text(run.stdout + run.stderr)
                report['cases'][name] = {'returncode': run.returncode, 'expected_failure_observed': run.returncode != 0}
    report['red_evidence_complete'] = build.returncode == 0 and len(report['cases']) == 3 and all(v['expected_failure_observed'] for v in report['cases'].values())
    report['ended'] = datetime.datetime.now().astimezone().isoformat()
    (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))
    return 0 if report['red_evidence_complete'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
