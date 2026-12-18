#!/usr/bin/env python3
"""Actual control/cmd callback with native substitutes; no motor, ROS or serial."""
import argparse
import datetime
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--src-dir", type=Path, help="Optional firmware src/ directory for red proof")
    parser.add_argument("--case", default="all")
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    src_dir = args.src_dir.resolve() if args.src_dir else root / "src"
    sources = [src_dir / "fault_manager.cpp", src_dir / "pid_handoff.cpp", src_dir / "control_loop.cpp", src_dir / "transport_uros.cpp"]
    harness = root / "test/native_control/test_control.cpp"
    args.output_dir.mkdir(parents=True, exist_ok=False)
    missing = [str(p) for p in sources if not p.is_file()]
    if missing:
        now = datetime.datetime.now().astimezone().isoformat()
        report = {"started": now, "ended": now, "error": "missing required firmware sources: " + ", ".join(missing),
                  "returncode": 1, "status": "FAIL"}
        (args.output_dir / "report.json").write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps(report, indent=2))
        return 1
    report = {"started": datetime.datetime.now().astimezone().isoformat(), "case": args.case,
              "scope": "actual control and Twist callbacks with fake hardware; no protection/timing proof",
              "sources": {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in (*sources, harness)}}
    with tempfile.TemporaryDirectory(prefix="fishbot_control_") as temporary:
        scratch = Path(temporary)
        compile_harness = harness
        if src_dir != root / "src":
            compile_harness = scratch / "test_control.cpp"
            compile_harness.write_text(
                harness.read_text(encoding="utf-8").replace('"../../src/', f'"{src_dir.as_posix()}/'),
                encoding="utf-8",
            )
        command = ["g++", "-std=c++11", "-DFISHBOT_NATIVE_TEST=1", "-DFISHBOT_TEST_REARM_SEAM=1", "-Wall", "-Wextra", "-Werror", "-Wno-unused-variable", "-g",
                   "-fsanitize=address,undefined,float-cast-overflow", "-fno-omit-frame-pointer", "-I", str(root / "include"),
                   str(compile_harness), "-o", str(scratch / "test_control")]
        build = subprocess.run(command, capture_output=True, text=True)
        report.update(compile_command=command, compile_returncode=build.returncode)
        (args.output_dir / "build.log").write_text(build.stdout + build.stderr)
        if build.returncode == 0:
            test = subprocess.run([str(scratch / "test_control"), args.case], capture_output=True, text=True)
            (args.output_dir / "tests.log").write_text(test.stdout + test.stderr)
            report.update(returncode=test.returncode, passed_groups=test.stdout.count("PASS "), failed_groups=test.stdout.count("FAIL "))
        else:
            report["returncode"] = build.returncode
    report.update(ended=datetime.datetime.now().astimezone().isoformat(), status="PASS" if report["returncode"] == 0 else "FAIL")
    (args.output_dir / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))
    return report["returncode"]


if __name__ == "__main__":
    raise SystemExit(main())
