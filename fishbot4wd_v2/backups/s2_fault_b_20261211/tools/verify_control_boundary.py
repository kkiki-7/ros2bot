#!/usr/bin/env python3
"""Actual control/cmd callback with native substitutes; no motor, ROS or serial."""
import argparse
import datetime
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile
from verify_config_service import function_source


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path)
    parser.add_argument("--twist-source", type=Path, help="Optional original Twist callback for red proof")
    parser.add_argument("--case", default="all")
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    source = args.source or root / "src/fishbot.cpp"
    twist_source = args.twist_source or source
    harness = root / "test/native_control/test_control.cpp"
    args.output_dir.mkdir(parents=True, exist_ok=False)
    report = {"started": datetime.datetime.now().astimezone().isoformat(), "case": args.case,
              "scope": "actual control and Twist callbacks with fake hardware; no protection/timing proof",
              "sources": {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in (source, twist_source, harness)}}
    with tempfile.TemporaryDirectory(prefix="fishbot_control_") as temporary:
        scratch = Path(temporary)
        text = source.read_text(encoding="utf-8")
        start = text.index("static constexpr uint32_t CMD_VEL_TIMEOUT_MS")
        end = text.index("// 初始化失败", start)
        (scratch / "command.inc").write_text(text[start:end])
        (scratch / "fault.inc").write_text(text.split("// FAULT_MANAGEMENT_BEGIN", 1)[1].split("// FAULT_MANAGEMENT_END", 1)[0])
        signatures = ["void stop_fishbot_motion()", "static void run_control_cycle(", "void loop_fishbot_control()"]
        functions = [function_source(source, s) for s in signatures]
        functions.append(function_source(twist_source, "void callback_twist_subscription_(const void *msgin)"))
        (scratch / "control.inc").write_text("\n".join(functions))
        command = ["g++", "-std=c++11", "-DFISHBOT_NATIVE_TEST=1", "-DFISHBOT_TEST_REARM_SEAM=1", "-Wall", "-Wextra", "-Werror", "-Wno-unused-variable", "-g",
                   "-fsanitize=address,undefined,float-cast-overflow", "-fno-omit-frame-pointer", "-I", str(scratch), "-I", str(root / "include"),
                   str(harness), "-o", str(scratch / "test_control")]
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
