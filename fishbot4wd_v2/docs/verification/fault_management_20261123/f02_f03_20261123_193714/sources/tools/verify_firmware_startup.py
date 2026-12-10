#!/usr/bin/env python3
"""Native checks of real startup functions with substituted tasks and motor calls."""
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
    parser.add_argument("--transport-source", type=Path, help="Optional original setup function for red proof")
    parser.add_argument("--case", default="all")
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    source = root / "src/fishbot.cpp"
    main_source = root / "src/main.cpp"
    transport_source = args.transport_source or source
    harness = root / "test/native_startup/test_startup.cpp"
    args.output_dir.mkdir(parents=True, exist_ok=False)
    report = {"started": datetime.datetime.now().astimezone().isoformat(), "scope": "native startup; fake tasks/motor/transport; no hardware",
              "case": args.case, "sources": {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in (source, main_source, transport_source, harness)}}
    with tempfile.TemporaryDirectory(prefix="fishbot_startup_") as temporary:
        scratch = Path(temporary)
        text = main_source.read_text(encoding="utf-8")
        state = text.split("// STARTUP_STATE_BEGIN", 1)[1].split("// STARTUP_STATE_END", 1)[0]
        (scratch / "main.inc").write_text(state + "\n" + "\n".join(function_source(main_source, s) for s in (
            "void fishbot_loop_transport_task(void *param)", "void setup()", "void loop()")))
        (scratch / "transport.inc").write_text(function_source(transport_source, "bool setup_fishbot_transport()"))
        (scratch / "stop.inc").write_text(function_source(source, "void stop_fishbot_motion()"))
        command = ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter", "-g",
                   "-fsanitize=address,undefined", "-fno-omit-frame-pointer", "-pthread", "-I", str(scratch), "-I", str(root / "include"), str(harness), "-o", str(scratch / "test_startup")]
        if args.transport_source:
            command.insert(1, "-Wno-unused-but-set-variable")  # Existing pre-patch ignored setup_success.
        build = subprocess.run(command, capture_output=True, text=True)
        report.update(compile_command=command, compile_returncode=build.returncode)
        (args.output_dir / "build.log").write_text(build.stdout + build.stderr)
        if build.returncode == 0:
            test = subprocess.run([str(scratch / "test_startup"), args.case], capture_output=True, text=True)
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
