#!/usr/bin/env python3
"""Native UART parser checks: fake bytes only, never open a serial device."""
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
    parser.add_argument("--case", default="all")
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    source = args.source or root / "src/fishbot_config.cpp"
    header = root / "include/fishbot_config.h"
    harness = root / "test/native_config_parser/test_config_parser.cpp"
    args.output_dir.mkdir(parents=True, exist_ok=False)
    report = {"started": datetime.datetime.now().astimezone().isoformat(), "scope": "native parser only; no UART/NVS/hardware",
              "case": args.case, "sources": {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in (source, header, harness)}}
    with tempfile.TemporaryDirectory(prefix="fishbot_parser_") as temporary:
        scratch = Path(temporary)
        text = header.read_text(encoding="utf-8")
        enum = text[text.index("typedef enum"):text.index("} fishbot_config_status;") + len("} fishbot_config_status;")]
        (scratch / "status.inc").write_text(enum)
        signatures = ["int8_t FishBotConfig::split_str(const char *line, char result[][32])", "int8_t FishBotConfig::loop_config_uart(int c, char result[][32])"]
        (scratch / "parser.inc").write_text("\n".join(function_source(source, signature) for signature in signatures))
        command = ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror", "-g", "-fsanitize=address,undefined",
                   "-fno-omit-frame-pointer", "-I", str(scratch), str(harness), "-o", str(scratch / "test_parser")]
        build = subprocess.run(command, capture_output=True, text=True)
        report["compile_command"] = command
        report["compile_returncode"] = build.returncode
        (args.output_dir / "build.log").write_text(build.stdout + build.stderr)
        if build.returncode == 0:
            test = subprocess.run([str(scratch / "test_parser"), args.case], capture_output=True, text=True)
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
