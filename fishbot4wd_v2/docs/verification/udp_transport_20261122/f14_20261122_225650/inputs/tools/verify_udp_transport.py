#!/usr/bin/env python3
"""Native checks of actual UDP callback bodies; no socket, ROS, serial or hardware."""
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
    source = args.source or root / "lib/MicroRosRwm/micro_ros_transport_wifi_udp.cpp"
    harness = root / "test/native_udp_transport/test_udp_transport.cpp"
    args.output_dir.mkdir(parents=True, exist_ok=False)
    report = {"started": datetime.datetime.now().astimezone().isoformat(),
              "scope": "actual callback bodies with fake UDP/clock; native only",
              "sources": {str(p): hashlib.sha256(p.read_bytes()).hexdigest()
                          for p in (source, harness, root / "tools/verify_config_service.py", Path(__file__))},
              "case": args.case, "hardware_test": None, "flashed": False}
    with tempfile.TemporaryDirectory(prefix="fishbot_udp_") as temporary:
        scratch = Path(temporary)
        signatures = [
            "size_t platformio_transport_write_wifi_udp(struct uxrCustomTransport *transport, const uint8_t *buf, size_t len, uint8_t *errcode)",
            "size_t platformio_transport_read_wifi_udp(struct uxrCustomTransport *transport, uint8_t *buf, size_t len, int timeout, uint8_t *errcode)",
        ]
        (scratch / "callbacks.inc").write_text("\n".join(function_source(source, s) for s in signatures))
        command = ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
                   "-g", "-fsanitize=address,undefined", "-fno-omit-frame-pointer", "-I", str(scratch),
                   str(harness), "-o", str(scratch / "test_udp")]
        build = subprocess.run(command, capture_output=True, text=True)
        report["compile_command"] = command
        report["compile_returncode"] = build.returncode
        (args.output_dir / "build.log").write_text(build.stdout + build.stderr)
        if build.returncode == 0:
            test = subprocess.run([str(scratch / "test_udp"), args.case], capture_output=True, text=True)
            (args.output_dir / "tests.log").write_text(test.stdout + test.stderr)
            report.update(returncode=test.returncode, passed_groups=test.stdout.count("PASS "), failed_groups=test.stdout.count("FAIL "))
        else:
            report["returncode"] = build.returncode
    report["ended"] = datetime.datetime.now().astimezone().isoformat()
    report["status"] = "PASS" if report["returncode"] == 0 else "FAIL"
    (args.output_dir / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))
    return report["returncode"]


if __name__ == "__main__":
    raise SystemExit(main())
