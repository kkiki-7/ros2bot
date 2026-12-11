#!/usr/bin/env python3
"""编译并运行 test/native_imu 的 IMU 原生单测（假 I2C + 假时钟，不碰硬件、不依赖 .pio）。

用法：python tools/verify_imu_units.py --output-dir <新目录> [--cxx g++] [--sanitize]
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--cxx", default="g++")
    parser.add_argument("--sanitize", action="store_true", help="加 ASan/UBSan（工具链需支持）")
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    sources = [root / "lib/Imu/ImuDriver.cpp", root / "lib/Imu/ImuDriver.h", root / "lib/Imu/ImuMath.h",
               root / "test/native_imu/test_imu.cpp"]
    args.output_dir.mkdir(parents=True, exist_ok=False)
    with tempfile.TemporaryDirectory(prefix="fishbot_imu_") as tmp:
        exe = Path(tmp) / "test_imu"
        cmd = [args.cxx, "-std=c++11", "-Wall", "-Wextra", "-Werror", "-g"]
        if args.sanitize:
            cmd += ["-fsanitize=address,undefined", "-fno-omit-frame-pointer"]
        cmd += ["-I", str(root / "test/native_imu/shim"), "-I", str(root / "lib/Imu"),
                str(sources[0]), str(sources[3]), "-o", str(exe)]
        build = subprocess.run(cmd, capture_output=True, text=True)
        (args.output_dir / "build.log").write_text(build.stdout + build.stderr)
        report = {"compile_command": cmd, "compile_returncode": build.returncode,
                  "sources": {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}}
        if build.returncode == 0:
            test = subprocess.run([str(exe)], capture_output=True, text=True)
            (args.output_dir / "tests.log").write_text(test.stdout + test.stderr)
            report.update(returncode=test.returncode, passed_groups=test.stdout.count("PASS "),
                          failed_groups=test.stdout.count("FAIL "))
        else:
            report["returncode"] = build.returncode
    report["status"] = "PASS" if report["returncode"] == 0 else "FAIL"
    (args.output_dir / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))
    return report["returncode"]


if __name__ == "__main__":
    raise SystemExit(main())
