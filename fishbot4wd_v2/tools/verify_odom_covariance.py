#!/usr/bin/env python3
"""编译 src/fishbot.cpp 里真实的协方差函数并跑 test/native_odom_covariance（无 ROS/硬件）。

用法：python tools/verify_odom_covariance.py --output-dir <新目录> [--cxx g++] [--sanitize]
"""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--cxx", default="g++")
    parser.add_argument("--sanitize", action="store_true")
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    text = (root / "src/fishbot.cpp").read_text(encoding="utf-8").replace("\r\n", "\n")
    start = text.index("static void apply_static_covariances()")
    end = text.index("// 串口输出 IMU 识别结果")
    args.output_dir.mkdir(parents=True, exist_ok=False)
    with tempfile.TemporaryDirectory(prefix="fishbot_cov_") as tmp:
        scratch = Path(tmp)
        (scratch / "cov_region.inc").write_text(text[start:end], encoding="utf-8")
        exe = scratch / "test_cov"
        cmd = [args.cxx, "-std=c++11", "-Wall", "-Wextra", "-Werror", "-g"]
        if args.sanitize:
            cmd += ["-fsanitize=address,undefined"]
        cmd += ["-I", str(scratch), "-I", str(root / "lib/Imu"),
                str(root / "test/native_odom_covariance/test_covariance.cpp"), "-o", str(exe)]
        build = subprocess.run(cmd, capture_output=True, text=True)
        (args.output_dir / "build.log").write_text(build.stdout + build.stderr)
        report = {"compile_returncode": build.returncode}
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
