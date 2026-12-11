#!/usr/bin/env python3
"""方案 B（可信 PCNT 后端 + 已批准时序 + 开机放行 + /imu 独立发布）的原生单测运行器。

编译并运行：
  1) test/native_pcnt_trust/test_pcnt_trust.cpp   纯逻辑：累计/回绕/增量超限/dt/开机放行状态机
  2) test/native_sensor_snapshot/test_imu_only.cpp  从 src/fishbot.cpp 抽取真实 SENSOR_SNAPSHOT 区，测 /imu 独立取样
端到端（真实 run_control_cycle + TrustedPcnt + 假寄存器）在 tools/verify_fault_management.py。
用法：python tools/verify_fault_b.py --output-dir <新目录> [--cxx g++] [--no-sanitize]
"""
import argparse
import json
from pathlib import Path
import re
import subprocess
import tempfile


def build_and_run(cmd, exe, log_dir, name):
    build = subprocess.run(cmd, capture_output=True, text=True)
    (log_dir / (name + "_build.log")).write_text(build.stdout + build.stderr, encoding="utf-8")
    if build.returncode != 0:
        return {"compile_returncode": build.returncode, "returncode": build.returncode, "passed_groups": 0, "failed_groups": 0}
    test = subprocess.run([str(exe)], capture_output=True, text=True)
    (log_dir / (name + "_tests.log")).write_text(test.stdout + test.stderr, encoding="utf-8")
    return {"compile_returncode": 0, "returncode": test.returncode,
            "passed_groups": test.stdout.count("PASS "), "failed_groups": test.stdout.count("FAIL ")}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--cxx", default="g++")
    parser.add_argument("--no-sanitize", action="store_true", help="工具链缺 libasan/libubsan（如 CLion mingw）时使用")
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    args.output_dir.mkdir(parents=True, exist_ok=False)
    san = [] if args.no_sanitize else ["-fsanitize=address,undefined", "-fno-omit-frame-pointer"]
    base = [args.cxx, "-std=c++11", "-Wall", "-Wextra", "-Werror", "-g"] + san
    report = {"suites": {}}
    with tempfile.TemporaryDirectory(prefix="fishbot_fault_b_") as tmp:
        scratch = Path(tmp)
        report["suites"]["pcnt_trust"] = build_and_run(
            base + ["-I", str(root / "include"), str(root / "test/native_pcnt_trust/test_pcnt_trust.cpp"),
                    "-o", str(scratch / "pcnt_trust")], scratch / "pcnt_trust", args.output_dir, "pcnt_trust")
        # 抽取真实被测代码：类型声明 + SENSOR_SNAPSHOT 区（与 verify_sensor_snapshot.py 同法）
        kin_header, imu_header = root / "lib/Kinematics/Kinematics.h", root / "lib/Imu/ImuDriver.h"
        declarations = []
        for path, names in ((kin_header, ("quaternion_t", "odom_t")), (imu_header, ("quaternion_imu_t", "vector_3d_t", "imu_t"))):
            text = path.read_text(encoding="utf-8")
            for name in names:
                declarations.append(re.search(r"typedef struct\s*\{[^{}]*\}\s*" + name + r";", text).group(0))
        (scratch / "types.inc").write_text("\n".join(declarations), encoding="utf-8")
        src = (root / "src/fishbot.cpp").read_text(encoding="utf-8").replace("\r\n", "\n")
        region = src.split("// SENSOR_SNAPSHOT_BEGIN", 1)[1].split("// SENSOR_SNAPSHOT_END", 1)[0]
        (scratch / "snapshot_body.inc").write_text(region, encoding="utf-8")
        callback = src[src.index("void callback_sensor_publisher_timer_"):]
        callback = callback[:callback.index("\n}\n")]
        assert "read_imu_only_snapshot(snapshot)" in callback, "回调必须在编码器快照不可用时回退到 IMU 独立取样"
        assert "imu.isEnable" not in callback and "imu.getImuDriverData" not in callback and "rmw_uros_epoch_millis()" not in callback
        report["suites"]["imu_only"] = build_and_run(
            base + ["-pthread", "-I", str(scratch), "-I", str(root / "lib/Imu"),
                    str(root / "test/native_sensor_snapshot/test_imu_only.cpp"), "-o", str(scratch / "imu_only")],
            scratch / "imu_only", args.output_dir, "imu_only")
    failed = any(s["returncode"] != 0 for s in report["suites"].values())
    report["passed_groups"] = sum(s["passed_groups"] for s in report["suites"].values())
    report["failed_groups"] = sum(s["failed_groups"] for s in report["suites"].values())
    report["status"] = "FAIL" if failed else "PASS"
    (args.output_dir / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
