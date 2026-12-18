#!/usr/bin/env python3
"""Native test of production sensor snapshot handoff; no ROS/hardware."""
import argparse
import datetime
import hashlib
import json
from pathlib import Path
import re
import subprocess
import tempfile
from verify_config_service import function_source


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--no-sanitize", action="store_true", help="工具链缺 libasan/libubsan 时使用")
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    snapshot_source = root / "src/sensor_snapshot.cpp"
    transport_source = root / "src/transport_uros.cpp"
    control_source = root / "src/control_loop.cpp"
    kin_header, imu_header = root / "lib/Kinematics/Kinematics.h", root / "lib/Imu/ImuDriver.h"
    harness = root / "test/native_sensor_snapshot/test_snapshot.cpp"
    args.output_dir.mkdir(parents=True, exist_ok=False)
    report = {"started": datetime.datetime.now().astimezone().isoformat(), "scope": "actual snapshot functions/types; std::mutex instead of portMUX; fake sensors",
              "sources": {str(p): hashlib.sha256(p.read_bytes()).hexdigest()
                          for p in (snapshot_source, transport_source, control_source, kin_header, imu_header, harness)}}
    with tempfile.TemporaryDirectory(prefix="fishbot_snapshot_") as temporary:
        scratch = Path(temporary)
        declarations = []
        for path, names in ((kin_header, ("quaternion_t", "odom_t")), (imu_header, ("quaternion_imu_t", "vector_3d_t", "imu_t"))):
            text = path.read_text(encoding="utf-8")
            for name in names:
                declarations.append(re.search(r"typedef struct\s*\{[^{}]*\}\s*" + name + r";", text).group(0))
        (scratch / "types.inc").write_text("\n".join(declarations))
        callback = function_source(transport_source, "void callback_sensor_publisher_timer_(rcl_timer_t *timer, int64_t last_call_time)")
        assert "read_sensor_snapshot(snapshot)" in callback
        assert "stamp = snapshot.stamp_ms" in callback and "rmw_uros_epoch_millis()" not in callback
        assert "kinematics." not in callback and "imu.getImuDriverData" not in callback and "imu.isEnable" not in callback
        control = function_source(control_source, "static void run_control_cycle(")
        assert "imu." not in control and "update_sensor_snapshot(" in control
        assert "snapshot.imu_stamp_ms" in callback
        sanitize = [] if args.no_sanitize else ["-fsanitize=address,undefined"]
        command = ["g++", "-std=c++11", "-DFISHBOT_NATIVE_TEST=1", "-Wall", "-Wextra", "-Werror", "-g"] + sanitize + [
                   "-fno-omit-frame-pointer", "-pthread", "-I", str(scratch), "-I", str(root / "include"), "-I", str(root / "lib/Imu"), str(harness), "-o", str(scratch / "test_snapshot")]
        build = subprocess.run(command, capture_output=True, text=True)
        report.update(compile_command=command, compile_returncode=build.returncode)
        (args.output_dir / "build.log").write_text(build.stdout + build.stderr)
        if build.returncode == 0:
            test = subprocess.run([str(scratch / "test_snapshot")], capture_output=True, text=True)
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
