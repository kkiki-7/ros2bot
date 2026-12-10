#!/usr/bin/env python3
"""Compile the actual ImuDriver with fake MPU6050 getters; no I2C/hardware."""
import argparse
import datetime
import hashlib
import json
from pathlib import Path
import re
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    source = args.source or root / "lib/Imu/ImuDriver.cpp"
    header = root / "lib/Imu/ImuDriver.h"
    harness = root / "test/native_imu/test_imu.cpp"
    dependency = root / ".pio/libdeps/fishbot_motion_control_four_driver_v2/MPU6050_light/src/MPU6050_light.h"
    rad_line = re.search(r"^#define RAD_2_DEG .+$", dependency.read_text(), re.MULTILINE).group(0)
    args.output_dir.mkdir(parents=True, exist_ok=False)
    report = {"started": datetime.datetime.now().astimezone().isoformat(), "scope": "actual driver with fake getters; SI conversion only; no chip/axis/covariance proof",
              "sources": {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in (source, header, harness, dependency)}}
    with tempfile.TemporaryDirectory(prefix="fishbot_imu_") as temporary:
        scratch = Path(temporary)
        (scratch / "Wire.h").write_text("#pragma once\nusing byte = unsigned char;\nstruct TwoWire { void begin(int,int) {} };\nextern TwoWire Wire;\ninline void delay(int) {}\n")
        (scratch / "MPU6050_light.h").write_text("""#pragma once
#include <cmath>
#include "Wire.h"
""" + rad_line + """
class MPU6050 {
public:
    float gyro[3] = {}, acc[3] = {}, angle[3] = {};
    byte begin() { return 0; }
    void calcOffsets() {}
    void update() {}
    float getGyroX() { return gyro[0]; } float getGyroY() { return gyro[1]; } float getGyroZ() { return gyro[2]; }
    float getAccX() { return acc[0]; } float getAccY() { return acc[1]; } float getAccZ() { return acc[2]; }
    float getAngleX() { return angle[0]; } float getAngleY() { return angle[1]; } float getAngleZ() { return angle[2]; }
};
""")
        command = ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror", "-g", "-fsanitize=address,undefined",
                   "-fno-omit-frame-pointer", "-I", str(scratch), "-I", str(header.parent), str(source), str(harness), "-o", str(scratch / "test_imu")]
        build = subprocess.run(command, capture_output=True, text=True)
        report.update(compile_command=command, compile_returncode=build.returncode)
        (args.output_dir / "build.log").write_text(build.stdout + build.stderr)
        if build.returncode == 0:
            test = subprocess.run([str(scratch / "test_imu")], capture_output=True, text=True)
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
