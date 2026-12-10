#!/usr/bin/env python3
"""Compile the real firmware callback with native substitutes; never use ROS/serial."""
import argparse
import datetime
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile


def function_source(path, signature):
    text = path.read_text(encoding="utf-8")
    start = text.index(signature)
    opening = text.index("{", start)
    depth = 0
    for offset in range(opening, len(text)):
        if text[offset] == "{":
            depth += 1
        elif text[offset] == "}":
            depth -= 1
            if depth == 0:
                return text[start:offset + 1] + "\n"
    raise ValueError("Incomplete function: " + signature)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project-root", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--source", type=Path, help="Optional pre-patch fishbot.cpp for red proof")
    parser.add_argument("--config-source", type=Path, help="Optional pre-patch config implementation")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--case", default="all")
    args = parser.parse_args()
    root = args.project_root.resolve()
    source = args.source.resolve() if args.source else root / "src/fishbot.cpp"
    config = args.config_source.resolve() if args.config_source else root / "src/fishbot_config.cpp"
    harness = root / "test/native_config_service/test_config_service.cpp"
    interface = root / "extra_packages/fishbot_interfaces/srv/FishBotConfig.srv"
    # These substitutes exercise the unchanged two-string API, not DDS transport.
    if interface.read_text().split() != ["string", "key", "string", "value", "---", "string", "key", "string", "value"]:
        raise ValueError("Service interface changed; review native substitutes")
    args.output_dir.mkdir(parents=True, exist_ok=False)
    report = {
        "started": datetime.datetime.now().astimezone().isoformat(),
        "scope": "native actual callback; substituted Arduino/NVS/RTOS/PID; no hardware or DDS",
        "case": args.case,
        "sources": {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in (source, config, harness, interface)},
        "hardware_test": None,
        "flashed": False,
    }
    with tempfile.TemporaryDirectory(prefix="fishbot_f19_") as temporary:
        scratch = Path(temporary)
        (scratch / "callback.inc").write_text(function_source(source, "void callback_config_service_(const void *req, void *res)"))
        (scratch / "config.inc").write_text(function_source(config, "bool FishBotConfig::config(String key, String value)"))
        validation_signature = "bool FishBotConfig::valid_config_value(String key, String value)"
        validation = function_source(config, validation_signature) if validation_signature in config.read_text(encoding="utf-8") else (
            "bool FishBotConfig::valid_config_value(String, String) { return true; }\n"  # Original unvalidated write path, red proof only.
        )
        (scratch / "validation.inc").write_text(validation)
        (scratch / "deal.inc").write_text(function_source(source, "static void deal_command(char key[32], char value[32])"))
        source_text = source.read_text(encoding="utf-8")
        begin, end = "// PID_CONFIGURATION_HANDOFF_BEGIN", "// PID_CONFIGURATION_HANDOFF_END"
        handoff = ""
        if begin in source_text:
            handoff = "#define FISHBOT_PID_HANDOFF 1\n" + source_text.split(begin, 1)[1].split(end, 1)[0]
            control = function_source(source, "static void run_control_cycle(" if "static void run_control_cycle(" in source_text else "void loop_fishbot_control()")
            assert control.index("apply_pending_pid_configuration();") < control.index("pid_controller[")
            assert "pid_controller[" not in function_source(source, "static void deal_command(char key[32], char value[32])")
            assert "pid_controller[" not in function_source(source, "void callback_config_service_(const void *req, void *res)")
        (scratch / "handoff.inc").write_text(handoff)
        report["handoff_present"] = bool(handoff)
        begin, end = "// CONFIG_MESSAGE_BUFFERS_BEGIN", "// CONFIG_MESSAGE_BUFFERS_END"
        buffers = ""
        if begin in source_text:
            buffers = "#define FISHBOT_CONFIG_BUFFERS 1\n" + source_text.split(begin, 1)[1].split(end, 1)[0]
        (scratch / "buffers.inc").write_text(buffers)
        report["fixed_config_buffers"] = bool(buffers)
        command = ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
                   "-g", "-fsanitize=address,undefined", "-fno-omit-frame-pointer", "-pthread", "-I", str(scratch),
                   str(harness), "-o", str(scratch / "test_config_service")]
        build = subprocess.run(command, capture_output=True, text=True)
        (args.output_dir / "build.log").write_text(build.stdout + build.stderr)
        report["compile_command"] = command
        report["compile_returncode"] = build.returncode
        if build.returncode == 0:
            test = subprocess.run([str(scratch / "test_config_service"), args.case], capture_output=True, text=True)
            (args.output_dir / "tests.log").write_text(test.stdout + test.stderr)
            report["returncode"] = test.returncode
            report["passed_groups"] = test.stdout.count("PASS ")
            report["failed_groups"] = test.stdout.count("FAIL ")
        else:
            report["returncode"] = build.returncode
    report["ended"] = datetime.datetime.now().astimezone().isoformat()
    report["status"] = "PASS" if report["returncode"] == 0 else "FAIL"
    (args.output_dir / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))
    return report["returncode"]


if __name__ == "__main__":
    raise SystemExit(main())
