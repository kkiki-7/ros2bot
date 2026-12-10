#!/usr/bin/env python3
"""Run an existing native runner while recording that sanitizer flags are unavailable."""
import json
import os
from pathlib import Path
import runpy
import subprocess
import sys


def main():
    if len(sys.argv) < 2:
        raise SystemExit("usage: run_native_without_sanitizers.py RUNNER [ARGS...]")

    runner = Path(sys.argv[1]).resolve()
    runner_args = sys.argv[2:]
    sys.path.insert(0, str(runner.parent))
    output_dir = None
    for index, arg in enumerate(runner_args[:-1]):
        if arg in ("--output-dir", "--output_dir"):
            output_dir = Path(runner_args[index + 1])
            break

    real_run = subprocess.run
    stripped = []

    def run_uninstrumented(args, *positional, **keywords):
        if isinstance(args, (list, tuple)) and args and os.path.basename(str(args[0])).lower() in ("g++", "g++.exe"):
            removed = [arg for arg in args if str(arg).startswith("-fsanitize=")]
            stripped.extend(removed)
            args = [arg for arg in args if not str(arg).startswith("-fsanitize=")]
        return real_run(args, *positional, **keywords)

    subprocess.run = run_uninstrumented
    exit_code = 0
    sys.argv = [str(runner), *runner_args]
    try:
        runpy.run_path(str(runner), run_name="__main__")
    except SystemExit as exc:
        exit_code = exc.code if isinstance(exc.code, int) else 1
    finally:
        subprocess.run = real_run

    if output_dir is not None:
        report_path = output_dir / "report.json"
        if report_path.is_file():
            report = json.loads(report_path.read_text(encoding="utf-8"))
            for key in ("compile_command", "production_lock_compile_command"):
                if isinstance(report.get(key), list):
                    report[key] = [arg for arg in report[key] if not str(arg).startswith("-fsanitize=")]
            report["sanitizers_applied"] = False
            report["sanitizer_adapter"] = Path(__file__).name
            report["stripped_sanitizer_flags"] = sorted(set(stripped))
            report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
