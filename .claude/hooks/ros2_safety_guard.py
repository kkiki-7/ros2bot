#!/usr/bin/env python3
"""ROS 2 团队安全护栏（Claude Code PreToolUse 钩子，移植自 Antigravity safety_guard.py）。"""
import json, re, sys
DESTRUCTIVE = [r"\brm\s+-[^\n]*r[^\n]*(?:fishbot_ws|ydlidar_ws|/\.pio\b|\b\.pio\b)",
               r"\bRemove-Item\b[^\n]*-Recurse[^\n]*(?:fishbot_ws|ydlidar_ws|\.pio)"]
MOTION = [r"/autonomy/enable_motion[^\n]*(?:true|True|1)", r"observe_autonomy\.py[^\n]*--start\b",
          r"/autonomy/explore[^\n]*(?:true|True|1)", r"\bros2\s+topic\s+pub\b[^\n]*/cmd_vel\b"]
def decide(cmd):
    if any(re.search(p, cmd, re.I) for p in DESTRUCTIVE):
        return "deny", "安全护栏拦截：禁止递归删除 ROS 2 工作空间或 .pio（会丢失 MTU 补丁）。"
    if any(re.search(p, cmd) for p in MOTION):
        return "ask", "实车安全门禁：该命令会让小车运动！确认已过 L3 体检、USB 线已拔、场地有人看护。"
    return None, ""
try:
    cmd = (json.loads(sys.stdin.buffer.read().decode("utf-8", "replace") or "{}").get("tool_input") or {}).get("command") or ""
except Exception:
    sys.exit(0)
d, r = decide(cmd)
if d:
    sys.stdout.buffer.write(json.dumps({"hookSpecificOutput": {"hookEventName": "PreToolUse",
        "permissionDecision": d, "permissionDecisionReason": r}}, ensure_ascii=False).encode("utf-8"))
