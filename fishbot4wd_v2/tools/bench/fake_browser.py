#!/usr/bin/env python3
"""模拟一个打开着的控制台网页（2026-12-15 性能对比用）：按网页 JS 的频率轮询接口。

/api/live 10 Hz、/api/map 2.5 Hz、/api/costmap 2 Hz，只读，不发任何运动指令。
用法：python3 fake_browser.py [秒数=70] [端口=8080]；口令自动读 ~/.fishbot/console_token（旧版无口令也能用）。
像浏览器一样复用连接：服务器支持 HTTP/1.1 长连接就复用，否则每次重连。
"""
import http.client
import json
import os
import sys
import time

secs = float(sys.argv[1]) if len(sys.argv) > 1 else 70.0
port = int(sys.argv[2]) if len(sys.argv) > 2 else 8080
try:
    token = open(os.path.expanduser("~/.fishbot/console_token")).read().strip()
except OSError:
    token = ""
headers = {"X-Fishbot-Token": token} if token else {}
conn = None
state = {"map": -1, "costmap": -1, "boot": ""}
counts = {"ok": 0, "err": 0, "reconnect": 0}


def get(path, key=None):
    global conn
    for _ in range(2):
        if conn is None:
            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
            counts["reconnect"] += 1
        try:
            conn.request("GET", path, headers=headers)
            r = conn.getresponse()
            body = r.read()
            if key and r.status == 200:
                try:
                    d = json.loads(body)
                    state[key] = d.get("seq", -1)
                    state["boot"] = d.get("boot_id", "")
                except ValueError:
                    pass
            if r.getheader("Connection", "").lower() == "close" or r.version == 10:
                conn.close()
                conn = None
            counts["ok" if r.status == 200 else "err"] += 1
            return
        except (OSError, http.client.HTTPException):
            conn = None
    counts["err"] += 1


start = time.monotonic()
tick = 0
while time.monotonic() - start < secs:
    get("/api/live")
    if tick % 4 == 0:
        get(f"/api/map?since={state['map']}&boot={state['boot']}", "map")
    if tick % 5 == 0:
        get(f"/api/costmap?since={state['costmap']}&boot={state['boot']}", "costmap")
    tick += 1
    time.sleep(max(0.0, start + tick * 0.1 - time.monotonic()))
print(f"fake_browser: {counts}")
