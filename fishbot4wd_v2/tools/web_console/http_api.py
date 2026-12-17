"""HTTP/1.1 控制台页面与 REST API 处理器。"""
import json
import socket
import subprocess
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from web_console.config import (
    BODY_READ_TIMEOUT_S, INITIALPOSE_NOT_LOCKED_PREFIX, MAX_BODY_BYTES, NAV_GOAL_BUSY_MSG, TOKEN_HEADER,
)
from web_console.security import token_ok

HTML_PAGE = (Path(__file__).resolve().parent / "static" / "index.html").read_text(encoding="utf-8")


def make_handler(node, token):
    class Handler(BaseHTTPRequestHandler):
        # HTTP/1.1 长连接：所有响应（含 send_error）都带 Content-Length。
        # timeout 同时是读请求体超时和 keep-alive 空闲超时（空闲连接最多挂 5 s；现有单测要求 <= 5 s）。
        protocol_version = "HTTP/1.1"
        timeout = BODY_READ_TIMEOUT_S

        def log_message(self, format, *args):
            return

        def send_json(self, obj, status=HTTPStatus.OK):
            body = json.dumps(obj, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            if int(status) >= 400:
                # 出错时请求体可能没读完，复用连接会把残留字节当成下一个请求：直接关连接
                self.send_header("Connection", "close")
                self.close_connection = True
            self.end_headers()
            self.wfile.write(body)

        def authorized(self):
            return token_ok(self.headers.get(TOKEN_HEADER, ""), token)

        def read_json(self):
            length = self._body_len
            raw = self.rfile.read(length) if length > 0 else b"{}"
            data = json.loads(raw.decode("utf-8") or "{}")
            if not isinstance(data, dict):
                raise ValueError("请求体必须是 JSON 对象")
            return data

        def do_GET(self):
            parsed = urlparse(self.path)
            path = parsed.path
            if path == "/":
                # 页面本身不含敏感数据，无口令也返回（页面里提示用带口令的链接）
                body = HTML_PAGE.encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
                return
            if path.startswith("/api/") and not self.authorized():
                self.send_json({"ok": False, "error": "forbidden：口令缺失或无效"}, HTTPStatus.FORBIDDEN)
                return
            since = None
            boot = None
            try:
                qs = parse_qs(parsed.query)
                boot = qs.get("boot", [None])[0]
                if "since" in qs:
                    since = int(qs["since"][0])
            except (ValueError, IndexError):
                since = None
            if path == "/api/map":
                self.send_json(node.get_map_payload(since, boot))
            elif path == "/api/costmap":
                self.send_json(node.get_cost_payload(since, boot))
            elif path == "/api/live":
                self.send_json(node.get_live_payload())
            else:
                self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self):
            # 1) 口令  2) Content-Type（挡掉 no-cors text/plain 简单请求）  3) 长度上限
            if not self.authorized():
                self.send_json({"ok": False, "error": "forbidden：口令缺失或无效"}, HTTPStatus.FORBIDDEN)
                return
            ctype = (self.headers.get("Content-Type") or "").strip().lower()
            if not ctype.startswith("application/json"):
                self.send_json({"ok": False, "error": "Content-Type 必须是 application/json"},
                               HTTPStatus.UNSUPPORTED_MEDIA_TYPE)
                return
            length_hdr = self.headers.get("Content-Length")
            if length_hdr is None:
                self.send_json({"ok": False, "error": "缺少 Content-Length"}, HTTPStatus.LENGTH_REQUIRED)
                return
            try:
                self._body_len = int(length_hdr)
            except ValueError:
                self.send_json({"ok": False, "error": "Content-Length 无效"}, HTTPStatus.BAD_REQUEST)
                return
            if self._body_len < 0:
                self.send_json({"ok": False, "error": "Content-Length 无效"}, HTTPStatus.BAD_REQUEST)
                return
            if self._body_len > MAX_BODY_BYTES:
                self.send_json({"ok": False, "error": f"请求体超过 {MAX_BODY_BYTES} 字节"},
                               HTTPStatus.REQUEST_ENTITY_TOO_LARGE)
                return
            try:
                if self.path == "/api/mode":
                    d = self.read_json()
                    requested = "teleop" if d.get("mode") == "teleop" else "locked"
                    message = node.set_mode(d.get("mode", "locked"))
                    lock = getattr(node, "lock", None)
                    if hasattr(lock, "__enter__"):
                        with lock:
                            cur_mode = node.mode
                    else:
                        cur_mode = node.mode
                    self.send_json({"mode": cur_mode, "message": message, "ok": cur_mode == requested})
                elif self.path == "/api/cmd":
                    d = self.read_json()
                    node.set_cmd(d.get("vx", 0.0), d.get("wz", 0.0))
                    self.send_json({"ok": True})
                elif self.path == "/api/estop":
                    self.read_json()
                    node.estop()
                    self.send_json({"ok": True, "mode": "locked"})
                elif self.path == "/api/nav_goal":
                    d = self.read_json()
                    ok, err = node.send_nav_goal(d.get("x"), d.get("y"), d.get("yaw", 0.0))
                    status = HTTPStatus.TOO_MANY_REQUESTS if (not ok and err == NAV_GOAL_BUSY_MSG) else HTTPStatus.OK
                    self.send_json({"ok": ok, "error": err}, status)
                elif self.path == "/api/initialpose":
                    d = self.read_json()
                    ok, err, pose = node.send_initial_pose(d.get("x"), d.get("y"), d.get("yaw", 0.0))
                    if ok:
                        self.send_json({"ok": True, "pose": pose})
                    else:
                        status = (HTTPStatus.CONFLICT
                                  if err.startswith(INITIALPOSE_NOT_LOCKED_PREFIX)
                                  else HTTPStatus.BAD_REQUEST)
                        self.send_json({"ok": False, "error": err}, status)
                elif self.path == "/api/nav_cancel":
                    self.read_json()
                    node.cancel_nav()
                    self.send_json({"ok": True})
                elif self.path == "/api/clear_trail":
                    self.read_json()
                    with node.lock:
                        node.trail.clear()
                    self.send_json({"ok": True})
                elif self.path == "/api/save_map":
                    self.read_json()
                    maps_dir = Path.home() / "fishbot_maps"
                    maps_dir.mkdir(parents=True, exist_ok=True)
                    target = str(maps_dir / time.strftime("room_%Y%m%d_%H%M%S"))
                    cmd = (
                        "source /opt/ros/lyrical/setup.bash && export ROS_DOMAIN_ID=0 && "
                        f"/opt/ros/lyrical/lib/nav2_map_server/map_saver_cli -f '{target}' "
                        "--ros-args -p save_map_timeout:=10.0"
                    )
                    proc = subprocess.run(["bash", "-c", cmd], capture_output=True, text=True, timeout=15)
                    if proc.returncode == 0:
                        self.send_json({"ok": True, "path": target + ".yaml"})
                    else:
                        self.send_json({"ok": False, "error": proc.stderr[-200:] or "save failed"})
                else:
                    self.send_error(HTTPStatus.NOT_FOUND)
            except socket.timeout:
                self.send_json({"ok": False, "error": "读取请求体超时"}, HTTPStatus.REQUEST_TIMEOUT)
            except Exception as exc:  # noqa: BLE001 - 给前端返回可读错误
                self.send_json({"ok": False, "error": str(exc)}, HTTPStatus.BAD_REQUEST)

    return Handler
