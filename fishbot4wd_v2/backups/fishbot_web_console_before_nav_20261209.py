#!/usr/bin/env python3
"""FishBot Web Console: live SLAM map + real-time scan + safe teleop bridge."""
import base64
import json
import math
import subprocess
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener


HTML_PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>FishBot 实时建图与遥控上位机</title>
<style>
  :root {
    --bg: #0f172a;
    --panel: #1e293b;
    --border: #334155;
    --text: #f1f5f9;
    --muted: #94a3b8;
    --accent: #38bdf8;
    --green: #22c55e;
    --red: #ef4444;
    --amber: #f59e0b;
  }
  * { box-sizing: border-box; user-select: none; }
  body {
    margin: 0;
    background: var(--bg);
    color: var(--text);
    font-family: "Segoe UI", "Microsoft YaHei", sans-serif;
    display: flex;
    height: 100vh;
    overflow: hidden;
  }
  .map-pane {
    flex: 1;
    position: relative;
    background: #111827;
    display: flex;
    flex-direction: column;
  }
  .map-toolbar {
    position: absolute;
    top: 12px;
    left: 12px;
    right: 12px;
    display: flex;
    justify-content: space-between;
    align-items: center;
    pointer-events: none;
    z-index: 10;
  }
  .badge-group {
    display: flex;
    gap: 8px;
    pointer-events: auto;
  }
  .badge {
    background: rgba(15, 23, 42, 0.85);
    border: 1px solid var(--border);
    padding: 6px 10px;
    border-radius: 8px;
    font-size: 12px;
    backdrop-filter: blur(6px);
  }
  .btn-mini {
    background: rgba(30, 41, 59, 0.9);
    color: var(--text);
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 6px 10px;
    font-size: 12px;
    cursor: pointer;
  }
  .btn-mini:hover { border-color: var(--accent); }
  canvas {
    width: 100%;
    height: 100%;
    display: block;
    cursor: grab;
  }
  canvas:active { cursor: grabbing; }
  .side-pane {
    width: 340px;
    background: var(--panel);
    border-left: 1px solid var(--border);
    padding: 14px;
    display: flex;
    flex-direction: column;
    gap: 12px;
    overflow-y: auto;
  }
  h2 {
    margin: 0;
    font-size: 16px;
    display: flex;
    align-items: center;
    justify-content: space-between;
  }
  .card {
    background: rgba(15, 23, 42, 0.55);
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 10px 12px;
  }
  .card-title {
    font-size: 12px;
    color: var(--muted);
    margin-bottom: 8px;
    font-weight: 600;
  }
  .mode-row {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 8px;
  }
  .mode-btn {
    padding: 9px 8px;
    border-radius: 8px;
    border: 1px solid var(--border);
    background: #0f172a;
    color: var(--muted);
    font-size: 13px;
    font-weight: 600;
    cursor: pointer;
  }
  .mode-btn.active-locked {
    background: rgba(245, 158, 11, 0.18);
    border-color: var(--amber);
    color: #fde68a;
  }
  .mode-btn.active-teleop {
    background: rgba(34, 197, 94, 0.18);
    border-color: var(--green);
    color: #bbf7d0;
  }
  .estop {
    width: 100%;
    padding: 12px;
    border-radius: 10px;
    border: 2px solid #fca5a5;
    background: var(--red);
    color: #fff;
    font-size: 15px;
    font-weight: 700;
    cursor: pointer;
    letter-spacing: 0.5px;
  }
  .estop:active { transform: scale(0.98); }
  .dpad {
    display: grid;
    grid-template-columns: repeat(3, 1fr);
    gap: 8px;
  }
  .pad-btn {
    padding: 12px 4px;
    border-radius: 8px;
    border: 1px solid var(--border);
    background: #0f172a;
    color: var(--text);
    font-size: 13px;
    font-weight: 600;
    cursor: pointer;
    touch-action: none;
  }
  .pad-btn:hover { border-color: var(--accent); }
  .pad-btn.held {
    background: rgba(56, 189, 248, 0.25);
    border-color: var(--accent);
  }
  .pad-btn:disabled {
    opacity: 0.4;
    cursor: not-allowed;
  }
  .slider-row {
    display: flex;
    flex-direction: column;
    gap: 4px;
    margin-bottom: 8px;
    font-size: 12px;
  }
  .slider-head {
    display: flex;
    justify-content: space-between;
  }
  input[type="range"] { width: 100%; accent-color: var(--accent); }
  .kv-grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 6px 10px;
    font-size: 12px;
  }
  .kv-item { display: flex; justify-content: space-between; }
  .kv-k { color: var(--muted); }
  .kv-v { font-family: Consolas, monospace; color: var(--text); }
  .action-btn {
    width: 100%;
    padding: 9px;
    border-radius: 8px;
    border: 1px solid var(--border);
    background: #0ea5e9;
    color: #fff;
    font-weight: 600;
    font-size: 13px;
    cursor: pointer;
  }
  .action-btn:hover { background: #0284c7; }
  .hint {
    font-size: 11px;
    color: var(--muted);
    line-height: 1.45;
  }
</style>
</head>
<body>
  <div class="map-pane">
    <div class="map-toolbar">
      <div class="badge-group">
        <div class="badge" id="mapBadge">地图加载中...</div>
        <div class="badge" id="streamBadge">Odom: -- Hz | Scan: -- Hz</div>
      </div>
      <div class="badge-group">
        <button class="btn-mini" onclick="centerOnRobot()">🎯 居中跟随</button>
        <button class="btn-mini" onclick="resetZoom()">🔍 重置缩放</button>
      </div>
    </div>
    <canvas id="mapCanvas"></canvas>
  </div>

  <div class="side-pane">
    <h2>
      <span>🤖 FishBot 上位机</span>
      <span style="font-size:12px;color:var(--muted)" id="modeTag">安全锁定</span>
    </h2>

    <div class="card">
      <div class="card-title">控制模式（切至遥控将自动锁死自主导航）</div>
      <div class="mode-row">
        <button id="btnLocked" class="mode-btn active-locked" onclick="setMode('locked')">🔒 锁定观图</button>
        <button id="btnTeleop" class="mode-btn" onclick="setMode('teleop')">🕹️ 手动遥控</button>
      </div>
    </div>

    <button class="estop" onclick="sendEstop()">🛑 E-STOP 急停归零 (空格键)</button>

    <div class="card">
      <div class="card-title">遥控方向盘（按住移动 · 松手即停）</div>
      <div class="dpad" style="margin-bottom:10px;">
        <button class="pad-btn" data-vx="1" data-wz="1" id="btnQ">↖ Q 左前</button>
        <button class="pad-btn" data-vx="1" data-wz="0" id="btnW">▲ W 前进</button>
        <button class="pad-btn" data-vx="1" data-wz="-1" id="btnE">↗ E 右前</button>
        <button class="pad-btn" data-vx="0" data-wz="1" id="btnA">↺ A 左转</button>
        <button class="pad-btn" data-vx="0" data-wz="0" id="btnStop" onclick="sendZero()">⏹ 停止</button>
        <button class="pad-btn" data-vx="0" data-wz="-1" id="btnD">↻ D 右转</button>
        <div></div>
        <button class="pad-btn" data-vx="-1" data-wz="0" id="btnS">▼ S 后退</button>
        <div></div>
      </div>
      <div class="slider-row">
        <div class="slider-head"><span>线速度档位</span><span id="linVal">0.15 m/s</span></div>
        <input type="range" id="linSlider" min="0.05" max="0.25" step="0.01" value="0.15" oninput="updateSliders()" />
      </div>
      <div class="slider-row" style="margin-bottom:0;">
        <div class="slider-head"><span>角速度档位</span><span id="angVal">0.50 rad/s</span></div>
        <input type="range" id="angSlider" min="0.20" max="0.65" step="0.05" value="0.50" oninput="updateSliders()" />
      </div>
    </div>

    <div class="card">
      <div class="card-title">实时遥测</div>
      <div class="kv-grid">
        <div class="kv-item"><span class="kv-k">X:</span><span class="kv-v" id="poseX">--</span></div>
        <div class="kv-item"><span class="kv-k">Y:</span><span class="kv-v" id="poseY">--</span></div>
        <div class="kv-item"><span class="kv-k">Yaw:</span><span class="kv-v" id="poseYaw">--</span></div>
        <div class="kv-item"><span class="kv-k">门控:</span><span class="kv-v" id="gateState">--</span></div>
        <div class="kv-item"><span class="kv-k">实测vx:</span><span class="kv-v" id="odomVx">--</span></div>
        <div class="kv-item"><span class="kv-k">实测wz:</span><span class="kv-v" id="odomWz">--</span></div>
      </div>
    </div>

    <div class="card">
      <button class="action-btn" onclick="saveMap()">💾 保存当前扫描地图 (.yaml/.pgm)</button>
      <div class="hint" id="saveStatus" style="margin-top:6px;">保存路径：~/fishbot_maps/</div>
    </div>

    <div class="hint">
      快捷键：<b>W/A/S/D</b> 或方向键控制，<b>Q/E</b> 弧线转弯，<b>空格</b>急停。<br/>
      若同时使用自主探索，请保持“🔒 锁定观图”以免抢占 <code>/cmd_vel</code>。
    </div>
  </div>

<script>
const canvas = document.getElementById('mapCanvas');
const ctx = canvas.getContext('2d');
let mapData = null;
let mapImgCanvas = document.createElement('canvas');
let liveData = null;
let cam = { x: 0, y: 0, zoom: 60, follow: true };
let dragging = false;
let dragStart = { x: 0, y: 0 };
let currentMode = 'locked';
let heldInput = { vx: 0, wz: 0 };
let activeKeys = new Set();

function updateSliders() {
  document.getElementById('linVal').textContent = Number(document.getElementById('linSlider').value).toFixed(2) + ' m/s';
  document.getElementById('angVal').textContent = Number(document.getElementById('angSlider').value).toFixed(2) + ' rad/s';
}

function resizeCanvas() {
  canvas.width = canvas.clientWidth;
  canvas.height = canvas.clientHeight;
}
window.addEventListener('resize', resizeCanvas);
resizeCanvas();

canvas.addEventListener('wheel', (e) => {
  e.preventDefault();
  const factor = e.deltaY < 0 ? 1.15 : 0.87;
  cam.zoom = Math.max(15, Math.min(240, cam.zoom * factor));
});
canvas.addEventListener('mousedown', (e) => {
  dragging = true;
  cam.follow = false;
  dragStart = { x: e.clientX, y: e.clientY };
});
window.addEventListener('mousemove', (e) => {
  if (!dragging) return;
  const dx = e.clientX - dragStart.x;
  const dy = e.clientY - dragStart.y;
  dragStart = { x: e.clientX, y: e.clientY };
  cam.x -= dx / cam.zoom;
  cam.y += dy / cam.zoom;
});
window.addEventListener('mouseup', () => { dragging = false; });

function centerOnRobot() {
  cam.follow = true;
  if (liveData && liveData.robot) {
    cam.x = liveData.robot.x;
    cam.y = liveData.robot.y;
  }
}
function resetZoom() {
  cam.zoom = 60;
  centerOnRobot();
}

function worldToScreen(wx, wy) {
  return [
    canvas.width / 2 + (wx - cam.x) * cam.zoom,
    canvas.height / 2 - (wy - cam.y) * cam.zoom
  ];
}

function decodeBase64Bytes(b64) {
  const bin = atob(b64);
  const arr = new Int8Array(bin.length);
  for (let i = 0; i < bin.length; i++) {
    let v = bin.charCodeAt(i);
    arr[i] = v > 127 ? v - 256 : v;
  }
  return arr;
}

async function fetchMap() {
  try {
    const res = await fetch('/api/map');
    const d = await res.json();
    if (!d.has_map) return;
    mapData = d;
    mapImgCanvas.width = d.width;
    mapImgCanvas.height = d.height;
    const mctx = mapImgCanvas.getContext('2d');
    const img = mctx.createImageData(d.width, d.height);
    const cells = decodeBase64Bytes(d.cells_b64);
    for (let y = 0; y < d.height; y++) {
      for (let x = 0; x < d.width; x++) {
        const val = cells[y * d.width + x];
        // Flip Y for canvas top-down
        const py = d.height - 1 - y;
        const p = (py * d.width + x) * 4;
        if (val < 0) {
          img.data[p] = 51; img.data[p+1] = 65; img.data[p+2] = 85; img.data[p+3] = 255;
        } else if (val >= 50) {
          img.data[p] = 15; img.data[p+1] = 23; img.data[p+2] = 42; img.data[p+3] = 255;
        } else {
          img.data[p] = 241; img.data[p+1] = 245; img.data[p+2] = 249; img.data[p+3] = 255;
        }
      }
    }
    mctx.putImageData(img, 0, 0);
    document.getElementById('mapBadge').textContent =
      `地图 ${d.width}×${d.height} (${(d.width*d.resolution).toFixed(1)}×${(d.height*d.resolution).toFixed(1)}m) | 已知 ${d.known_cells} 格`;
  } catch (e) {}
}

async function fetchLive() {
  try {
    const res = await fetch('/api/live');
    liveData = await res.json();
    currentMode = liveData.mode;
    updateModeUI();
    document.getElementById('streamBadge').textContent =
      `Odom: ${liveData.odom_hz.toFixed(1)} Hz | Scan: ${liveData.scan_hz.toFixed(1)} Hz`;
    if (liveData.robot) {
      document.getElementById('poseX').textContent = liveData.robot.x.toFixed(3);
      document.getElementById('poseY').textContent = liveData.robot.y.toFixed(3);
      document.getElementById('poseYaw').textContent = (liveData.robot.yaw * 180 / Math.PI).toFixed(1) + '°';
      if (cam.follow) {
        cam.x = liveData.robot.x;
        cam.y = liveData.robot.y;
      }
    }
    document.getElementById('odomVx').textContent = liveData.odom_vx.toFixed(3);
    document.getElementById('odomWz').textContent = liveData.odom_wz.toFixed(3);
    document.getElementById('gateState').textContent = liveData.gate_enabled ? '自主放行' : '已锁死';
  } catch (e) {}
}

function draw() {
  ctx.fillStyle = '#0f172a';
  ctx.fillRect(0, 0, canvas.width, canvas.height);

  if (mapData) {
    const ox = mapData.origin[0];
    const oy = mapData.origin[1];
    const wMeters = mapData.width * mapData.resolution;
    const hMeters = mapData.height * mapData.resolution;
    const [sx, syTop] = worldToScreen(ox, oy + hMeters);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(mapImgCanvas, sx, syTop, wMeters * cam.zoom, hMeters * cam.zoom);
  }

  // Draw live laser scan points
  if (liveData && liveData.scan_world && liveData.scan_world.length) {
    ctx.fillStyle = '#ef4444';
    for (const pt of liveData.scan_world) {
      const [px, py] = worldToScreen(pt[0], pt[1]);
      ctx.fillRect(px - 2, py - 2, 4, 4);
    }
  }

  // Draw robot footprint & heading
  if (liveData && liveData.robot) {
    const [rx, ry] = worldToScreen(liveData.robot.x, liveData.robot.y);
    ctx.save();
    ctx.translate(rx, ry);
    ctx.rotate(-liveData.robot.yaw);
    const L = 0.28 * cam.zoom;
    const W = 0.185 * cam.zoom;
    ctx.fillStyle = 'rgba(37, 99, 235, 0.85)';
    ctx.strokeStyle = '#93c5fd';
    ctx.lineWidth = 2;
    ctx.fillRect(-L/2, -W/2, L, W);
    ctx.strokeRect(-L/2, -W/2, L, W);
    // Heading arrow
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(L * 0.7, 0);
    ctx.strokeStyle = '#fde047';
    ctx.lineWidth = 3;
    ctx.stroke();
    ctx.restore();
  }

  requestAnimationFrame(draw);
}
requestAnimationFrame(draw);
setInterval(fetchMap, 1000);
setInterval(fetchLive, 150);
fetchMap();
fetchLive();

function updateModeUI() {
  const bL = document.getElementById('btnLocked');
  const bT = document.getElementById('btnTeleop');
  const tag = document.getElementById('modeTag');
  const pads = document.querySelectorAll('.pad-btn');
  if (currentMode === 'teleop') {
    bL.className = 'mode-btn';
    bT.className = 'mode-btn active-teleop';
    tag.textContent = '🕹️ 遥控激活';
    tag.style.color = '#4ade80';
    pads.forEach(b => b.disabled = false);
  } else {
    bL.className = 'mode-btn active-locked';
    bT.className = 'mode-btn';
    tag.textContent = '🔒 安全锁定';
    tag.style.color = '#fbbf24';
    pads.forEach(b => b.disabled = true);
  }
}

async function setMode(m) {
  heldInput = { vx: 0, wz: 0 };
  const res = await fetch('/api/mode', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({ mode: m })
  });
  const d = await res.json();
  currentMode = d.mode;
  updateModeUI();
}

async function sendEstop() {
  heldInput = { vx: 0, wz: 0 };
  activeKeys.clear();
  document.querySelectorAll('.pad-btn').forEach(b => b.classList.remove('held'));
  await fetch('/api/estop', { method: 'POST' });
  currentMode = 'locked';
  updateModeUI();
}

async function sendZero() {
  heldInput = { vx: 0, wz: 0 };
  if (currentMode !== 'teleop') return;
  await fetch('/api/cmd', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({ vx: 0, wz: 0 })
  });
}

function sendCurrentCmd() {
  if (currentMode !== 'teleop') return;
  if (heldInput.vx === 0 && heldInput.wz === 0) return;
  const lin = Number(document.getElementById('linSlider').value);
  const ang = Number(document.getElementById('angSlider').value);
  fetch('/api/cmd', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({ vx: heldInput.vx * lin, wz: heldInput.wz * ang })
  }).catch(() => {});
}
setInterval(sendCurrentCmd, 100);

document.querySelectorAll('.pad-btn[data-vx]').forEach(btn => {
  if (btn.id === 'btnStop') return;
  const startHold = (e) => {
    e.preventDefault();
    if (currentMode !== 'teleop') return;
    heldInput = { vx: Number(btn.dataset.vx), wz: Number(btn.dataset.wz) };
    btn.classList.add('held');
    sendCurrentCmd();
  };
  const endHold = () => {
    btn.classList.remove('held');
    sendZero();
  };
  btn.addEventListener('pointerdown', startHold);
  btn.addEventListener('pointerup', endHold);
  btn.addEventListener('pointerleave', endHold);
  btn.addEventListener('pointercancel', endHold);
});

const keyMap = {
  'KeyW': {vx: 1, wz: 0, id: 'btnW'},
  'ArrowUp': {vx: 1, wz: 0, id: 'btnW'},
  'KeyS': {vx: -1, wz: 0, id: 'btnS'},
  'ArrowDown': {vx: -1, wz: 0, id: 'btnS'},
  'KeyA': {vx: 0, wz: 1, id: 'btnA'},
  'ArrowLeft': {vx: 0, wz: 1, id: 'btnA'},
  'KeyD': {vx: 0, wz: -1, id: 'btnD'},
  'ArrowRight': {vx: 0, wz: -1, id: 'btnD'},
  'KeyQ': {vx: 1, wz: 1, id: 'btnQ'},
  'KeyE': {vx: 1, wz: -1, id: 'btnE'},
};

function recomputeKeys() {
  let vx = 0, wz = 0;
  document.querySelectorAll('.pad-btn').forEach(b => b.classList.remove('held'));
  for (const k of activeKeys) {
    const m = keyMap[k];
    if (m) {
      vx += m.vx;
      wz += m.wz;
      document.getElementById(m.id)?.classList.add('held');
    }
  }
  heldInput = {
    vx: Math.max(-1, Math.min(1, vx)),
    wz: Math.max(-1, Math.min(1, wz))
  };
  if (heldInput.vx === 0 && heldInput.wz === 0) sendZero();
  else sendCurrentCmd();
}

window.addEventListener('keydown', (e) => {
  if (e.code === 'Space') {
    e.preventDefault();
    sendEstop();
    return;
  }
  if (currentMode !== 'teleop') return;
  if (keyMap[e.code] && !activeKeys.has(e.code)) {
    e.preventDefault();
    activeKeys.add(e.code);
    recomputeKeys();
  }
});
window.addEventListener('keyup', (e) => {
  if (activeKeys.has(e.code)) {
    activeKeys.delete(e.code);
    recomputeKeys();
  }
});
window.addEventListener('blur', () => {
  activeKeys.clear();
  sendZero();
});

async function saveMap() {
  const el = document.getElementById('saveStatus');
  el.textContent = '正在保存地图...';
  try {
    const res = await fetch('/api/save_map', { method: 'POST' });
    const d = await res.json();
    el.textContent = d.ok ? ('✅ 已保存: ' + d.path) : ('❌ 失败: ' + d.error);
  } catch (e) {
    el.textContent = '❌ 请求失败';
  }
}
</script>
</body>
</html>
"""


class FishbotWebConsole(Node):
    def __init__(self):
        super().__init__("fishbot_web_console")
        self.lock = threading.Lock()
        self.mode = "locked"
        self.cmd_vx = 0.0
        self.cmd_wz = 0.0
        self.last_cmd_time = 0.0

        self.latest_map = None
        self.latest_map_b64 = ""
        self.latest_map_known = 0
        self.latest_scan = None
        self.odom_times = []
        self.scan_times = []
        self.odom_vx = 0.0
        self.odom_wz = 0.0
        self.gate_enabled = False

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.cmd_pub = None
        self.explore_cli = self.create_client(SetBool, "/autonomy/explore")
        self.gate_cli = self.create_client(SetBool, "/autonomy/enable_motion")

        self.create_subscription(
            OccupancyGrid,
            "/map",
            self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(String, "/autonomy/gate_status", self.on_gate, 10)
        self.create_timer(0.05, self.teleop_tick)

    def on_map(self, msg):
        raw_bytes = bytes((v & 0xFF) for v in msg.data)
        b64 = base64.b64encode(raw_bytes).decode("ascii")
        known = sum(1 for v in msg.data if v >= 0)
        q = msg.info.origin.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self.lock:
            self.latest_map = {
                "width": int(msg.info.width),
                "height": int(msg.info.height),
                "resolution": float(msg.info.resolution),
                "origin": [float(msg.info.origin.position.x), float(msg.info.origin.position.y), float(yaw)],
            }
            self.latest_map_b64 = b64
            self.latest_map_known = known

    def on_scan(self, msg):
        now = time.monotonic()
        with self.lock:
            self.latest_scan = msg
            self.scan_times.append(now)
            self.scan_times = [t for t in self.scan_times if now - t <= 3.0]

    def on_odom(self, msg):
        now = time.monotonic()
        with self.lock:
            self.odom_vx = float(msg.twist.twist.linear.x)
            self.odom_wz = float(msg.twist.twist.angular.z)
            self.odom_times.append(now)
            self.odom_times = [t for t in self.odom_times if now - t <= 3.0]

    def on_gate(self, msg):
        try:
            d = json.loads(msg.data)
            with self.lock:
                self.gate_enabled = bool(d.get("enabled", False))
        except Exception:
            pass

    def disable_autonomy(self):
        if self.explore_cli.service_is_ready():
            self.explore_cli.call_async(SetBool.Request(data=False))
        if self.gate_cli.service_is_ready():
            self.gate_cli.call_async(SetBool.Request(data=False))

    def set_mode(self, mode):
        with self.lock:
            self.mode = "teleop" if mode == "teleop" else "locked"
            self.cmd_vx = 0.0
            self.cmd_wz = 0.0
        if self.mode == "teleop":
            self.disable_autonomy()
            if self.cmd_pub is None:
                self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        else:
            if self.cmd_pub is not None:
                self.cmd_pub.publish(Twist())
                self.destroy_publisher(self.cmd_pub)
                self.cmd_pub = None

    def set_cmd(self, vx, wz):
        vx = max(-0.25, min(0.25, float(vx)))
        wz = max(-0.80, min(0.80, float(wz)))
        with self.lock:
            if self.mode != "teleop":
                return
            self.cmd_vx = vx
            self.cmd_wz = wz
            self.last_cmd_time = time.monotonic()

    def estop(self):
        with self.lock:
            self.mode = "locked"
            self.cmd_vx = 0.0
            self.cmd_wz = 0.0
        self.disable_autonomy()
        if self.cmd_pub is not None:
            for _ in range(3):
                self.cmd_pub.publish(Twist())
            self.destroy_publisher(self.cmd_pub)
            self.cmd_pub = None

    def teleop_tick(self):
        now = time.monotonic()
        with self.lock:
            if self.mode != "teleop" or self.cmd_pub is None:
                return
            if now - self.last_cmd_time > 0.4:
                self.cmd_vx = 0.0
                self.cmd_wz = 0.0
            vx, wz = self.cmd_vx, self.cmd_wz
        msg = Twist()
        msg.linear.x = vx
        msg.angular.z = wz
        if self.cmd_pub is not None:
            self.cmd_pub.publish(msg)

    def get_map_payload(self):
        with self.lock:
            if self.latest_map is None:
                return {"has_map": False}
            return {
                "has_map": True,
                **self.latest_map,
                "known_cells": self.latest_map_known,
                "cells_b64": self.latest_map_b64,
            }

    def get_live_payload(self):
        now = time.monotonic()
        robot = None
        scan_world = []
        try:
            tf_map = self.buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            q = tf_map.transform.rotation
            ryaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            rx = float(tf_map.transform.translation.x)
            ry = float(tf_map.transform.translation.y)
            robot = {"x": rx, "y": ry, "yaw": ryaw}

            with self.lock:
                scan = self.latest_scan
            if scan is not None:
                try:
                    tf_laser = self.buffer.lookup_transform("map", scan.header.frame_id, rclpy.time.Time())
                    lq = tf_laser.transform.rotation
                    lyaw = math.atan2(2.0 * (lq.w * lq.z + lq.x * lq.y), 1.0 - 2.0 * (lq.y * lq.y + lq.z * lq.z))
                    lx = float(tf_laser.transform.translation.x)
                    ly = float(tf_laser.transform.translation.y)
                    for i in range(0, len(scan.ranges), 2):
                        r = scan.ranges[i]
                        if math.isfinite(r) and scan.range_min <= r <= scan.range_max:
                            ang = lyaw + scan.angle_min + i * scan.angle_increment
                            scan_world.append([round(lx + r * math.cos(ang), 3), round(ly + r * math.sin(ang), 3)])
                except TransformException:
                    pass
        except TransformException:
            pass

        with self.lock:
            odom_hz = (len(self.odom_times) - 1) / max(0.1, self.odom_times[-1] - self.odom_times[0]) if len(self.odom_times) > 1 and now - self.odom_times[-1] < 1.5 else 0.0
            scan_hz = (len(self.scan_times) - 1) / max(0.1, self.scan_times[-1] - self.scan_times[0]) if len(self.scan_times) > 1 and now - self.scan_times[-1] < 1.5 else 0.0
            return {
                "mode": self.mode,
                "robot": robot,
                "scan_world": scan_world,
                "odom_hz": odom_hz,
                "scan_hz": scan_hz,
                "odom_vx": self.odom_vx,
                "odom_wz": self.odom_wz,
                "gate_enabled": self.gate_enabled,
            }


def make_handler(node: FishbotWebConsole):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            return

        def send_json(self, obj, status=HTTPStatus.OK):
            body = json.dumps(obj).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def read_json(self):
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            return json.loads(raw.decode("utf-8"))

        def do_GET(self):
            if self.path == "/":
                body = HTML_PAGE.encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/api/map":
                self.send_json(node.get_map_payload())
            elif self.path == "/api/live":
                self.send_json(node.get_live_payload())
            else:
                self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self):
            try:
                if self.path == "/api/mode":
                    d = self.read_json()
                    node.set_mode(d.get("mode", "locked"))
                    self.send_json({"mode": node.mode})
                elif self.path == "/api/cmd":
                    d = self.read_json()
                    node.set_cmd(d.get("vx", 0.0), d.get("wz", 0.0))
                    self.send_json({"ok": True})
                elif self.path == "/api/estop":
                    node.estop()
                    self.send_json({"ok": True, "mode": "locked"})
                elif self.path == "/api/save_map":
                    maps_dir = Path.home() / "fishbot_maps"
                    maps_dir.mkdir(parents=True, exist_ok=True)
                    name = time.strftime("room_%Y%m%d_%H%M%S")
                    target = str(maps_dir / name)
                    cmd = (
                        f"source /opt/ros/lyrical/setup.bash && export ROS_DOMAIN_ID=0 && "
                        f"/opt/ros/lyrical/lib/nav2_map_server/map_saver_cli -f '{target}' --ros-args -p save_map_timeout:=10.0"
                    )
                    proc = subprocess.run(["bash", "-c", cmd], capture_output=True, text=True, timeout=15)
                    if proc.returncode == 0:
                        self.send_json({"ok": True, "path": target + ".yaml"})
                    else:
                        self.send_json({"ok": False, "error": proc.stderr[-200:] or "save failed"})
                else:
                    self.send_error(HTTPStatus.NOT_FOUND)
            except Exception as exc:
                self.send_json({"ok": False, "error": str(exc)}, HTTPStatus.BAD_REQUEST)

    return Handler


def main():
    rclpy.init()
    node = FishbotWebConsole()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    server = ThreadingHTTPServer(("0.0.0.0", 8080), make_handler(node))
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        node.estop()
        server.server_close()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
