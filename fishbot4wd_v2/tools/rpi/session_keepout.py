#!/usr/bin/env python3
"""按车“当前位姿”生成本次 SLAM 会话的台阶禁行带（Pi 上每次新开 SLAM 都要重做）。

禁行带画在 SLAM 的 map 坐标系里；新开一次 SLAM，map 坐标系以车当时的位置重新建立，
旧的 keepout_s4 就对不上台阶了。本工具读取 TF map->base_footprint，按“台阶相对车头的方向和距离”
在空白底图上画一个长方形禁行带，复用 tools/make_keepout_mask.py（S4 时同样的做法）。

用法（车已摆好、SLAM 已运行）：
  python3 session_keepout.py --bearing 0 --near 2.8 --far 6.5 --half-width 4.0
    --bearing  台阶相对车头的方向，度；0=正前方，180=正后方，90=左侧
    --near/--far  禁行带在该方向上的起止距离（m）；台阶约 3.5 m 时 near 取 2.8，留 0.7 m 余量
输出：~/fishbot4wd_v2/maps/keepout_session.yaml（+ .pgm、预览 png），打印路径。
"""
import argparse
import math
import subprocess
import sys
import time
from pathlib import Path

MAPS = Path.home() / "fishbot4wd_v2" / "maps"
TOOLS = Path(__file__).resolve().parents[1]


def write_blank(prefix, size=600, res=0.05, origin=-15.0):
    pgm, yml = prefix.with_suffix(".pgm"), prefix.with_suffix(".yaml")
    if pgm.exists() and yml.exists():
        return yml
    pgm.write_bytes(b"P5\n%d %d\n255\n" % (size, size) + bytes([254]) * (size * size))
    yml.write_text(f"image: {pgm.name}\nmode: trinary\nresolution: {res}\n"
                   f"origin: [{origin}, {origin}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
    return yml


def robot_pose(timeout=30.0):
    import rclpy
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener
    rclpy.init()
    node = rclpy.create_node("session_keepout")
    buf = Buffer()
    TransformListener(buf, node)
    end = time.time() + timeout
    try:
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
            try:
                t = buf.lookup_transform("map", "base_footprint", Time()).transform
                q = t.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                return t.translation.x, t.translation.y, yaw
            except Exception:  # noqa: BLE001 等 TF 就绪
                continue
        return None
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bearing", type=float, required=True)
    ap.add_argument("--near", type=float, default=2.8)
    ap.add_argument("--far", type=float, default=6.5)
    ap.add_argument("--half-width", type=float, default=4.0)
    ap.add_argument("--out", default=str(MAPS / "keepout_session"))
    a = ap.parse_args()
    if not (0.5 <= a.near < a.far <= 15 and 0.3 <= a.half_width <= 8):
        sys.exit("参数不合理：需 0.5 <= near < far <= 15，0.3 <= half-width <= 8")
    pose = robot_pose()
    if pose is None:
        sys.exit("30 s 内取不到 map->base_footprint（SLAM 和 EKF 在运行吗？）")
    x, y, yaw = pose
    MAPS.mkdir(parents=True, exist_ok=True)
    blank = write_blank(MAPS / "blank_pi")
    heading = math.degrees(yaw) + a.bearing
    cmd = [sys.executable, str(TOOLS / "make_keepout_mask.py"), "--map", str(blank), "--out", a.out,
           "--rect-local", f"{x:.3f}", f"{y:.3f}", f"{heading:.3f}", str(a.near), str(a.far),
           str(-a.half_width), str(a.half_width), "--preview", a.out + ".png"]
    print("车位姿 map(%.3f, %.3f, %.1f°)；禁行带方向 %.1f°，%.1f~%.1f m，左右 ±%.1f m"
          % (x, y, math.degrees(yaw), heading, a.near, a.far, a.half_width))
    subprocess.run(cmd, check=True)
    print(a.out + ".yaml")


if __name__ == "__main__":
    main()
