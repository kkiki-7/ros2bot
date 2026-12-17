#!/usr/bin/env python3
"""经 USB 串口把 FishBot 运控板 / 雷达板改连新 Wi-Fi，并指向新的上位机地址。

用法（在 VM 上，板子用 USB 接到 VM，雷达板需先拨到 FLASH 档）：
    /usr/bin/python3 set_board_wifi.py --ssid TP-LINK_5B0F --server 192.168.50.200
    （先只读查看：加 --dry-run）

- Wi-Fi 密码通过 getpass 由用户本人在终端输入，不回显、不写日志、不出现在命令行参数里。
- 自动识别板子类型：运控板写 udpserver_ip，雷达板写 server_ip。
- 读出的配置中 wifi_pswd 一律打码显示。
- 写入后回读校验，全部一致才执行 $command=restart。
"""
import argparse
import getpass
import sys
import time

import serial

MASK_KEYS = {"wifi_pswd"}


def ask_secret(prompt):
    """读一次不回显的输入。Windows 终端经 ssh 回车会多出一个换行，
    所以提问前先清空终端输入缓冲，并忽略空输入（重新提问）。"""
    while True:
        try:
            import termios
            with open("/dev/tty") as tty:
                termios.tcflush(tty, termios.TCIFLUSH)
        except Exception:
            pass
        value = getpass.getpass(prompt).strip("\r\n")
        if value:
            return value
        print("（没有收到输入，请重新输入）")


def open_port(dev, baud):
    port = serial.Serial()
    port.port, port.baudrate, port.timeout = dev, baud, 0.3
    port.dtr = False  # 避免打开 CH340 时复位板子
    port.rts = False
    port.open()
    time.sleep(3.0)  # 打开串口可能复位板子；雷达板约 2 s 才启动完，过早发的命令会丢
    port.read(65536)
    port.reset_input_buffer()
    return port


def command(port, line, wait=1.5):
    port.reset_input_buffer()
    port.write((line + "\n").encode("utf-8"))
    port.flush()
    end, buf = time.time() + wait, b""
    while time.time() < end:
        chunk = port.read(4096)
        if chunk:
            buf += chunk
            end = max(end, time.time() + 0.3)
    return buf.decode("utf-8", "replace")


def parse(text):
    cfg = {}
    for raw in text.splitlines():
        raw = raw.strip()
        if raw.startswith("$") and "=" in raw:
            k, v = raw[1:].split("=", 1)
            cfg[k.strip()] = v.strip()
    return cfg


def read_config(port):
    for _ in range(3):  # 第一次常因缓冲残留返回 error parse
        cfg = parse(command(port, "$command=read_config", wait=2.5))
        if "board" in cfg or "wifi_ssid" in cfg:
            return cfg
        time.sleep(0.5)
    return {}


def show(cfg, keys):
    for k in keys:
        if k in cfg:
            v = "******" if k in MASK_KEYS and cfg[k] else cfg[k]
            print(f"    {k} = {v}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dev", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--ssid", required=True)
    ap.add_argument("--server", required=True, help="上位机(VM)在新网段的固定 IP")
    ap.add_argument("--dry-run", action="store_true", help="只读取并显示当前配置")
    a = ap.parse_args()

    try:
        port = open_port(a.dev, a.baud)
    except serial.SerialException as exc:
        sys.exit(f"打不开串口 {a.dev}：{exc}\n请确认 USB 已接到虚拟机（VMware 菜单 → 可移动设备 → 连接）。")

    cfg = read_config(port)
    if not cfg:
        sys.exit("读不到配置。雷达板请先拨到 FLASH/配置档；运控板请检查波特率（可试 --baud 921600）。")
    is_laser = "server_ip" in cfg or cfg.get("board", "").startswith("laser")
    ip_key = "server_ip" if is_laser else "udpserver_ip"
    kind = "雷达转接板" if is_laser else "运控板"
    print(f"识别为：{kind}（board={cfg.get('board', '?')}）当前配置：")
    show(cfg, ["wifi_ssid", "wifi_pswd", ip_key, "server_port", "udpserver_port", "board", "version"])
    if a.dry_run:
        return

    pswd = ask_secret(f"请输入 Wi-Fi「{a.ssid}」的密码（输入时不显示）：")
    if pswd != ask_secret("再输入一次确认："):
        sys.exit("两次密码不一致或为空，未做任何修改。")

    for key, value in (("wifi_ssid", a.ssid), ("wifi_pswd", pswd), (ip_key, a.server)):
        reply = command(port, f"${key}={value}")
        ok = "ok" in reply.lower()
        print(f"  写入 {key}: {'ok' if ok else '未确认（稍后以回读为准）'}")
    pswd_check = pswd
    pswd = None

    new = read_config(port)
    checks = {"wifi_ssid": a.ssid, ip_key: a.server, "wifi_pswd": pswd_check}
    bad = [k for k, v in checks.items() if new.get(k) != v]
    pswd_check = None
    print("回读校验：")
    show(new, ["wifi_ssid", "wifi_pswd", ip_key])
    if bad:
        hint = ("\n雷达板很可能还在 RUN 档：RUN 档只会在开机时打印配置、不接受写入。"
                "请把雷达板拨到 FLASH/配置档并重新上电后再运行本脚本。") if is_laser else ""
        sys.exit(f"回读不一致：{bad}，未重启，板子配置保持原样。{hint}")

    command(port, "$command=restart", wait=0.5)
    port.close()
    print(f"✅ {kind} 已改配并重启。" + ("请把雷达板拨回 RUN 档再上电/复位！" if is_laser else ""))


if __name__ == "__main__":
    main()
