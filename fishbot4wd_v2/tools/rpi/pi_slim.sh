#!/usr/bin/env bash
# 树莓派系统瘦身（2026-12-15 性能方案 P6）：关掉小车用不到的后台服务，限制日志体积。
#   pi_slim.sh            只检查，列出会关掉什么、各占多少内存（默认，不改系统）
#   pi_slim.sh --apply    关闭并记录（需要 NOPASSWD sudo）
#   pi_slim.sh --undo     按记录恢复
# 不动：ssh、网络（netplan/cloud-init 生成的 Wi-Fi 配置）、docker、校时服务、Wi-Fi 省电关闭服务。
set -euo pipefail

RECORD=/var/lib/fishbot-slim.list
JOURNAL_CONF=/etc/systemd/journald.conf.d/90-fishbot-slim.conf
# 单元名 | 用途说明（为什么小车用不到）
UNITS=(
  "snapd.service|snap 商店守护进程（ROS、docker 都是 apt 装的）"
  "snapd.socket|snapd 的按需唤醒入口"
  "snapd.seeded.service|snap 首次初始化"
  "ModemManager.service|蜂窝调制解调器管理（车上没有 4G 模块）"
  "multipathd.service|多路径存储（服务器 SAN 用）"
  "multipathd.socket|multipathd 的按需唤醒入口"
  "udisks2.service|桌面自动挂载 U 盘"
  "bluetooth.service|蓝牙（小车不用）"
  "hciuart.service|树莓派蓝牙串口"
  "packagekit.service|图形化软件更新后端"
  "fwupd.service|固件更新守护进程"
  "apport.service|崩溃报告收集"
  "unattended-upgrades.service|自动安全更新（定时器已关，这里关服务本身）"
)

unit_exists() { systemctl list-unit-files --no-legend "$1" 2>/dev/null | grep -q "^$1"; }
unit_mem() {  # 当前常驻内存（MB），没运行输出 -
  local m; m=$(systemctl show -p MemoryCurrent --value "$1" 2>/dev/null || true)
  [[ $m =~ ^[0-9]+$ ]] && echo $((m / 1048576)) || echo "-"
}

check() {
  echo "== 可关闭的服务（状态 / 内存 MB）"
  local spec u why
  for spec in "${UNITS[@]}"; do
    u=${spec%%|*}; why=${spec#*|}
    unit_exists "$u" || continue
    printf "  %-30s %-9s %-9s %4s  %s\n" "$u" "$(systemctl is-enabled "$u" 2>/dev/null || true)" \
      "$(systemctl is-active "$u" 2>/dev/null || true)" "$(unit_mem "$u")" "$why"
  done
  if command -v snap >/dev/null && snap list >/dev/null 2>&1; then
    echo "== 已装的 snap（关 snapd 后它们不能用）"; snap list | sed 's/^/  /'
  fi
  echo "== CPU 调速器：$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor 2>/dev/null || echo 未知)"
  echo "== 日志占用：$(journalctl --disk-usage 2>/dev/null | grep -o '[0-9.]*[KMG]' | tail -1 || echo 未知)"
  free -m | sed 's/^/  /'
}

apply() {
  sudo -n true 2>/dev/null || { echo "需要免密 sudo"; exit 1; }
  if command -v snap >/dev/null; then
    local extra; extra=$(snap list 2>/dev/null | awk 'NR>1 && $1!~/^(core[0-9]*|snapd|bare|lxd)$/{print $1}' || true)
    if [[ -n $extra ]]; then echo "!! 有在用的 snap：$extra；为安全起见不关 snapd（其余照关）"; fi
  fi
  sudo touch "$RECORD"
  local spec u
  for spec in "${UNITS[@]}"; do
    u=${spec%%|*}
    unit_exists "$u" || continue
    if [[ $u == snapd* && -n ${extra:-} ]]; then continue; fi
    [[ $(systemctl is-enabled "$u" 2>/dev/null || true) =~ ^(enabled|static|indirect)$ ]] || \
      [[ $(systemctl is-active "$u" 2>/dev/null || true) == active ]] || continue
    grep -qx "$u" "$RECORD" || echo "$u" | sudo tee -a "$RECORD" >/dev/null
    sudo systemctl disable --now "$u" >/dev/null 2>&1 || sudo systemctl stop "$u" >/dev/null 2>&1 || true
    sudo systemctl mask "$u" >/dev/null 2>&1 || true
    echo "  已关闭 $u"
  done
  # 日志持久保存但封顶，减少 SD 卡写入与占用
  sudo mkdir -p "$(dirname "$JOURNAL_CONF")"
  printf '[Journal]\nSystemMaxUse=64M\nRuntimeMaxUse=32M\n' | sudo tee "$JOURNAL_CONF" >/dev/null
  sudo systemctl restart systemd-journald
  echo "  journald 上限 64 MB"
  check
}

undo() {
  sudo -n true 2>/dev/null || { echo "需要免密 sudo"; exit 1; }
  if [[ -f $RECORD ]]; then
    local u
    while read -r u; do
      [[ -n $u ]] || continue
      sudo systemctl unmask "$u" >/dev/null 2>&1 || true
      sudo systemctl enable "$u" >/dev/null 2>&1 || true
      echo "  已恢复 $u（下次开机生效，或手动 systemctl start）"
    done <"$RECORD"
    sudo rm -f "$RECORD"
  fi
  sudo rm -f "$JOURNAL_CONF" && sudo systemctl restart systemd-journald
  echo "  journald 上限已撤销"
}

case "${1:-}" in
  "") check ;;
  --apply) apply ;;
  --undo) undo ;;
  *) echo "用法：$0 [--apply|--undo]"; exit 2 ;;
esac
