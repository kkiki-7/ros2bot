#!/usr/bin/env bash
# 给 VM 网卡追加一个固定地址（保留 DHCP 与原有 192.168.1.200），用于板子在新 Wi-Fi 下的目标地址。
# 用法（需 sudo）：sudo bash vm_add_ip.sh 192.168.50.200/24
set -e
ADDR="${1:-192.168.50.200/24}"
CON="netplan-ens33"
IP="${ADDR%/*}"
if ping -c1 -W1 "$IP" >/dev/null 2>&1 && ! ip -4 addr show ens33 | grep -q " $IP/"; then
  echo "ABORT: $IP 已被局域网其他设备占用"; exit 1
fi
nmcli connection modify "$CON" +ipv4.addresses "$ADDR"
nmcli device reapply ens33 || nmcli connection up "$CON"
sleep 2
ip -br -4 addr show ens33
ip -4 addr show ens33 | grep -q " $IP/" && echo "SUCCESS: ens33 已挂载 $ADDR" || { echo "FAILED"; exit 1; }
