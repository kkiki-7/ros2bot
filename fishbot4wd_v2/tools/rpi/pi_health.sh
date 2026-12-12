#!/usr/bin/env bash
# 树莓派 L3 静止体检（只读，不发任何速度）：话题频率、CPU 占用/温度/降频、内存、门控状态。
#   bash pi_health.sh            # 采样约 30 s
set -uo pipefail
set +u; source /opt/ros/lyrical/setup.bash; source "$HOME/fishbot_ws/install/setup.bash"; set -u
export ROS_DOMAIN_ID=0
PASS=0; FAIL=0
judge() { if eval "$2"; then echo "  [OK]   $1"; PASS=$((PASS+1)); else echo "  [FAIL] $1"; FAIL=$((FAIL+1)); fi; }

hz() {  # hz <话题> -> 平均频率（无数据输出 0）
  timeout 8 ros2 topic hz "$1" 2>/dev/null | awk '/average rate/{r=$3} END{print (r==""?0:r)}'
}
echo "== 话题频率（各约 8 s）"
for spec in "/scan 9" "/odom 18" "/imu 18" "/odometry/filtered 25"; do
  set -- $spec; r=$(hz "$1"); judge "$1 = ${r} Hz（要求 ≥ $2）" "awk 'BEGIN{exit !($r >= $2)}'"
done

echo "== 硬件"
if [[ -r /sys/class/thermal/thermal_zone0/temp ]]; then
  temp=$(( $(cat /sys/class/thermal/thermal_zone0/temp) / 1000 ))
  judge "CPU 温度 ${temp} °C（要求 < 75）" "(( temp < 75 ))"
else
  echo "  [--]   读不到 CPU 温度（非树莓派？跳过）"
fi
thr=""
for f in /sys/devices/platform/soc/soc:firmware/get_throttled /sys/devices/platform/soc/*firmware*/get_throttled; do
  [[ -r $f ]] && { thr=$(cat "$f"); break; }
done
[[ -z $thr ]] && command -v vcgencmd >/dev/null && thr=$(vcgencmd get_throttled | cut -d= -f2)
if [[ -n $thr ]]; then
  judge "降频/欠压标志 $thr（要求 0 或 0x0；0x50000 表示曾经欠压，查电源）" "[[ $thr == 0 || $thr == 0x0 ]]"
else
  echo "  [--]   读不到降频标志（跳过）"
fi
read -r l1 _ < /proc/loadavg
judge "1 分钟负载 $l1（4 核，要求 < 3.5）" "awk 'BEGIN{exit !($l1 < 3.5)}'"
cpu=$(top -bn2 -d1 | awk '/^%Cpu/{i=$8} END{printf "%.0f", 100-i}')
judge "CPU 占用 ${cpu}%（要求 < 85）" "(( cpu < 85 ))"
avail=$(awk '/MemAvailable/{print int($2/1024)}' /proc/meminfo)
judge "可用内存 ${avail} MB（要求 > 500）" "(( avail > 500 ))"
echo "  占用前 5 的进程："; ps -eo pcpu,rss,comm --sort=-pcpu | head -6 | sed 's/^/    /'

echo "== 安全状态"
gate_locked=0
timeout 5 ros2 topic echo --once /autonomy/gate_status 2>/dev/null | head -1 | grep -q '"enabled": false' && gate_locked=1
judge "门控锁死（enabled=false）" "(( gate_locked == 1 ))"
pubs=$(ros2 topic info /cmd_vel 2>/dev/null | awk '/Publisher count/{print $3}')
judge "/cmd_vel 发布者只有门控（${pubs:-?} 个，要求 ≤ 1）" "[[ -n '$pubs' ]] && (( pubs <= 1 ))"
echo "== 体检结束：通过 $PASS 项，失败 $FAIL 项"
exit $(( FAIL > 0 ))
