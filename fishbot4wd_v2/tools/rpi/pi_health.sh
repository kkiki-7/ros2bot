#!/usr/bin/env bash
# 树莓派 L3 静止体检（只读，不发任何速度）：话题频率、CPU 占用/温度/降频、内存、门控状态。
#   bash pi_health.sh            # 采样约 30 s
set -uo pipefail
set +u; source /opt/ros/lyrical/setup.bash; source "$HOME/fishbot_ws/install/setup.bash"; set -u
export ROS_DOMAIN_ID=0
PASS=0; FAIL=0
judge() { if eval "$2"; then echo "  [OK]   $1"; PASS=$((PASS+1)); else echo "  [FAIL] $1"; FAIL=$((FAIL+1)); fi; }

# 先读负载和 CPU：后面的 ros2 命令行每个都是重量级 Python 进程，会把体检自己的开销算进负载
read -r l1 _ < /proc/loadavg
psi=$(awk -F"avg60=" '/^some/{split($2,a," "); print a[1]}' /proc/pressure/cpu 2>/dev/null)
cpu=$(top -bn2 -d1 | awk '/^%Cpu/{i=$8} END{printf "%.0f", 100-i}')

hz() {  # hz <话题> -> 平均频率（无数据输出 0）
  timeout -s INT -k 2 8 ros2 topic hz "$1" 2>/dev/null | awk '/average rate/{r=$3} END{print (r==""?0:r)}'
}
echo "== 话题频率（各约 8 s）"
for spec in "/scan 9" "/odom 18" "/imu 18" "/odometry/filtered 17"; do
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
# /dev/vcio 默认只有 root 可读：先普通用户试，再试 sudo -n；输出不是 throttled=0x.. 就当读不到
if [[ -z $thr ]] && command -v vcgencmd >/dev/null; then
  for c in "vcgencmd" "sudo -n vcgencmd"; do
    o=$($c get_throttled 2>/dev/null) || continue
    [[ $o =~ ^throttled=(0x[0-9a-fA-F]+)$ ]] && { thr=${BASH_REMATCH[1]}; break; }
  done
fi
if [[ -n $thr ]]; then
  judge "降频/欠压标志 $thr（要求 0 或 0x0；0x50000 表示曾经欠压，查电源）" "[[ $thr == 0 || $thr == 0x0 ]]"
else
  echo "  [--]   读不到降频标志（跳过）"
fi
# 2026-12-15：负载会被 SLAM/DDS 线程同时唤醒的瞬间抬高（CPU 只用 22% 时仍在 1.4~4.2 之间跳），
# 不再作为判据；改看内核 CPU 压力（PSI some avg60：近 60 s 有任务在排队等 CPU 的时间占比）
echo "  1 分钟负载 $l1（仅参考）"
judge "CPU 压力 ${psi:-?}%（近 60 s 有任务排队等 CPU 的时间占比，要求 < 30）" "awk 'BEGIN{exit !(\"${psi:-100}\" + 0 < 30)}'"
judge "CPU 占用 ${cpu}%（要求 < 85）" "(( cpu < 85 ))"
avail=$(awk '/MemAvailable/{print int($2/1024)}' /proc/meminfo)
judge "可用内存 ${avail} MB（要求 > 500）" "(( avail > 500 ))"
echo "  占用前 5 的进程："; ps -eo pcpu,rss,comm --sort=-pcpu | head -6 | sed 's/^/    /'

echo "== 安全状态"
gate_locked=0
# 系统忙时 ros2 命令行启动就要好几秒，给 15 s
timeout -s INT -k 2 15 ros2 topic echo --once /autonomy/gate_status 2>/dev/null | head -1 | grep -q '"enabled": false' && gate_locked=1
judge "门控锁死（enabled=false）" "(( gate_locked == 1 ))"
pubs=$(ros2 topic info /cmd_vel 2>/dev/null | awk '/Publisher count/{print $3}')
# 禁行带（防台阶跌落）在位：导航栈运行时，两个禁行带节点必须 active，且 /costmap_filter_info 有数据
if ros2 node list 2>/dev/null | grep -qx /planner_server; then
  ko=1
  for n in filter_mask_server costmap_filter_info_server; do
    timeout -s INT -k 2 10 ros2 lifecycle get /$n 2>/dev/null | grep -q '^active' || ko=0
  done
  timeout -s INT -k 2 10 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable \
    /costmap_filter_info >/dev/null 2>&1 || ko=0
  judge "禁行带在位（两个节点 active 且 /costmap_filter_info 有数据）" "(( ko == 1 ))"
else
  echo "  [--]   导航栈未运行，跳过禁行带检查"
fi
judge "/cmd_vel 发布者只有门控（${pubs:-?} 个，要求 ≤ 1）" "[[ -n '$pubs' ]] && (( pubs <= 1 ))"
echo "== 体检结束：通过 $PASS 项，失败 $FAIL 项"
exit $(( FAIL > 0 ))
