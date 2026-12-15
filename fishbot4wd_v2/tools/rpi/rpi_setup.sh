#!/usr/bin/env bash
# 树莓派 4B 一次性环境安装（Ubuntu Server 26.04 arm64 + ROS 2 Lyrical ros-base）。
# 在 Pi 上由用户本人运行（会提示输入 sudo 密码，脚本不保存、不打印任何密码）：
#   bash rpi_setup.sh                     # 安装 ROS、Nav2 组件、SLAM、EKF、Docker、micro-ROS agent 镜像
#   bash rpi_setup.sh --check             # 只做自检，不安装
#   bash rpi_setup.sh --static-ip 192.168.50.200/24 [192.168.50.118/24 ...]
#                                         # 给 Wi-Fi 网卡追加板子目标地址（开机自动生效）；先确认 VM 已关
# 参考：docs.ros.org Lyrical Ubuntu 安装（deb 包）；micro-ROS agent 官方 Docker 镜像 jazzy（含 arm64）。
set -euo pipefail

ROS_DISTRO=lyrical
AGENT_IMAGE=microros/micro-ros-agent:jazzy
WIFI_DEV="${FISHBOT_WIFI_DEV:-wlan0}"
PKGS=(
  ros-$ROS_DISTRO-ros-base
  ros-dev-tools
  ros-$ROS_DISTRO-nav2-controller
  ros-$ROS_DISTRO-nav2-planner
  ros-$ROS_DISTRO-nav2-bt-navigator
  ros-$ROS_DISTRO-nav2-lifecycle-manager
  ros-$ROS_DISTRO-nav2-map-server
  ros-$ROS_DISTRO-nav2-costmap-2d
  ros-$ROS_DISTRO-nav2-msgs
  ros-$ROS_DISTRO-nav2-theta-star-planner
  ros-$ROS_DISTRO-nav2-navfn-planner
  ros-$ROS_DISTRO-nav2-regulated-pure-pursuit-controller
  ros-$ROS_DISTRO-nav2-amcl
  ros-$ROS_DISTRO-slam-toolbox
  ros-$ROS_DISTRO-robot-localization
  ros-$ROS_DISTRO-robot-state-publisher
  ros-$ROS_DISTRO-tf2-ros
  python3-numpy python3-yaml python3-serial python3-pil python3-pytest
  docker.io
)
# 运行时必须能找到的 ROS 包（与 VM 实际用到的一一对应）
NEED_ROS=(nav2_controller nav2_planner nav2_bt_navigator nav2_lifecycle_manager nav2_map_server
          nav2_costmap_2d nav2_theta_star_planner nav2_regulated_pure_pursuit_controller
          nav2_amcl slam_toolbox robot_localization robot_state_publisher tf2_ros)

ok()   { echo "  [OK]   $*"; }
bad()  { echo "  [FAIL] $*"; FAILS=$((FAILS+1)); }

check() {
  FAILS=0
  echo "== 自检"
  [[ "$(uname -m)" == aarch64 ]] && ok "64 位 arm64" || bad "不是 aarch64（$(uname -m)），请用 64 位系统"
  . /etc/os-release
  [[ "${VERSION_ID:-}" == 26.04 ]] && ok "Ubuntu ${VERSION_ID}" || bad "系统是 ${PRETTY_NAME:-未知}，需要 Ubuntu 26.04"
  local mem_mb; mem_mb=$(awk '/MemTotal/{print int($2/1024)}' /proc/meminfo)
  (( mem_mb >= 3500 )) && ok "内存 ${mem_mb} MB" || bad "内存 ${mem_mb} MB，建议 4 GB 以上"
  local free_gb; free_gb=$(df -BG --output=avail "$HOME" | tail -1 | tr -dc 0-9)
  (( free_gb >= 5 )) && ok "剩余空间 ${free_gb} GB" || bad "剩余空间 ${free_gb} GB 不足 5 GB"
  if [[ -f /opt/ros/$ROS_DISTRO/setup.bash ]]; then
    set +u; source /opt/ros/$ROS_DISTRO/setup.bash; set -u
    for p in "${NEED_ROS[@]}"; do
      ros2 pkg prefix "$p" >/dev/null 2>&1 && ok "ROS 包 $p" || bad "缺 ROS 包 $p"
    done
  else
    bad "未安装 ROS 2 $ROS_DISTRO"
  fi
  for m in numpy yaml serial PIL pytest; do
    /usr/bin/python3 -c "import $m" 2>/dev/null && ok "python3 $m" || bad "缺 python3 $m"
  done
  if [[ $(cat "$HOME/.fishbot/agent_mode" 2>/dev/null) == native ]]; then
    # 2026-12-15 性能方案 P7：agent 原生运行，docker 守护进程已停用（镜像仍在，可回退）
    local agent_help; agent_help=$(bash "$(dirname "${BASH_SOURCE[0]}")/agent_native.sh" check 2>&1 || true)
    if [[ $agent_help == *Usage* ]]; then  # --help 本身返回 1，只看输出
      ok "agent 原生模式（~/.fishbot/agent）"
    else
      bad "agent 原生模式不可用（重新 agent_native.sh extract，或删 ~/.fishbot/agent_mode 回到 docker）"
    fi
  elif command -v docker >/dev/null; then
    if docker image inspect "$AGENT_IMAGE" >/dev/null 2>&1 || sudo -n docker image inspect "$AGENT_IMAGE" >/dev/null 2>&1; then
      ok "agent 镜像 $AGENT_IMAGE"
    else
      bad "缺 agent 镜像 $AGENT_IMAGE"
    fi
  else
    bad "未安装 docker"
  fi
  echo "== 自检结束：失败 $FAILS 项"
  return $FAILS
}

http_time() {  # Pi 无电池时钟；有些网络（代理 fake-ip）NTP 不通：开机用 HTTP Date 头校时
  sudo tee /usr/local/sbin/fishbot-httptime.sh >/dev/null <<'SH'
#!/bin/bash
for i in $(seq 1 30); do
  chronyc tracking 2>/dev/null | grep -q "Leap status *: Normal" && exit 0
  for u in http://www.baidu.com http://ports.ubuntu.com; do
    d=$(curl -sI --max-time 5 "$u" | grep -i '^date:' | cut -d' ' -f2- | tr -d '\r')
    [ -n "$d" ] && date -u -s "$d" >/dev/null && { echo "HTTP 校时：$d"; exit 0; }
  done
  sleep 5
done
exit 1
SH
  sudo chmod 755 /usr/local/sbin/fishbot-httptime.sh
  sudo tee /etc/systemd/system/fishbot-httptime.service >/dev/null <<'UNIT'
[Unit]
Description=FishBot: set clock from HTTP Date header (NTP blocked on this network)
After=network-online.target
Wants=network-online.target

[Service]
Type=oneshot
ExecStart=/usr/local/sbin/fishbot-httptime.sh

[Install]
WantedBy=multi-user.target
UNIT
  sudo systemctl daemon-reload
  sudo systemctl enable --now fishbot-httptime.service
}

no_auto_upgrade() {
  # 车载电脑不做后台自动更新：运行中自动更新曾把负载拉到 12（4 核），并可能重启服务。需要时手动 apt upgrade。
  sudo systemctl disable --now apt-daily.timer apt-daily-upgrade.timer >/dev/null 2>&1 || true
  printf 'APT::Periodic::Update-Package-Lists "0";\nAPT::Periodic::Unattended-Upgrade "0";\n' \
    | sudo tee /etc/apt/apt.conf.d/20auto-upgrades >/dev/null
  echo "   已关闭自动更新（apt-daily 定时器 + unattended-upgrades）"
}

install_all() {
  no_auto_upgrade
  echo "== 0/4 校时（时间不准会导致 apt 校验失败）"
  http_time
  echo "== 1/4 基础软件源"
  sudo apt-get -o DPkg::Lock::Timeout=900 update
  sudo apt-get -o DPkg::Lock::Timeout=900 install -y software-properties-common curl ca-certificates iw
  sudo add-apt-repository -y universe
  echo "== 2/4 ROS 2 软件源（官方 ros2-apt-source 包）"
  if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
    local ver codename
    ver=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
          | grep -F '"tag_name"' | awk -F'"' '{print $4}')
    codename=$(. /etc/os-release && echo "${UBUNTU_CODENAME:-$VERSION_CODENAME}")
    [[ -n "$ver" ]] || { echo "取不到 ros-apt-source 版本号（检查网络）"; exit 1; }
    curl -fL -o /tmp/ros2-apt-source.deb \
      "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.${codename}_all.deb"
    sudo dpkg -i /tmp/ros2-apt-source.deb
  fi
  # 国内网络下 packages.ros.org 常超时：设置 ROS_APT_MIRROR 改用镜像（签名密钥不变）
  # 例：ROS_APT_MIRROR=https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu
  if [[ -n "${ROS_APT_MIRROR:-}" && -f /etc/apt/sources.list.d/ros2.sources ]]; then
    sudo sed -i -e "s#^URIs:.*#URIs: ${ROS_APT_MIRROR}#" -e "s#^Types:.*#Types: deb#" /etc/apt/sources.list.d/ros2.sources
    echo "   ROS 源已改为镜像：${ROS_APT_MIRROR}"
  fi
  echo "== 3/4 安装 ROS 2 $ROS_DISTRO ros-base 与所需组件（不装 RViz）"
  sudo apt-get -o DPkg::Lock::Timeout=900 update
  sudo apt-get -o DPkg::Lock::Timeout=900 install -y --no-install-recommends "${PKGS[@]}"
  grep -q "/opt/ros/$ROS_DISTRO/setup.bash" "$HOME/.bashrc" || \
    echo "source /opt/ros/$ROS_DISTRO/setup.bash" >> "$HOME/.bashrc"
  grep -q "ROS_DOMAIN_ID=0" "$HOME/.bashrc" || echo "export ROS_DOMAIN_ID=0" >> "$HOME/.bashrc"
  echo "== 4/4 Docker 与 micro-ROS agent 镜像"
  sudo systemctl enable --now docker
  sudo usermod -aG docker "$USER"
  sudo docker pull "$AGENT_IMAGE"
  mkdir -p "$HOME/fishbot_ws/src" "$HOME/ydlidar_ws/src" "$HOME/fishbot4wd_v2/tools" "$HOME/fishbot4wd_v2/maps" "$HOME/fishbot_maps"
}

static_ip() {
  (( $# >= 1 )) || { echo "用法：--static-ip 地址/24 [地址/24 ...]"; exit 2; }
  ip link show "$WIFI_DEV" >/dev/null || { echo "找不到网卡 $WIFI_DEV（可用 FISHBOT_WIFI_DEV=... 指定）"; exit 1; }
  for a in "$@"; do
    [[ "$a" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+/[0-9]+$ ]] || { echo "地址格式不对：$a"; exit 2; }
    local ip=${a%/*}
    if ! ip -4 addr show "$WIFI_DEV" | grep -q " $ip/" && ping -c1 -W1 "$ip" >/dev/null 2>&1; then
      echo "中止：$ip 已被局域网里其他设备占用（VM 关了吗？）"; exit 1
    fi
  done
  # 用一个开机服务追加地址，不改 Imager 生成的 netplan，删除本服务即可回退
  local cmds=""
  for a in "$@"; do cmds+="ExecStart=-/usr/sbin/ip addr add $a dev $WIFI_DEV"$'\n'; done
  sudo tee /etc/systemd/system/fishbot-static-ip.service >/dev/null <<UNIT
[Unit]
Description=FishBot: board target addresses on $WIFI_DEV
After=network-online.target
Wants=network-online.target

[Service]
Type=oneshot
RemainAfterExit=yes
$cmds
[Install]
WantedBy=multi-user.target
UNIT
  sudo systemctl daemon-reload
  sudo systemctl enable --now fishbot-static-ip.service
  sudo systemctl restart fishbot-static-ip.service
  ip -br -4 addr show "$WIFI_DEV"
  echo "回退：sudo systemctl disable --now fishbot-static-ip && sudo rm /etc/systemd/system/fishbot-static-ip.service && 重启"
}

case "${1:-}" in
  --check) check ;;
  --static-ip) shift; static_ip "$@" ;;
  "") install_all; check || true; echo "提示：重新登录一次 SSH，docker 组权限才会生效" ;;
  *) echo "用法：bash rpi_setup.sh [--check | --static-ip 地址/24 ...]"; exit 2 ;;
esac
