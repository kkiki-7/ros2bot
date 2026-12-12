#!/usr/bin/env bash
# 在 Windows 主机的 Git Bash 里运行：把工程同步到树莓派并编译、跑单测。
#   bash tools/rpi/deploy_from_host.sh <pi_user>@<pi_ip>          # 同步 + 编译 + 单测
#   bash tools/rpi/deploy_from_host.sh <pi_user>@<pi_ip> --no-test
# 目录布局与 VM 完全一致：~/fishbot_ws/src/fishbot_*、~/ydlidar_ws/src/ydlidar_ros2、~/fishbot4wd_v2/{tools,maps}
# 只同步代码，不启动任何节点，不会让车动。
set -euo pipefail
TARGET="${1:?用法：deploy_from_host.sh user@pi_ip [--no-test]}"
RUN_TESTS=1; [[ "${2:-}" == --no-test ]] && RUN_TESTS=0
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"   # fishbot4wd_v2
SSH=/c/Windows/System32/OpenSSH/ssh.exe; [[ -x $SSH ]] || SSH=ssh
SSH_OPTS=(-o BatchMode=yes -o ConnectTimeout=8)
PKGS=(fishbot_autonomy fishbot_bringup fishbot_description fishbot_interfaces)
EXCL=(--exclude=__pycache__ --exclude='*.pyc' --exclude=.pytest_cache)

echo "== 0/4 连接检查 $TARGET"
"$SSH" "${SSH_OPTS[@]}" "$TARGET" "uname -m && test -f /opt/ros/lyrical/setup.bash" \
  || { echo "连不上或 Pi 未装 ROS 2 Lyrical（先在 Pi 上运行 rpi_setup.sh，并把主机公钥加到 Pi）"; exit 1; }

echo "== 1/4 同步功能包（覆盖同名目录，其他文件不动）"
tar -czf - "${EXCL[@]}" -C "$ROOT/extra_packages" "${PKGS[@]}" | \
  "$SSH" "${SSH_OPTS[@]}" "$TARGET" "mkdir -p ~/fishbot_ws/src && cd ~/fishbot_ws/src && rm -rf ${PKGS[*]} && tar -xzf -"
tar -czf - "${EXCL[@]}" -C "$ROOT/extra_packages" ydlidar_ros2 | \
  "$SSH" "${SSH_OPTS[@]}" "$TARGET" "mkdir -p ~/ydlidar_ws/src && cd ~/ydlidar_ws/src && rm -rf ydlidar_ros2 && tar -xzf -"

echo "== 2/4 同步 tools（含 rpi 脚本）"
tar -czf - "${EXCL[@]}" -C "$ROOT" tools | \
  "$SSH" "${SSH_OPTS[@]}" "$TARGET" "mkdir -p ~/fishbot4wd_v2 ~/fishbot4wd_v2/maps ~/fishbot_maps && cd ~/fishbot4wd_v2 && tar -xzf - && chmod +x tools/*.sh tools/rpi/*.sh"

echo "== 3/4 在 Pi 上编译（Pi 4 约需数分钟）"
"$SSH" "${SSH_OPTS[@]}" "$TARGET" "bash -s" <<'EOF'
set -e
source /opt/ros/lyrical/setup.bash
cd ~/ydlidar_ws && colcon build --symlink-install 2>&1 | tail -3
cd ~/fishbot_ws && MAKEFLAGS=-j2 colcon build --symlink-install --base-paths src \
   --parallel-workers 2 2>&1 | tail -3
test -x ~/ydlidar_ws/install/ydlidar/lib/ydlidar/ydlidar_node
ls ~/fishbot_ws/install/fishbot_autonomy/share/fishbot_autonomy/config/navigation.yaml >/dev/null
echo BUILD_OK
EOF

if (( RUN_TESTS )); then
  echo "== 4/4 单测（离线，不连车）"
  "$SSH" "${SSH_OPTS[@]}" "$TARGET" "bash -s" <<'EOF'
set -e
source /opt/ros/lyrical/setup.bash; source ~/fishbot_ws/install/setup.bash
cd ~/fishbot_ws/src/fishbot_autonomy
timeout 300 /usr/bin/python3 -m pytest -q $(ls test/test_*.py | grep -v speed_chain) 2>&1 | tail -2
ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST timeout 300 /usr/bin/python3 -m pytest -q test/test_speed_chain.py 2>&1 | tail -1
cd ~/fishbot_ws/src/fishbot_description && timeout 120 /usr/bin/python3 -m pytest -q test 2>&1 | tail -1
EOF
fi
echo "== 部署完成。下一步（在 Pi 上）：bash ~/fishbot4wd_v2/tools/rpi/fishbot_stack.sh up"
