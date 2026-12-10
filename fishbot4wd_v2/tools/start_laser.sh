#!/usr/bin/env bash
# One supervisor, no broad pkill; restart only its own driver child.
set -eo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$script_dir/ros_preflight.sh"
fishbot_ros_preflight "$HOME/ydlidar_ws" "$HOME/ydlidar_ws/install/ydlidar/lib/ydlidar/ydlidar_node"
export ROS_DOMAIN_ID=0
exec 9>"$HOME/.fishbot_laser.lock"
flock -n 9 || { echo "Laser supervisor already running"; exit 1; }
laser_child=""
stop_laser() {
  trap - INT TERM
  if [ -n "$laser_child" ]; then
    kill -INT "$laser_child" 2>/dev/null || true
    wait "$laser_child" 2>/dev/null || true
  fi
  exit 0
}
trap stop_laser INT TERM
laser_log="$HOME/laser.log"
while true; do
  echo "===== $(date -Iseconds) starting laser driver =====" >> "$laser_log"
  /usr/bin/python3 "$HOME/ydlidar_ws/install/ydlidar/lib/ydlidar/ydlidar_node" \
    --ros-args -p protocol:=net -p socket_port:=8889 -p laser_type:=2 >> "$laser_log" 2>&1 &
  laser_child=$!
  wait "$laser_child"
  laser_status=$?
  laser_child=""
  echo "===== laser exited rc=$laser_status; retry in 3 seconds =====" >> "$laser_log"
  if [ "$(stat -c%s "$laser_log")" -gt 5000000 ]; then
    tail -2000 "$laser_log" > "$laser_log.tmp" && mv "$laser_log.tmp" "$laser_log"
  fi
  sleep 3
done
