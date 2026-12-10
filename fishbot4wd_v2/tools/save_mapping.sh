#!/usr/bin/env bash
set -eo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ ! -f /opt/ros/lyrical/setup.bash ]]; then
  echo "ROS setup missing: /opt/ros/lyrical/setup.bash" >&2; exit 1
fi
if [[ ! -x /opt/ros/lyrical/lib/nav2_map_server/map_saver_cli ]]; then
  echo "map_saver_cli missing or not executable: /opt/ros/lyrical/lib/nav2_map_server/map_saver_cli" >&2; exit 1
fi
if [[ ! -x /usr/bin/python3 ]]; then
  echo "Required interpreter missing or not executable: /usr/bin/python3" >&2; exit 1
fi
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=0
map_name="${1:-room_$(date +%Y%m%d_%H%M%S)}"
if [[ ! "$map_name" =~ ^[a-zA-Z0-9_-]+$ ]]; then
  echo "Map name must contain only letters, digits, underscore or dash"; exit 1
fi
mkdir -p "$HOME/fishbot_maps"
map_path="$HOME/fishbot_maps/$map_name"
if [ -e "$map_path.yaml" ] || [ -e "$map_path.pgm" ]; then
  echo "Map already exists; choose a new name"; exit 1
fi
/opt/ros/lyrical/lib/nav2_map_server/map_saver_cli -f "$map_path" \
  --ros-args -p save_map_timeout:=10.0
/usr/bin/python3 "$script_dir/validate_map.py" "$map_path.yaml"
