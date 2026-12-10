#!/usr/bin/env bash
# Description and laser/agent must already be running. Never commands motors.
set -eo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$script_dir/ros_preflight.sh"
fishbot_ros_preflight "$HOME/fishbot_ws"
export ROS_DOMAIN_ID=0
exec /usr/bin/python3 /opt/ros/lyrical/bin/ros2 launch fishbot_bringup mapping.launch.py publish_description:=false "$@"
