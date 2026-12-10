#!/usr/bin/env bash
# Shared read-only preflight for ROS launch wrappers.

fishbot_ros_preflight() {
  local workspace="${1:-}"
  local executable="${2:-}"
  local ros_setup="/opt/ros/lyrical/setup.bash"

  if [[ ! -f "$ros_setup" ]]; then
    echo "ROS setup missing: $ros_setup" >&2
    return 1
  fi
  if [[ -z "$workspace" || ! -f "$workspace/install/setup.bash" ]]; then
    echo "ROS workspace install missing: ${workspace:-<empty>}/install/setup.bash" >&2
    return 1
  fi
  if [[ ! -x /usr/bin/python3 ]]; then
    echo "Required interpreter missing or not executable: /usr/bin/python3" >&2
    return 1
  fi
  if [[ -n "$executable" && ! -x "$executable" ]]; then
    echo "Required ROS executable missing or not executable: $executable" >&2
    return 1
  fi
  # Source only after all required paths have been checked so failures are
  # actionable and no partial launch is attempted.
  source "$ros_setup"
  source "$workspace/install/setup.bash"
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  set -euo pipefail
  fishbot_ros_preflight "$@"
fi
