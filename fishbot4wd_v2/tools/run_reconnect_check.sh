#!/usr/bin/env bash
# Run inside the Ubuntu VM, with the motion board connected over USB.
# Opening the CH340 may reset the board once, before the test baseline.
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=0
/usr/bin/python3 capture_motion_serial.py --duration 300 > /tmp/codex_reconnect_serial.log 2>&1 &
capture_pid=$!
trap 'kill "$capture_pid" 2>/dev/null || true' EXIT
/usr/bin/python3 verify_odom_reconnect.py "$@" | tee /tmp/codex_reconnect_test.log
