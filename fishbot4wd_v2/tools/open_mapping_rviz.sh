#!/usr/bin/env bash
# Run in the VM desktop terminal (uses that desktop's display environment).
set -eo pipefail
source /opt/ros/lyrical/setup.bash
source "$HOME/fishbot_ws/install/setup.bash"
export ROS_DOMAIN_ID=0
# RViz/Ogre uses GLX; Qt Wayland windows can fail under VMware.
export QT_QPA_PLATFORM=xcb
# Qt 6/Ogre flickers between differently sized views at desktop scale 200%.
# Disable scaling for RViz only; leave the Ubuntu desktop scale unchanged.
export QT_ENABLE_HIGHDPI_SCALING=0
# Keep the software-rendering environment used for the verified VM session.
export LIBGL_ALWAYS_SOFTWARE=1
export MESA_LOADER_DRIVER_OVERRIDE=llvmpipe
export QT_X11_NO_MITSHM=1
# Leave CPU time for scan/odom/TF processing in the two-vCPU VM.
export LP_NUM_THREADS=1
exec /opt/ros/lyrical/bin/rviz2 -d "$HOME/fishbot4wd_v2/extra_packages/fishbot_bringup/config/mapping.rviz"
