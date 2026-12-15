#!/usr/bin/env bash
# micro-ROS agent 脱离 docker 原生运行（2026-12-15 性能方案 P7，实验项，默认仍用 docker）。
# 原理：把镜像里的 /opt/ros/<distro>、/uros_ws/install 以及它们依赖的全部系统 .so（含镜像自己的
# 动态链接器）拷到 ~/.fishbot/agent，运行时用镜像的链接器加载，和宿主系统的库完全隔离。
# 这样不需要 docker 守护进程（约 130 MB 内存）和容器里常驻的 ros2 run Python 进程。
# DDS 设置与容器一致：关闭共享内存，只走 UDP（容器本来也没有和宿主共享 /dev/shm）。
#   agent_native.sh extract   从本机 docker 镜像提取（一次即可，需要 docker 还能用）
#   agent_native.sh check     检查提取结果能否启动
#   agent_native.sh run ARGS  前台运行（fishbot_stack.sh 在 AGENT_MODE=native 时调用）
set -euo pipefail
IMAGE=${AGENT_IMAGE:-microros/micro-ros-agent:jazzy}
DIR="$HOME/.fishbot/agent"

extract() {
  command -v docker >/dev/null || { echo "没有 docker，无法提取"; exit 1; }
  local tmp; tmp=$(mktemp -d)
  docker run --rm --entrypoint /bin/bash "$IMAGE" -c '
    set -e
    mkdir -p /out/syslib /out/opt/ros
    cp -a /opt/ros/$ROS_DISTRO /out/opt/ros/
    mkdir -p /out/uros_ws && cp -a /uros_ws/install /out/uros_ws/
    echo $ROS_DISTRO > /out/distro
    bin=/uros_ws/install/micro_ros_agent/lib/micro_ros_agent/micro_ros_agent
    # 主程序和所有 ROS 库（含运行时 dlopen 的类型支持库）依赖的系统库，统一拷到 syslib
    { echo $bin; find /opt/ros/$ROS_DISTRO/lib /uros_ws/install -name "*.so*" -type f; } |
      xargs -r ldd 2>/dev/null | awk "/=> \\//{print \$3}" | grep -v -e "^/opt/ros" -e "^/uros_ws" | sort -u |
      while read -r l; do cp -L "$l" /out/syslib/; done
    loader=$(ldd $bin | awk "/ld-linux/{print (\$3 ~ /^\\//) ? \$3 : \$1}" | head -1)
    cp -L "$loader" /out/ld.so
    cp /tmp/disable_fastdds_shm.xml /out/ 2>/dev/null || true
    tar -C /out -cf - .' | tar -C "$tmp" -xf -
  [[ -e $tmp/ld.so && -s $tmp/distro ]] || { echo "提取失败"; rm -rf "$tmp"; exit 1; }
  if [[ ! -s $tmp/disable_fastdds_shm.xml ]]; then
    cat >"$tmp/disable_fastdds_shm.xml" <<'XML'
<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor><transport_id>udp_only</transport_id><type>UDPv4</type></transport_descriptor>
  </transport_descriptors>
  <participant profile_name="udp_only_participant" is_default_profile="true">
    <rtps><userTransports><transport_id>udp_only</transport_id></userTransports>
      <useBuiltinTransports>false</useBuiltinTransports></rtps>
  </participant>
</profiles>
XML
  fi
  rm -rf "$DIR"; mkdir -p "$(dirname "$DIR")"; mv "$tmp" "$DIR"
  echo "已提取到 $DIR（$(du -sh "$DIR" | cut -f1)，系统库 $(ls "$DIR/syslib" | wc -l) 个）"
}

agent_env() {
  [[ -s $DIR/distro ]] || { echo "未提取，先运行 $0 extract"; exit 1; }
  local d; d=$(cat "$DIR/distro")
  local ros="$DIR/opt/ros/$d" ws="$DIR/uros_ws/install"
  export AMENT_PREFIX_PATH="$ros:$ws/micro_ros_agent:$ws/micro_ros_msgs"
  export LD_LIBRARY_PATH="$DIR/syslib:$ros/lib:$ws/micro_ros_agent/lib:$ws/micro_ros_msgs/lib"
  export ROS_DISTRO=$d
  export FASTRTPS_DEFAULT_PROFILES_FILE="$DIR/disable_fastdds_shm.xml"
  unset PYTHONPATH CMAKE_PREFIX_PATH
  BIN="$ws/micro_ros_agent/lib/micro_ros_agent/micro_ros_agent"
}

case "${1:-}" in
  extract) extract ;;
  check) ( agent_env
         "$DIR/ld.so" --library-path "$LD_LIBRARY_PATH" "$BIN" --help 2>&1 ) | head -3 ;;
  run) shift; agent_env
       exec "$DIR/ld.so" --library-path "$LD_LIBRARY_PATH" "$BIN" "$@" ;;
  *) echo "用法：$0 extract|check|run <agent 参数>"; exit 2 ;;
esac
