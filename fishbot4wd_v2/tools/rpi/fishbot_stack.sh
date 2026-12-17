#!/usr/bin/env bash
# 树莓派上整套上位机的启停（与 VM 上手工启动的顺序、参数完全一致）。门控始终保持锁死，本脚本不会让车动。
#   bash fishbot_stack.sh up --step-bearing 0 [--step-near 2.8]   # SLAM 建图模式；按车当前位姿生成台阶禁行带
#   bash fishbot_stack.sh up --keepout /path/mask.yaml             # SLAM 建图模式；用已有禁行带（必须与本次 SLAM 同一会话）
#   bash fishbot_stack.sh up --map /path/map.yaml --keepout /path/mask.yaml  # 定位模式（map_server + AMCL，加载已存地图）
#   bash fishbot_stack.sh up --no-keepout                          # 明确不用禁行带（仅限台阶已挡好时）
#   bash fishbot_stack.sh down | status
#   bash fishbot_stack.sh restart-nav     # 板子晚上线导致 Nav2 未激活时，只重启导航栈（参数沿用 up 时的）
# 每个组件用 setsid 启动（独立进程组），down 时按进程组发 SIGTERM，launch 的子进程不会残留。
set -uo pipefail
V2="$HOME/fishbot4wd_v2"; T="$V2/tools"; LOG="$HOME/.fishbot/log"
# pid 文件放在运行时目录（tmpfs，重启自动清空），避免重启后 pid 被无关进程复用造成误判/误杀
RUN="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/fishbot"; [[ -d ${RUN%/fishbot} && -w ${RUN%/fishbot} ]] || RUN="$HOME/.fishbot/run"
mkdir -p "$RUN" "$LOG"
chmod 700 "$LOG"
AGENT_IMAGE=microros/micro-ros-agent:jazzy
LIN=0.12; ANG=0.45; MAXRUN=60.0
# 2026-12-15 Pi 性能方案 P5：Nav2 + 禁行带装进一个组合容器（NAV_COMPOSE=false 退回独立进程）
NAV_COMPOSE=${NAV_COMPOSE:-true}
ORDER=(laser description mapping nav console)

ros_base_env() { set +u; source /opt/ros/lyrical/setup.bash; set -u; export ROS_DOMAIN_ID=0; }
ros_env() { ros_base_env; set +u; source "$HOME/fishbot_ws/install/setup.bash"; set -u
  # 2026-12-15 性能方案 P6：ROS 节点日志写到内存盘（RUN 在 tmpfs），减少 SD 卡写入
  export ROS_LOG_DIR="$RUN/roslog"; mkdir -p "$ROS_LOG_DIR"; }
proc_start() { awk '{print $22}' "/proc/$1/stat" 2>/dev/null; }   # 进程启动时刻（开机后的时钟滴答）
pid_of() { awk '{print $1}' "$RUN/$1.pid" 2>/dev/null; }
alive() {  # pid 存在且启动时刻与记录一致，才算“我们启动的那个进程还活着”
  local f="$RUN/$1.pid" p st; [[ -f $f ]] || return 1
  read -r p st <"$f"; [[ -n ${p:-} && -n ${st:-} ]] || return 1
  [[ "$(proc_start "$p")" == "$st" ]]
}
start() {  # start <名字> <命令...>
  local name=$1; shift
  [[ $name == nav ]] && printf '%s\n' "$@" >"$RUN/nav.args"
  if alive "$name"; then echo "  $name 已在运行（pid $(pid_of "$name")），跳过"; return 0; fi
  setsid nohup "$@" >"$LOG/$name.log" 2>&1 </dev/null &
  local p=$!; echo "$p $(proc_start "$p")" >"$RUN/$name.pid"; echo "  $name 启动 pid $p（日志 $LOG/$name.log）"
  [[ $name == mapping ]] && date +%s >"$RUN/mapping.started"   # 本次 SLAM 会话开始时刻，用于校验禁行带文件
}
wait_for() {  # wait_for <描述> <秒> <命令...>
  local what=$1 secs=$2; shift 2
  local deadline=$((SECONDS + secs))   # 按真实经过时间计时（单次检查本身可能耗时数秒）
  while ((SECONDS < deadline)); do "$@" >/dev/null 2>&1 && { echo "  $what 就绪"; return 0; }; sleep 1; done
  echo "  !! $what 在 ${secs}s 内未就绪"; return 1
}
topic_has_data() { timeout -s INT -k 2 4 ros2 topic echo --once "$1" >/dev/null 2>&1; }
node_up() { ros2 node list 2>/dev/null | grep -qx "/$1"; }

# agent 运行方式：docker（默认）或 native（2026-12-15 性能方案 P7，脱离 docker 守护进程，见 agent_native.sh）
# 优先环境变量 AGENT_MODE，其次 ~/.fishbot/agent_mode 文件
agent_mode() { local m=${AGENT_MODE:-$(cat "$HOME/.fishbot/agent_mode" 2>/dev/null || true)}; [[ $m == native ]] && echo native || echo docker; }

agent_up() {
  if [[ $(agent_mode) == native ]]; then
    if command -v docker >/dev/null && docker ps --format '{{.Names}}' 2>/dev/null | grep -qx micro_ros; then
      docker stop micro_ros >/dev/null 2>&1 && echo "  已停 docker 版 agent（改用原生）"
    fi
    start agent bash "$T/rpi/agent_native.sh" run udp4 --port 8888
    return
  fi
  if docker ps --format '{{.Names}}' | grep -qx micro_ros; then echo "  agent 已在运行"; return; fi
  if docker ps -a --format '{{.Names}}' | grep -qx micro_ros; then  # 已有容器：直接启动，不删除重建
    docker start micro_ros >/dev/null && echo "  agent 启动（已有容器 micro_ros）"
  else
    docker run -d --name micro_ros --net=host "$AGENT_IMAGE" udp4 --port 8888 >/dev/null && echo "  agent 新建并启动（UDP 8888）"
  fi
}

ensure_active() {  # 生命周期节点未拉起时手动补 configure/activate；默认查禁行带两个节点（VM 上见过偶发未拉起）
  # 节点刚起来时服务可能还没就绪（会报 Node not found），所以反复读状态、补转换，直到 active 或超时
  local nodes=("$@"); ((${#nodes[@]})) || nodes=(filter_mask_server costmap_filter_info_server)
  local n s t bad=0
  for n in "${nodes[@]}"; do
    s=""
    for t in $(seq 1 30); do
      s=$(timeout -s INT -k 2 8 ros2 lifecycle get /$n 2>/dev/null | head -1 | awk '{print $1}')
      case "$s" in
        active) break ;;
        unconfigured) timeout -s INT -k 2 10 ros2 lifecycle set /$n configure >/dev/null 2>&1 ;;
        inactive) timeout -s INT -k 2 10 ros2 lifecycle set /$n activate >/dev/null 2>&1 ;;
      esac
      sleep 1
    done
    if [[ $s == active ]]; then echo "  $n: active"; else echo "  !! /$n 未能激活（状态：${s:-读不到}）"; bad=1; fi
  done
  return $bad
}

keepout_or_abort() {  # 禁行带是防台阶跌落的唯一屏障：没激活就停掉导航栈并中止，绝不带病放行
  ensure_active && return 0
  echo "!! 禁行带未生效：停止导航栈，中止启动（控制台不启动）。排查 $LOG/nav.log 后重新 up。"
  stop_one nav; exit 1
}

nav_check() {  # Nav2 需要 TF（板子在线）才能激活；无 TF 时 lifecycle_manager 会放弃，给出明确提示
  if wait_for "Nav2 三个节点 active" 60 bash -c \
     'for n in planner_server controller_server bt_navigator; do ros2 lifecycle get /$n 2>/dev/null | grep -q "^active" || exit 1; done'; then
    return 0
  fi
  echo "  !! Nav2 未激活（多半是板子未上电、没有 odom/map TF）。板子上线后执行：bash $0 restart-nav"
  return 1
}

restart_nav() {
  ros_env
  local f="$RUN/nav.args"; [[ -f $f ]] || { echo "没有上次导航栈的启动参数，请用 up 启动"; exit 1; }
  stop_one nav
  mapfile -t args <"$f"
  start nav "${args[@]}"
  if grep -q '^keepout_mask:=' "$f"; then keepout_or_abort; fi
  nav_check
}

up() {
  local keepout="" bearing="" near=2.8 nokeep=0 mapfile=""
  while (($#)); do
    case $1 in
      --keepout) keepout=$2; shift 2 ;;
      --step-bearing) bearing=$2; shift 2 ;;
      --step-near) near=$2; shift 2 ;;
      --no-keepout) nokeep=1; shift ;;
      --map) mapfile=$2; shift 2 ;;
      *) echo "未知参数 $1"; exit 2 ;;
    esac
  done
  if [[ -z $keepout && -z $bearing && $nokeep == 0 ]]; then
    echo "必须指定台阶禁行带：--step-bearing <台阶相对车头的角度> 或 --keepout <文件>；台阶已挡好才可 --no-keepout"; exit 2
  fi
  if [[ -n $mapfile ]]; then
    [[ -f $mapfile ]] || { echo "地图文件不存在：$mapfile"; exit 1; }
    if [[ -n $bearing ]]; then
      echo "定位模式（--map）下 AMCL 尚未收到初始位姿，不支持 --step-bearing；请使用静态地图对应的 --keepout <文件> 或确认台阶已挡好后用 --no-keepout"; exit 2
    fi
  fi
  local missing=0
  for f in "$T/start_laser.sh" "$T/start_description.sh" "$T/ros_preflight.sh" "$T/fishbot_web_console.py" \
           "$T/web_console/node.py" "$T/web_console/static/index.html" "$T/make_keepout_mask.py" "$T/rpi/session_keepout.py" \
           "$HOME/fishbot_ws/install/setup.bash" \
           "$HOME/ydlidar_ws/install/ydlidar/lib/ydlidar/ydlidar_node"; do
    [[ -e $f ]] || { echo "缺文件：$f"; missing=1; }
  done
  (( missing == 0 )) || { echo "文件不全，什么都没启动（先运行 deploy_from_host.sh）"; exit 1; }
  ros_env
  echo "== 1 micro-ROS agent"; agent_up
  echo "== 2 雷达";            start laser bash "$T/start_laser.sh"
  echo "== 3 描述 + EKF";      start description bash "$T/start_description.sh" use_ekf:=true
  # robot_localization 3.11（Pi 的 apt 版本）起 EKF 是生命周期节点，启动后停在 unconfigured，
  # 不激活就没有 odom->base_footprint 和 /odometry/filtered；旧版本（VM）不是生命周期节点，跳过
  if wait_for "ekf_filter_node" 20 node_up ekf_filter_node && timeout -s INT -k 2 10 ros2 lifecycle get /ekf_filter_node >/dev/null 2>&1; then
    ensure_active ekf_filter_node
  fi
  wait_for "/odom" 90 topic_has_data /odom || echo "  （运控板未上电或未连上 agent，继续启动其余部分）"
  wait_for "/scan" 90 topic_has_data /scan || echo "  （雷达板未上电或未连上，继续）"
  if [[ -n $mapfile ]]; then
    echo "== 4 定位模式（map_server + AMCL：$mapfile）"
    start mapping ros2 launch fishbot_bringup localization.launch.py map:="$mapfile" navigation:=false start_planner:=false
    wait_for "map_server 节点" 30 node_up map_server || true
    wait_for "amcl 节点" 30 node_up amcl || true
    ensure_active map_server amcl || { echo "!! map_server/amcl 未能激活，中止启动"; exit 1; }
  else
    echo "== 4 SLAM（online_async）"
    start mapping ros2 launch fishbot_bringup mapping.launch.py publish_description:=false
    wait_for "slam_toolbox 节点" 60 bash -c "ros2 node list 2>/dev/null | grep -q slam_toolbox" || true
    if [[ -n $bearing ]]; then
      echo "== 4b 生成本会话台阶禁行带"
      keepout=$(/usr/bin/python3 "$T/rpi/session_keepout.py" --bearing "$bearing" --near "$near" | tail -1) || { echo "禁行带生成失败，中止（导航栈不启动）"; exit 1; }
    fi
  fi
  echo "== 5 导航栈（Theta* + RPP + 门控锁死）"
  if [[ $nokeep == 1 ]]; then
    start nav ros2 launch fishbot_autonomy exploration.launch.py \
      max_linear_speed:=$LIN max_angular_speed:=$ANG max_run_seconds:=$MAXRUN use_composition:=$NAV_COMPOSE
  else
    [[ -f $keepout ]] || { echo "禁行带文件不存在：$keepout"; exit 1; }
    if [[ -z $mapfile ]]; then
      # SLAM 模式下禁行带画在本次 SLAM 的 map 坐标系里：文件必须在本次会话开始之后生成，否则台阶位置是错的
      local ms; ms=$(cat "$RUN/mapping.started" 2>/dev/null || true)
      [[ $ms =~ ^[0-9]+$ ]] || { echo "!! 找不到本次 SLAM 会话开始时刻（$RUN/mapping.started），无法确认禁行带属于本次会话，拒绝使用。请用 --step-bearing 重新生成。"; exit 1; }
      if (( $(stat -c %Y "$keepout") < ms )); then
        echo "!! 禁行带文件早于本次 SLAM 会话（$(date -d @"$ms" +%T) 开始），坐标系不对应，拒绝使用。请用 --step-bearing 重新生成。"
        exit 1
      fi
    fi
    start nav ros2 launch fishbot_autonomy exploration.launch.py keepout_mask:="$keepout" \
      max_linear_speed:=$LIN max_angular_speed:=$ANG max_run_seconds:=$MAXRUN use_composition:=$NAV_COMPOSE
    keepout_or_abort
  fi
  if [[ -n $mapfile ]]; then
    # 定位模式下 AMCL 需先在控制台下发 /initialpose 才会发布 map->odom TF，先起控制台避免死锁
    echo "== 6 网页控制台 :8080"; start console bash -c 'while true; do /usr/bin/python3 "$1"; echo "[console] 退出码 $?，2 s 后自动重启"; sleep 2; done' _ "$T/fishbot_web_console.py"
    echo "  （定位模式：请先在控制台点击「重定位」下发初始位姿；若 Nav2 尚未激活，重定位后执行 bash $0 restart-nav）"
  else
    nav_check
    echo "== 6 网页控制台 :8080"; start console bash -c 'while true; do /usr/bin/python3 "$1"; echo "[console] 退出码 $?，2 s 后自动重启"; sleep 2; done' _ "$T/fishbot_web_console.py"   # 控制台在 ROS 执行器失效时会主动退出，这里自动拉起
  fi
  # 2026-12-15 性能方案：启动检查用完 ros2 命令行后停掉它的后台守护（约 100 MB）；以后再用 ros2 命令会自动拉起
  ros2 daemon stop >/dev/null 2>&1 || true
  sleep 3; status
}

stop_one() {  # 按进程组 SIGTERM，15 s 不退再 SIGKILL
  local n=$1 f="$RUN/$1.pid"
  if alive "$n"; then
    local p; p=$(pid_of "$n"); kill -TERM -- "-$p" 2>/dev/null || kill -TERM "$p"
    for _ in $(seq 1 30); do pgrep -g "$p" >/dev/null 2>&1 || break; sleep 0.5; done
    pgrep -g "$p" >/dev/null 2>&1 && { kill -KILL -- "-$p" 2>/dev/null; echo "  $n 超时，强制结束"; }
    echo "  $n 已停"
  fi
  rm -f "$f"
}

down() {
  local i
  for ((i = ${#ORDER[@]} - 1; i >= 0; i--)); do stop_one "${ORDER[$i]}"; done
  stop_one agent
  command -v docker >/dev/null && docker stop micro_ros >/dev/null 2>&1 && echo "  agent(docker) 已停"
  if command -v ros2 >/dev/null 2>&1; then
    timeout -s INT -k 2 5 ros2 daemon stop >/dev/null 2>&1 || true
  elif [[ -f /opt/ros/lyrical/setup.bash ]]; then
    (ros_base_env >/dev/null 2>&1; timeout -s INT -k 2 5 ros2 daemon stop >/dev/null 2>&1) || true
  fi
  return 0
}

status() {
  echo "== 状态"
  if [[ $(agent_mode) == native ]]; then
    alive agent && echo "agent(原生): 运行中 pid $(pid_of agent)" || echo "agent(原生): 未运行"
  else
    docker ps --format '{{.Names}} {{.Status}}' 2>/dev/null | grep micro_ros || echo "micro_ros 未运行"
  fi
  for n in "${ORDER[@]}"; do alive "$n" && echo "$n: 运行中 pid $(pid_of "$n")" || echo "$n: 未运行"; done
  local tok="" ip; ip=$(hostname -I | tr ' ' '\n' | grep -m1 '^192\.168\.50\.200$' || hostname -I | awk '{print $1}')
  [[ -r $HOME/.fishbot/console_token ]] && tok="/?t=$(cat "$HOME/.fishbot/console_token")"
  echo "控制台：http://$ip:8080$tok"
}

# 被 source 时只加载函数（供 test_stack_pid.sh 单测），直接执行时才分派子命令
[[ "${BASH_SOURCE[0]}" == "$0" ]] || return 0
case "${1:-}" in
  up) shift; up "$@" ;;
  down) down ;;
  status) status ;;
  restart-nav) restart_nav ;;
  *) echo "用法：fishbot_stack.sh up (--step-bearing 角度 | --keepout 文件 | --no-keepout) | down | status | restart-nav"; exit 2 ;;
esac
