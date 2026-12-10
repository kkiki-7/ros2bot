---
name: ros2-bringup-preflight
description: 当需要拉起雷达驱动、TF 树、SLAM 建图、Nav2 导航栈或桌面 RViz2 时使用此技能。包含防重冲突检查、安全进程清理正则、XCB 桌面渲染修复与 12 秒只读健康体检。
---

# ROS 2 启动前查重与全链路体检 SOP

本 SOP 用于在启动或清理 ROS 2 节点时避免重复实例冲突、进程误杀与桌面渲染崩溃。

## 步骤

1. **启动前查重（绝不盲目重复拉起）**：
   ```bash
   ps -eo pid,args | grep -E '[y]dlidar_node|[r]obot_state_publisher|[o]dom_tf_broadcaster|[s]lam_toolbox|[c]ontroller_server|[p]lanner_server|[b]t_navigator|[r]viz2' || echo "CLEAN"
   docker ps --filter name=micro_ros --format '{{.Names}} {{.Status}}'
   ```

2. **安全清理旧进程（防止 `pkill -f` 自杀）**：
   - 使用首字母方括号正则 `[x]...`：
     ```bash
     pkill -INT -f '[r]obot_state_publisher' || true
     pkill -INT -f '[o]dom_tf_broadcaster' || true
     pkill -INT -f '[s]lam_toolbox' || true
     ```
   - 停止带 `sleep` 循环的守护脚本（如 `start_laser.sh`）后，必须等待至少 `3.5s` 并二次确认其彻底退出。

3. **在 VMware Ubuntu 桌面拉起 RViz2（规避 Wayland/Ogre GLX 崩溃）**：
   - 禁止在设置 `WAYLAND_DISPLAY` 时直接调用 `rviz2`，必须强制切换 XCB 后端：
     ```bash
     unset WAYLAND_DISPLAY
     export QT_QPA_PLATFORM=xcb
     export DISPLAY=:0
     export XDG_RUNTIME_DIR=/run/user/1000
     export XAUTHORITY=$(ls /run/user/1000/.mutter-Xwaylandauth.* 2>/dev/null | head -n 1)
     ```
   - 若 VMware 虚拟显卡出现 GLSL 着色器纹理异常导致地图不渲染，可加 `LIBGL_ALWAYS_SOFTWARE=1` 排查。

4. **只读全链路健康体检（10~12 秒）**：
   - 检查 `ros2 lifecycle get /slam_toolbox` 与 Nav2 三大核心节点均为 `active [3]`；
   - 运行 `/usr/bin/python3`（禁止使用 CLI wait-set 易错模式或 `penv` Python）检查：
     - `/odom`（使用 `qos_profile_sensor_data`，预期 ~20Hz）；
     - `/scan`（使用 `qos_profile_sensor_data`，预期 ~10Hz）；
     - `/map`（`TRANSIENT_LOCAL` + `RELIABLE`）；
     - `tf2_echo map laser_frame` 无断链与未来外推报错。
