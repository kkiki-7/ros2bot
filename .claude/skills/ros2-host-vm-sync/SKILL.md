---
name: ros2-host-vm-sync
description: 当需要将 Windows 主机上的 ROS 2 功能包或固件代码同步到 VMware Ubuntu 虚拟机并执行原生 colcon build 时使用此技能。包含动态 IP 查询、辅助 IP 对齐、CRLF 防坑与编译产物验收步骤。
---

# 主机与 Ubuntu 虚拟机同步编译 SOP

本 SOP 由 **`ros2-devops-vm`** 在每次主机改完代码准备构建发版时严格执行。

## 步骤

1. **查询 VMware 最新动态 IP（绝不盲信历史 IP）**：
   ```powershell
   & "D:\Program Files (x86)\VMware\vmrun.exe" -T ws getGuestIPAddress "E:\虚拟机\Ubuntu 64 位.vmx"
   ```
   若确认虚拟机未休眠且返回新 IP（例如 `192.168.1.119`），先更新记录并检查网卡辅助 IP 是否覆盖下位机目标地址（如 `192.168.1.126`）。

2. **增量同步变更的功能包到虚拟机**（仅在 PowerShell 调用系统 `scp`，不混合 git-bash）：
   ```powershell
   scp -r -o BatchMode=yes "<主机包绝对路径>" kiki@<VM_IP>:~/fishbot_ws/src/
   ```
   > 若同步的是 `ydlidar_ros2`，目标目录为 `~/ydlidar_ws/src/`。

3. **执行远程脚本避坑规范**：
   从 Windows PowerShell 通过 here-string 向 `ssh` 发送多行 bash 脚本时，**必须**过滤 `\r` 回车符：
   ```powershell
   @'
   ...bash commands...
   '@ | ssh -o BatchMode=yes -o ConnectTimeout=5 -T kiki@<VM_IP> "tr -d '\r' | bash -s"
   ```

4. **在虚拟机上执行原生 `colcon build`（禁止混入 PlatformIO `penv`）**：
   ```bash
   source /opt/ros/lyrical/setup.bash
   cd ~/fishbot_ws
   colcon build --packages-select <pkg_name>
   ```

5. **编译产物验收**：
   - 检查 `colcon build` 退出码为 `0` 且无 `Failed`；
   - 核对目标可执行文件或配置文件是否已真正安装到 `install/<pkg_name>/lib/<pkg_name>/` 或 `install/<pkg_name>/share/<pkg_name>/`；
   - 若新增了 Python 包（`ament_python`）且后台有守护脚本在跑，必须先停掉旧守护进程再重启，避免旧进程环境变量缺失新 `PYTHONPATH`。
