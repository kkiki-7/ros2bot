# 主机 Codex 工作方式

## 为什么代码在主机、编译在虚拟机

- **代码镜像**：`E:\ROS2开发\fishbot4wd_v2`（Windows 主机，给 Codex 读写）
- **真实运行环境**：虚拟机 `kiki@192.168.1.112`（ROS 2 lyrical、PlatformIO、串口、Docker）

Codex 在主机上改代码 → 同步到虚拟机 → 在虚拟机编译/烧录/运行。

## 同步命令

在主机 PowerShell 里：

```powershell
# 上传改动的源码到虚拟机
scp -r src lib include platformio.ini kiki@192.168.1.112:~/fishbot4wd_v2/

# 在虚拟机上编译
ssh kiki@192.168.1.112 "cd ~/fishbot4wd_v2 && export PATH=`$HOME/.platformio/penv/bin:`$PATH && pio run"

# 编译 + 烧录（需要 USB 已连到虚拟机）
ssh kiki@192.168.1.112 "cd ~/fishbot4wd_v2 && export PATH=`$HOME/.platformio/penv/bin:`$PATH && pio run -t upload --upload-port /dev/ttyUSB0"
```

## 常用运维命令（在虚拟机上）

```bash
# 看话题频率
source /opt/ros/lyrical/setup.bash
ros2 topic hz /odom --qos-reliability best_effort
ros2 topic hz /scan --qos-reliability best_effort

# 重启雷达驱动
pkill -f ydlidar_node; bash ~/start_laser.sh

# 重启 micro-ROS agent
docker restart micro_ros
```

## 注意

1. 虚拟机 IP 会变，先用 `vmrun getGuestIPAddress` 查
2. 主机上不要用 git-bash 的 `tar`/`ssh`（路径和密钥会出问题），用 `powershell.exe -Command` 调用系统 `ssh`/`scp`
3. 编译前必须 `export PATH="$HOME/.platformio/penv/bin:$PATH"`，但跑 ROS 脚本时要去掉
