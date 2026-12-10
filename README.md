# ros2bot：FishBot 4WD 建图导航项目

基于 **FishBot 四轮底盘 + ESP32-S3 + YDLIDAR X2K** 的室内机器人项目，上位机运行 **ROS 2 Lyrical**，使用 **slam_toolbox** 建图、**Nav2** 导航，下位机通过 micro-ROS（Wi-Fi UDP）与上位机通信。

## 目录说明

| 路径 | 内容 |
| --- | --- |
| `fishbot4wd_v2/` | 主工程：ESP32 固件（`src/`、`lib/`、`include/`）、ROS 2 功能包（`extra_packages/`）、工具脚本（`tools/`）、测试（`test/`）、文档与验收证据（`docs/`）、地图（`maps/`）、改动备份（`backups/`） |
| `team/` | 团队契约（`ARCHITECTURE_CONTRACTS.md`）、任务看板（`BOARD.md`）、交接模板、V3 建图升级方案（`PLAN_V3_建图升级方案.md`） |
| `maps/` | 地图产物 |
| `.claude/` | Claude Code 团队配置（子代理、技能、安全钩子） |
| `hardware.md` | 硬件与引脚基线 |
| `AGENTS.md` / `fishbot_AGENTS.md` | 工作区指挥总纲 / 原工程历史与踩坑记录 |

## 当前进度

- V3 建图升级方案：**S1 已验收，S2 进行中**。
- 详见 `team/BOARD.md` 与 `team/PLAN_V3_建图升级方案.md`。

## 说明

- 仓库已脱敏：Wi-Fi 密码以 `<WIFI_PASSWORD>` 占位，实际凭据存放在板子 NVS 中，请自行写入（可用 `fishbot4wd_v2/tools/set_board_wifi.py`）。
- 编译产物、固件 ELF/map、证据压缩包、抓包文件、Python 虚拟环境等大文件不纳入版本管理，见 `.gitignore`。
- 开发在 Windows 主机，编译与运行在 VMware Ubuntu 虚拟机（ROS 2 Lyrical）。
