# micro-ROS Agent 受控重启验收记录

日期：2026-11-20（Asia/Shanghai）；运行编号：20261120_231422

结果：**清理验证通过**。仅重启既有 micro_ros 容器一次，未调用运动启用/探索服务，未重启 SLAM，未修改配置或固件。

| 项目 | 重启前 | 重启后 |
|---|---:|---:|
| 同名底盘节点 | 2 | 1 |
| /cmd_vel 底盘订阅者 | 2 | 1 |
| /odom 发布者 | 2 | 1 |
| /fishbot_config 服务端 | 2 | 1 |
| /scan 实测频率 Hz | 11.361 | 11.33 |
| /odom 实测频率 Hz | 19.909 | 19.986 |

- SLAM 保持 active；原 /map 发布者保留，地图已知格 24078，栅格数据 SHA256 前后一致，map→odom 数值前后一致。
- 重启后 12 秒被动观测中，门控和探索器禁用，收到的非零 /cmd_vel 消息为 0，门控健康/故障原因均为空。
- 重启后 10 秒 UDP 包头统计仅出现 .126 与 .130 的双向通信，没有 .124 或第三个远端。
- 原两组端点随单次 Agent 重启消失，新会话只创建一组端点；此结果支持旧会话/实体残留解释，但不等同于已证明原 client_key、GID 与 IP 的逐一映射或已解决其产生根因。

## 地图

- 本轮最新栅格备份：/home/kiki/fishbot_maps/before_agent_restart_20261120_231422.yaml/.pgm
- 原准备期栅格备份：/home/kiki/fishbot_maps/before_agent_cleanup_20261120_225453.yaml/.pgm
- 两套文件已复制到本目录。它们是栅格地图，不是用于 SLAM Toolbox 续建的 posegraph 备份。

## 当前状态与边界

重复端点清理通过；小车保持禁动，没有开始自主运动。恢复分支实车验收、有效 A/B 对比与长时间建图仍未完成。今后若重复端点再现，应先保存证据并检查重连/会话释放，不连续重启掩盖问题。

完整判据见 verification.json；前后采样见 *_passive.json；网络证据见旧 pcap 和重启后 *_udp_bidirectional.json。manifest.json 提供文件 SHA256。
