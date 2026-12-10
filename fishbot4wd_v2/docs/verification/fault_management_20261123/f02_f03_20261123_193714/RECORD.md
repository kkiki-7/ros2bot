# F02/F03-A 离线工程记录

- RUN_ID：`f02_f03_20261123_193714`；日期/时区：2026-11-23，Asia/Shanghai（UTC+08:00）。
- 开始：2026-11-23T19:37:14.4604934+08:00；结束见 `summary.json`。
- Windows：`E:/ROS2开发/fishbot4wd_v2/`；实际构建：`/home/kiki/fishbot4wd_v2/`。
- 基线：F01 `f01_20261122_234438`；原固件 `48c8d29bfa80b9dd6cec52008c3369592b298243192a414ba1bb773347da35dd`。
- 无 Git 元数据；逐文件 SHA、大小及备份见 `baseline.json`、补充 baseline 文件、`before/`、`ubuntu_before/`。
- 现场边界：整车保持断电；不拆线、不分供电、不烧录、不连接真实串口、不启停 Agent 或 ROS 业务、不发送运动指令。

## 当前判定

| 对象 | 判定 | 证据边界 |
|---|---|---|
| F02 错误传播 | PARTIAL | 批次完整性、每轮错误、驱动错误、无效时序、有限值及全轮归零软件路径已测试；真实测量/堵转/超速仍缺依据 |
| F03 锁存/授权 | PARTIAL | 内部状态、锁存与拒绝普通命令通过；可靠真实人工授权入口缺失 |
| F10 PCNT | PARTIAL | 旧依赖三类缺陷已复现，生产拒用不可信计数；可信累计后端未实现 |
| 板端/实车 | BLOCKED_HARDWARE | 未上电、未烧录、未部署 |
| 运动可用性 | 不具备 | 诊断 PCNT 永不声明 trusted/coherent，默认时序策略未批准，生产没有 rearm 调用者 |

**这不是可直接用于运动的升级固件。** 保守锁定是对已发现缺口的明确封闭，不代表编码器累计问题已修好。不得将测试中的可信样本、合成时间界限或 `VERIFIED_LOCAL` 复制到生产以绕过缺失条件。

## 交付与验证

- 生产修改：5 个既有文件、3 个新增文件，清单见 `SUMMARY.md` 与 `changes.json`；测试工具/支架同步调整，未改 PID 库和配置标定。
- 最终唯一测试 124 组通过：51 新增、73 受影响回归；静态 6 项另列；未把历史/中间重复测试重复累计。
- 旧 PCNT 三组预期失败复现成立，保留原日志；见 `tests/pcnt_red_corrected_masks/`。
- 最终构建：`build.log`，20.57 秒，RAM 114568/327680，Flash 900461/2097152；日志 0 条 `warning:`。
- 固件：`firmware/firmware.bin`，SHA256 `886d9d88aabbfb40dc7c1fca340b0bbdcc68c23493218bbd9f338461fe049143`。
- Windows/Ubuntu/归档及实际构建输入的哈希核验见 `consistency.json`、`source_map.json`、`dependency_evidence/build_dependencies/`。
- ELF/MAP/反汇编：`firmware/`、`review/`。不以符号不存在证明硬实时或硬件停机。
- Agent 只读记录：容器启动时间仍为 `2026-11-22T12:37:29.221949984Z`，restart count 0；本轮无启停操作。

## 数据完整性

真实 `/cmd_vel`、TF、ROS 端点数量、CPU、电量、载荷、真实轮速/停距/周期均未采样，填写 `null`，不填 0。场地、地图、照片和视频本轮不适用。断电状态继承用户现场限制，没有通过远端遥测独立测量物理供电。

初始 15 文件 Windows/Ubuntu 基线先核验再修改。补充测试文件在本地修改前备份，后复制到 Ubuntu 的 `before/`；不得将这些描述为 Ubuntu 原位修改前备份。原始 `ubuntu_before/` 只覆盖最初批次。回滚须先核对当前 SHA，见 `rollback.md`。

## 文件索引

- `SUMMARY.md`：16 项问题逐项结论。
- `encoder_audit.md`：真实 PCNT API、缺陷与证据。
- `fault_state_machine.md`：状态、严重性、重新授权条件。
- `RISK_AND_DESIGN.md`：控制边界、风险与未完成项。
- `TEST_COVERAGE.md`：测试矩阵、失败记录与覆盖限制。
- `changes.json/changes.patch`：修改与逐文件差异；新增文件完整内容见 `sources/`。
- `source_map.json/build_metrics.json/consistency.json/manifest.json/summary.json`：机器可核验证据。
- `rollback.md`：条件回滚，无本轮自动回滚/烧录。

下一步先完善可信累计 PCNT 的设计及证明边界、采样物理依据和可信人工授权方案；真实板端阶段继续 BLOCKED，不放行扩速或长时运动。
