# 回滚条件与操作边界（本轮未执行）

1. 保持整车断电，不连接串口；回滚源码不等于允许部署或运动。
2. 先比较当前文件 SHA 与 changes.json.after_sha256；任何后续用户修改都需先保留，不盲目覆盖。
3. 五个既有生产文件从 before/ 对应路径逐文件恢复：src/fishbot.cpp、src/main.cpp、include/fishbot.h、lib/Kinematics/Kinematics.cpp、lib/Kinematics/Kinematics.h。恢复后 SHA 必须等于 baseline.json。
4. 三个本轮新增生产文件（src/checked_control_io.cpp、include/checked_control_io.h、include/control_faults.h）先移至隔离备份目录再移出生产搜索范围；必须逐个核实完整路径，仅针对这三个文件，不递归删除任何目录。
5. 若需恢复对应旧测试，使用 before/ 的测试/工具副本；新增故障测试和专项证据保留。不要用不适配旧控制入口的新支架误判旧生产固件。
6. 架构文档优先追加“回滚记录”说明当前状态，不自动覆盖新用户记录。只在确认没有后续编辑时使用 before/docs/ 快照。
7. 在 /home/kiki/fishbot4wd_v2/ 执行默认 PlatformIO 构建并重新计算哈希；不执行 upload。旧基线固件在 F01 独立归档，SHA 为 48c8d29bfa80b9dd6cec52008c3369592b298243192a414ba1bb773347da35dd；重建时间/路径可能影响二进制，不能以未必相同 SHA 代替源码证据。
8. 回滚后的 F01 仍 PARTIAL，旧 PCNT 缺陷重新暴露。回滚不构成安全放行，板端部署/台架/实车仍需独立授权和条件。

before/ 初始文件的 Windows/Ubuntu 哈希已先核验；补充测试备份是本地修改前保留、后来复制到 Ubuntu，ubuntu_before/ 不覆盖补充测试。所有历史失败、证据和候选固件保留，不清理 .pio、不升级依赖、不修改标定/NVS/ROS 配置。
