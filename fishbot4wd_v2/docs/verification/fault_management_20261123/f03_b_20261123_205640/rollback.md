# F03-B 条件回滚

本轮没有执行回滚。归档 `before/` 保存了修改前的 `control_faults.h`、相关原生测试和 runner。当前 RUN 的 `before/` 未包含 `src/fishbot.cpp`；其修改前基线可追溯到 F10-A1 `dependency_evidence.json` 中的 `current_candidate_sources.src/fishbot.cpp`，SHA256 为 `d6b218b555bd2f48a23387d159c0da4fe118420a702ba982d93b484716c44211`，并与 F02/F03-A `sources/src/fishbot.cpp` 相同。F10-A1 声明没有生产代码修改。恢复该文件前必须再次核验这个哈希。

仅在后续确认当前文件 SHA 与本 RUN_ID `changes.json` 的 after SHA 一致、且明确决定回滚时，才逐文件恢复对应基线。对 `src/fishbot.cpp` 使用上述父阶段快照，不要假定本 RUN 的 `before/` 中存在该文件。不要覆盖发生后续修改的版本，也不要整目录恢复。

生产改动限于：

- `include/control_faults.h`：生产 rearm authority 默认不可满足；增加请求 ID/freshness、pending timeout 和附加恢复前置条件。
- `src/fishbot.cpp`：控制任务处理过期 pending rearm 并失效命令 epoch。

执行回滚前还需确认目标固件仍保持父阶段锁定状态。回滚源码不会改变已烧录固件；本轮未构建、未烧录、未连接设备。若源码或归档哈希不符，停止手工恢复并先调查文件来源。
