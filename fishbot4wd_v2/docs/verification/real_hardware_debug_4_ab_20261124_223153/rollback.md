# 回滚

原配置已保存为：

- 本地证据：`slam.yaml.before`
- Ubuntu 备份：`/home/kiki/slam_queue_ab_20261124_223153.yaml.bak`
- 原 SHA256：`9349b12de94675039251a17fba19d30da516c0ded2487f02dd92dac929f1353f`

若后续验证发现 `scan_queue_size: 5` 引入积压或其它问题，可将 `slam.yaml.before` 恢复到工程的 `extra_packages/fishbot_bringup/config/slam.yaml`，并同步到 Ubuntu 当前工作空间 `/home/kiki/fishbot_ws/src/fishbot_bringup/config/slam.yaml`。恢复配置后需单独重启 SLAM 才会生效；本轮没有执行回滚。

当前候选配置 SHA256：`789aa77ae1838d8b20bf1d6f9cb6e6516ab84704256f96f5b27197aecc7ebfe0`。
