# 基线记录

- RUN_ID：full_system_optimization_20261123_232833
- 工程：E:/ROS2开发/fishbot4wd_v2
- 时间：2026-11-23，Asia/Shanghai
- Git 元数据：未发现 .git；本轮使用文件级 SHA256 作为回滚基线。
- 原始基线清单：baseline.json

本轮修改前已记录的关键文件 SHA256：

| 文件 | 修改前 SHA256 |
|---|---|
| tools/mapping_checkpoint.py | 6deede2eaeec47535d4cec41b06e6149f187bcada97d81d9ce0697b974aea1ba |
| tools/save_mapping.sh | d115a128c9cfa7c6431cdf7afea93d230a8e07e8fc700900dd9583b3c98efe99 |
| tools/start_mapping.sh | d03d166c17f9863e71268f934b8503b87553d31af51ed1666710310848b42ab2 |
| tools/start_description.sh | 370248e52f8e08b40e44992d7cba68a045dc607bd016c300ce96f6a3e881251b |
| tools/start_autonomy.sh | 557babd6fe63bad932f4d709973e38c2d4a309bc6b4feb24fc0731c0c7940536 |
| tools/start_laser.sh | 29b28e6a3b7ac672efae7c4fc25536eae07055bf1fe803ff9b7cd78a3520f073 |
| extra_packages/fishbot_autonomy/launch/exploration.launch.py | ebcaa9137ac53ceccfdd532c9a7bfbbf42c4638ef715dd36564f89cac808c033 |
| tools/test_mapping_checkpoint.py | 47c191e14615ded46617d91fa1d93917c68c2348a49851b1f6b21938a347f5a6 |

不可变安全基线：Gate 默认禁用、Explorer 默认禁用、allow_reversing: false、F03 故障锁存、F10 trusted=false/coherent=false 均保持。
