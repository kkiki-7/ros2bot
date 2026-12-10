# 当前阻塞项

## P0：安全与硬件资料

1. 没有已验证的独立电机动力隔离/急停链路；用户已确认电机和传感器不能分开供电。未取得安全台架前禁止上电诊断和运动。
2. H 桥/驱动器型号、原理图、使能/制动/故障真值表缺失，不能判断 GPIO 两线输出的电气默认状态或设计 `EN/STBY` 禁动。
3. ESP32-S3 精确 revision 缺失；无法选择匹配 TRM/Errata 并结束 PCNT silicon 语义不确定性。
4. 编码器规格、最大边沿率和可追溯参考计数器缺失；无法确定采样窗口或累计方案边界。

## P1：构建复现

5. 五项 Git 依赖在 `platformio.ini` 中未固定 commit；当前网络历史上对 GitHub Git/codeload reset/timeout。没有可信归档时，不能恢复完整构建。
6. Espressif32/Arduino/ESP-IDF/Xtensa 包未缓存；配置解析通过不代表可编译。
7. 工程没有 `.git` 元数据；必须用文件级 SHA、依赖提交和归档 manifest 维持复现。

## P2：验证边界

8. ASan/UBSan 运行库缺失，153 组历史通过均为未插桩主机测试。
9. Ubuntu ROS `src/install` 与运行时图不在 Windows 可见范围；不能确认部署 parity 或当前端点。

解阻顺序：先 P0 安全隔离和资料，再 P1 构建输入，最后 P2 诊断与台架。任何阻塞未解除都不允许进入 `MOTION-ACCEPTANCE`。
