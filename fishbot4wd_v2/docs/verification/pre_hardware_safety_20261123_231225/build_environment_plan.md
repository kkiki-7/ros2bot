# 固件构建环境恢复计划

## 当前证据

- `platformio.ini` 固定 `espressif32@6.8.1`、Arduino、micro-ROS custom transport/Humble；没有修改。
- 历史依赖记录：Arduino Core 2.0.17、ESP-IDF 4.4.7、Xtensa GCC 8.4.0+2021r2-patch5。
- DEV-ENV-A 的 PlatformIO Core 6.2.0 独立 venv 可复用，项目配置解析已通过。
- 当前没有 `.pio`、用户 PlatformIO 包缓存或本地 Espressif32 平台包。
- 五项 Git URL 未固定 commit。F10-A1 记录了历史提交：MPU6050_light `d3e10a2545b03cfb874a9faaf4fc125d02d98421`、ESP32-TWAI-CAN `01251a430f40f487d55ce7d472feee9702e7d7b6`、Esp32McpwmMotor `145c06da90599769419abd46d858f17b4f018929`、Esp32PcntEncoder `7cce8d01fa2d343878f3e70c71d95cb51a387316`、micro_ros_platformio `cfee17faffaa532363b7151dd13af6a85c69d3c1`。这些提交来自历史包证据，尚未写入配置。
- 历史网络记录为 GitHub Git reset/timeout、codeload timeout；没有采用镜像或关闭 TLS。

## 本轮有限网络复核

2026-11-23 23:13 左右仅执行一次 DNS、TCP 443 和 HTTPS HEAD 探测，没有下载内容：

- DNS `github.com` 成功解析到 `104.244.46.165`。
- TCP `github.com:443`：`TcpTestSucceeded=False`。
- `curl --connect-timeout 5 --max-time 8 -I https://api.github.com`：8 秒内连接超时（实际 curl 报告约 5 秒）。
- PowerShell 中没有发现 `HTTP_PROXY`、`HTTPS_PROXY` 或 `ALL_PROXY` 环境变量。

因此当前可区分为“DNS 可解析、TCP/HTTPS 不可达”，不能归因于提交不存在或版本冲突；本轮不重复尝试、不下载工具包、不切换代理或镜像。

## 恢复顺序（未来执行）

1. 用户提供可信 GitHub/内部镜像或五项已核验固定提交归档；记录 URL、commit、归档 SHA256 和大小。
2. 只在独立 PlatformIO Home 中检查缓存和磁盘空间；不触碰用户 `.platformio`。
3. 先获取五项库并验证提交，再按 `espressif32@6.8.1` 安装历史平台、Arduino、ESP-IDF、Xtensa/RISC-V 包；禁止升级版本。
4. 运行 `pio project config`，保存完整依赖清单；再运行一次干净的 `pio run`，保存 ELF/MAP/BIN、编译器版本、RAM/Flash 和 SHA256。
5. 在构建成功后重新运行受影响的 host 测试和可用 Sanitizer；不要把配置解析或部分编译当完整构建。
6. 由用户另行授权时，才考虑烧录或板端验证；本阶段不烧录。

## 依赖缺失清单

| 项目 | 状态 | 缺失/风险 |
|---|---|---|
| 五个 Git 依赖 | BLOCKED | URL 未固定提交；当前网络无法可靠获取历史 commit |
| `espressif32@6.8.1` | 未缓存 | 需要约 0.9 MB 平台元包及配套工具 |
| Arduino Core 2.0.17 / IDF 4.4.7 | 未缓存 | 约数百 MB，历史版本需逐包核验 |
| Xtensa GCC 8.4.0 | 未缓存 | 没有交叉编译器，不能生成固件 |
| 复现元数据 | PARTIAL | 无 Git 仓库；须使用依赖 SHA、输入哈希和归档 manifest |

本阶段未安装、升级、下载上述组件，也未修改依赖声明。
