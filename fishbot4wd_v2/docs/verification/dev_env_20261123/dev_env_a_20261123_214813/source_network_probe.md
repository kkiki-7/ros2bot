# DEV-ENV-A 来源连通性记录

日期：2026-11-23（Asia/Shanghai）。本机已通过 GitHub REST API 读取并确认 F10-A1 历史依赖提交 SHA，但 Git transport 与 codeload 下载端点不可用。

观察到的错误：

- `git ls-remote https://github.com/fishros/MPU6050_light.git HEAD`：`Recv failure: Connection was reset`。
- `git ls-remote https://github.com/handmade0octopus/ESP32-TWAI-CAN.git HEAD`：连接 `github.com:443` 超时。
- `codeload.github.com` HEAD/Range 请求：连接超时。

没有切换到第三方镜像，没有尝试绕过 TLS，也没有启动 PlatformIO 平台包下载。由于项目配置中的 Git 依赖未固定提交，不能让 PlatformIO 从当前默认分支解析并宣称复现历史依赖。
