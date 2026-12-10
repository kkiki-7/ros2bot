# FishBot Agent 受限取证与安全复用

本次改动解决普通用户 `kiki` 无权读取 root Agent 的 `/proc` 证据，导致安全启动器无法确认 UDP 8888 归属的问题。它检查、复用现有 `micro_ros`，缺失或证据不完整时返回非零；不创建、删除、启动或重启容器，也不发送小车运动指令。

## 代码与权限边界

| 文件 | 作用 | Ubuntu 安装位置 / 权限 |
|---|---|---|
| `start_agent.sh` | 普通用户入口，保留无参数和 `8888` 调用兼容 | `/home/kiki/start_agent.sh`，kiki:1000，0755 |
| `launcher.py` | UID、固定端口、真实 flock、root 路径和 JSON 校验 | `/usr/local/libexec/fishbot-agent-launcher.py`，root:root，0644 |
| `fishbot-agent-evidence` | 无参数的 root 入口，固定隔离 Python 解释器 | `/usr/local/sbin/fishbot-agent-evidence`，root:root，0755 |
| `evidence.py` | 固定 Docker GET 与限定 PID 的 `/proc` 只读取证 | `/usr/local/libexec/fishbot-agent-evidence.py`，root:root，0644 |
| `fishbot-agent-evidence.sudoers` | 仅放行 kiki 无参数运行指定助手 | `/etc/sudoers.d/fishbot-agent-evidence`，root:root，0440 |
| `install_guard.py` | 本机管理员安装、失败恢复和显式回滚 | 完整安装后另存一份于 root 管理的状态目录 |

sudoers 仅授予以下调用，不授权安装器、整个启动器、Python、Bash 或 Docker：

```sudoers
kiki ALL=(root) NOPASSWD: /usr/local/sbin/fishbot-agent-evidence ""
```

助手自身也拒绝所有参数。固定使用 `/usr/bin/python3 -I -B`；不从用户目录加载模块，不接受 PID、容器名、文件路径、环境配置或标准输入。助手不启动子进程，Docker 接口只允许固定 GET 查询。HTTP 和 proc 单次读取有大小限制；总取证时限 30 秒，单次 Docker 查询 3 秒，JSON 输出不超过 16 KiB。启动器对受控助手输出完成捕获后再检查长度，并设 35 秒超时。

证据绑定完整容器 ID、固定镜像 ID、启动时间、重启次数、进程 start_ticks、命名空间、cgroup、进程祖先、Agent 可执行文件、UDP socket inode 和实际 FD。两次相隔 0.5 秒的采样与最终复核必须一致。拒绝 PID 复用、容器重建、多重绑定、外来 socket、证据消失或不可读。

`READY_LOCAL: REUSED` 仅证明采样期间本机 Agent 持有目标 socket。它不证明机器人在线、`/odom` 正常、ROS 数据健康，也不声称排除其他进程共享同一 socket inode。`kiki` 已有 Docker socket 写权限；本改动限制新增 sudo 接口，不能消除账号已有的 Docker 权限。

## 安装前的版本约束

安装器只接受以下当前启动器 SHA256：

```text
47237d859265243f8bebcb73fc74a04bef294b171fe5ebce47de33f6a79ec4be
```

历史原始备份 `/home/kiki/start_agent.sh.stage1b-a1.bak` 必须仍为：

```text
afd61fba44997b075aaf2f068508d629763f6e526723035f2171397feb5fc86d
```

该历史脚本含无条件容器删除/创建逻辑，保留用于追溯，不作为本次回滚目标，也不要执行。新的回滚备份为 `/var/lib/fishbot-agent-guard/20261119-v1/pre-integration-start_agent.sh`，root:root 0600，保存当前安全启动器。

安装器核对清单、文件类型、所有权、目录和旧 SHA；目标已存在则拒绝覆盖；先由系统 `visudo` 验证规则，再发布 root 文件与授权，最后接入普通用户启动器。常规异常会撤销新规则、恢复接入前脚本并移除已发布文件。遇到断电或 SIGKILL 无法保证自动恢复，需检查保留的 root 状态目录。不会自动启动任何业务进程。

## Ubuntu 验证与安装

暂存目录：`/home/kiki/agent_guard_20261119_v1`。在此目录执行：

```bash
cd /home/kiki/agent_guard_20261119_v1
sha256sum -c CHECKSUMS.sha256
/usr/bin/python3 -I -B -m unittest discover -s tests -v
/usr/sbin/visudo -cf fishbot-agent-evidence.sudoers
```

审阅代码后，在 Ubuntu 本机终端输入管理员密码安装：

```bash
sudo /usr/bin/python3 -I -B /home/kiki/agent_guard_20261119_v1/install_guard.py
```

安装器不获取或保存密码。`MANIFEST.json` 和 `CHECKSUMS.sha256` 用于核对传输和版本，不是独立的数字签名。

安装完成后，应由 kiki 验证助手的无参数授权、带参数拒绝、root 文件不可写和完整只读归属，再进行一次启动器受控验收：

```bash
/usr/bin/python3 -I -B /home/kiki/agent_guard_20261119_v1/verify_deployment.py
```

验收脚本仅运行一次 `/home/kiki/start_agent.sh 8888`，前后核对同一容器 ID、StartedAt、RestartCount、进程 start_ticks 和 UDP inode/FD。缺少 Agent 时预期退出 20，输出 `NOT_FOUND_AUTO_CREATE_DISABLED`；任何失败都不应输出 `READY_LOCAL`。

## 回滚

成功安装后运行以下固定 root 状态副本：

```bash
sudo /usr/bin/python3 -I -B /var/lib/fishbot-agent-guard/20261119-v1/install_guard.py --rollback
```

回滚先核对所有待恢复/删除文件的 SHA 和元数据，撤销新增 sudoers 授权，再恢复 SHA 为 `47237d...ec4be` 的安全启动器，移除新增 root 组件。保留状态、备份和 flock 锁 inode。若相关文件已被后续修改，自动回滚会拒绝操作，避免覆盖新版本。Agent 容器、用户组、Yama、`/proc` 挂载与 ROS 配置均不在此工具的操作范围内。

## 测试边界

`tests` 使用伪 Docker、伪 proc 和临时文件，不连接生产 Docker，不读取真实目标进程，不产生 ROS 命令。真实锁测试仅在 Linux UID1000 执行。通过隔离测试不等于已完成生产验收；以实施记录中的安装和验收状态为准。
