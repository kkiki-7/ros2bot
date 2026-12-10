# Agent 受限取证改进实施记录 — 2026-11-19

当前状态：**管理员安装已完成，生产受控验收与安装后权限核对均通过。**

## 结果与改动

根据阶段 0、1A、1B-A1 及启动器隔离测试的结论，将普通用户启动器和 root 取证拆开。新入口仍只检查/复用现有 Agent；固定 root 助手仅通过 Docker GET 和限定进程的 proc 文件证明本机 Agent 持有 UDP 8888。缺少或不稳定的证据返回非零，不自动创建容器。

源代码与安装/回滚说明：`tools/agent_guard/README.md`。

已实现：

- 固定无参数 sudo 助手、root 管理的实现和目录检查、隔离 Python 导入。
- 固定镜像、容器配置、完整容器 ID、进程代次、命名空间、cgroup、祖先、socket FD 的双快照及最终复核。
- HTTP/进程文件读取上限、总时限和限定 JSON 输出；不输出环境变量、完整命令行、Docker 原始响应或任意文件。
- UID1000 的真实 flock、防符号/硬链接、已有锁模式保持、严格 umask 下新锁 0600。
- JSON 严格类型、固定目标、boot_id 和单调时间校验。
- 安装前 SHA、所有权和目标冲突检查；先验证 sudoers，后发布，最后接入启动器。普通异常和 SIGINT 的事务清理；回滚先撤权，再恢复当前安全脚本。
- root 状态目录保留本次接入前备份、校验清单和回滚程序；原始备份不覆盖。

## 实际验证

Ubuntu：`kiki@192.168.1.126`，UID1000，Python 3.14.4，sudo/visudo-rs 0.2.13。

- **96 项隔离测试全部通过，无跳过。** 其中 76 项取证/启动器测试，20 项安装/回滚测试。
- 4 项真实 Linux UID1000 锁测试通过；覆盖严格 umask、同一 inode、并发占用、符号/硬链接、FIFO、已有权限异常。
- 容器或 PID/FD 变化、最终复核竞争、外来 UDP、多绑定、错误镜像/配置、权限不足、超时和超限均在伪环境验证。
- 安装中断后撤销规则、原备份保护、先撤权再恢复、拒绝删除被替换 inode 均通过。
- Ubuntu 原生 `visudo -cf fishbot-agent-evidence.sudoers`：`parsed OK`。
- Bash/sh 语法检查通过，交付文件逐项完成传输 SHA 核对。
- 安装前普通 kiki 直接运行安装器退出 77，未写 root 路径；当时正式新目标均不存在。

测试没有连接生产 Docker、读取真实 Agent 进程或发送机器人指令。隔离测试不替代正式安装后的生产受控验收。

## 基线与当前生产状态

安装前最后一次只读核对：

| 文件 | SHA256 | 元数据 |
|---|---|---|
| `/home/kiki/start_agent.sh` | `47237d859265243f8bebcb73fc74a04bef294b171fe5ebce47de33f6a79ec4be` | UID/GID1000，0755，单链接 |
| `/home/kiki/start_agent.sh.stage1b-a1.bak` | `afd61fba44997b075aaf2f068508d629763f6e526723035f2171397feb5fc86d` | UID/GID1000，0755，单链接 |

以上表格记录安装前版本。安装后 `/home/kiki/start_agent.sh` SHA 为 `06f4f0141be8cadbda6727d0139e2a15eb0609e055b141ae0f66bf0eb48a53a8`，UID/GID1000、0755、单链接。安装后的生产启动器受控调用一次，返回 `READY_LOCAL: REUSED`。此前阻断普通 kiki 的 root 进程取证已通过限定助手完成；当前只读复用路径验收成功。本次未改变 Agent 容器生命周期、ROS 参数或固件，未发送机器人运动命令。

新版本各源文件完整 SHA 见 `tools/agent_guard/MANIFEST.json`。启动器前后差异见本目录 `start_agent.diff`；接入前安全脚本的只读副本见 `start_agent.pre-integration.sh`。

## 部署与验收

完整包：`/home/kiki/agent_guard_20261119_v1`。

最终交付清单 `CHECKSUMS.sha256` 自身 SHA256：`c6f69a8179acba5070d4465b7f590673f576814f4d60a74f5bfb4a252ab40f78`。共 11 个被校验文件。

管理员本机安装命令：

```bash
sudo /usr/bin/python3 -I -B /home/kiki/agent_guard_20261119_v1/install_guard.py
```

用户已在 Ubuntu 本机执行上述命令并提供 `INSTALLED: no Agent, Docker lifecycle or robot command was executed` 输出。管理员认证用于写入 root 管理的 `/usr/local`、`/etc/sudoers.d` 与 `/var/lib`；密码未通过聊天或 SSH 交给代理。

已以普通 kiki 执行：

```bash
/usr/bin/python3 -I -B /home/kiki/agent_guard_20261119_v1/verify_deployment.py
```

验收脚本核对已安装文件和 root 元数据，通过无参数助手各取一次前后证据，中间只运行一次生产启动器，退出 0 并输出 `ACCEPTED_LOCAL`。容器 ID、镜像、StartedAt、RestartCount、init/Agent start_ticks、socket inode/FD 在本次验收前后保持一致。

安装后于 UTC `2026-11-19T13:32:04`（北京时间 21:32）补充核对：

- root 助手、实现与启动器实现的 SHA、UID/GID、模式、单链接与清单一致，所有特权路径和父目录对 kiki 不可写。
- sudoers 文件为 root:root、0440、单链接；未尝试读取 kiki 无权读取的规则内容。
- 使用 `sudo -n -k -- /usr/local/sbin/fishbot-agent-evidence` 忽略认证缓存，成功取得 `READY_LOCAL`。以相同选项携带 `8888` 或 `--pid 1` 均被 sudo 拒绝：退出 1、标准输出为空；助手未执行。
- 不经过 sudo、直接给助手传 `8888`，独立参数检查退出 64，输出 `NO_ARGUMENTS_ALLOWED`。
- 原始备份 SHA 与安装前一致。`/var/lib/fishbot-agent-guard` 为 root:root、0700，普通 kiki 不可进入；内部回滚备份未越权读取。

当前 Agent 证据（本次验收前后与补充核对一致）：

| 字段 | 值 |
|---|---|
| boot_id | `c42bf88e-26b1-41aa-a7b5-514cc2ad297a` |
| 完整容器 ID | `ed89f7e4ddf0024cd14bd31b0160f482c4f7be67ccdfe207716a5c480bed5756` |
| StartedAt | `2026-11-19T13:27:38.78755381Z` |
| RestartCount | `0` |
| init PID / start_ticks | `2318` / `2015` |
| Agent PID / start_ticks | `2462` / `2446` |
| UDP 8888 inode / FD | `39551` / `3` |

当前启动时间和 PID 与此前历史采样不同，“保持一致”仅指本次验收前后。验收结果与权限核对详见本目录 `acceptance.json`，补充核对程序为 `postinstall_check.py`。

回滚命令：

```bash
sudo /usr/bin/python3 -I -B /var/lib/fishbot-agent-guard/20261119-v1/install_guard.py --rollback
```

只回滚本次组件；恢复 SHA 为 `47237d...ec4be` 的安全脚本，不执行历史原始脚本。

## 已知边界

本机成功只证明 Agent 持有目标 socket；不证明机器人、`/odom`、雷达或 ROS 数据正常，也不排除其他进程共享同一 socket inode。账号已有 Docker 写权限不在本次收紧范围。断电/SIGKILL 和文件系统写入故障可能需要人工恢复；安装状态与备份保留供核查。
