# FishBot 固件启动、配置与传感器边界软件批次

- RUN_ID：`guards_20261122_231050`。
- 开始：2026-11-22T23:10:50+08:00；结束及文件清单见 `summary.json`、`manifest.json`。
- Windows/Ubuntu 实际机器时区为 UTC+08:00（Asia/Shanghai）；与客户端环境提示 America/Phoenix 不同，记录保留实际时区。
- Windows 根目录：`E:/ROS2开发/fishbot4wd_v2/`；Ubuntu 固件工程：`/home/kiki/fishbot4wd_v2/`。权威 ROS 工作空间 `/home/kiki/fishbot_ws/src/` 及 install 本批未改。
- 基线继承 F19/F07/F14 候选代码及历史恢复/建图/定位隔离证据，不重跑无变化的旧测试。
- 现场边界：按用户最后确认整车断电；不能分供电、不能断开电机动力连接，没有已验证独立硬件禁动急停。不要求拆线/上电，不烧录。

## 本批完成的具体修补

| 项目 | 最小文件/函数范围 | 完成边界 |
|---|---|---|
| 串口边界 | `src/fishbot_config.cpp` 的 split_str/loop_config_uart | 32字节字段留NUL、512字节行边界、非法字节/多等号/空key拒绝；溢出整行丢弃到换行，避免将后缀当命令；CRLF支持；错误时清输出 |
| PID值校验 | 上述文件新增 valid_config_value，include声明；ROS/串口调用处 | 三个增益必须为可完整解析的有限float；拒绝溢出、下溢、尾随垃圾与未知pid_键；outlimit与既有整数getter一致且在驱动百分比0—100内。其他键仅保留现有长度/非空约束，不声称完整键语义校验 |
| 固定配置字符串 | `src/fishbot.cpp` 两种transport初始化 | 4块101字节固定缓冲、size=0/capacity=101，替代服务字符串初始化分配；未声称整个micro-ROS无动态分配 |
| 启动失败传播 | setup_fishbot_transport、`src/main.cpp` setup/loop/通信任务及include声明 | UDP/串口实际返回值传播，未知模式失败；硬件setup失败不启动控制；任务创建/传输setup失败通过atomic锁定控制入口，控制任务写零并清命令；不自动解除锁定 |
| 完整传感器快照 | `src/fishbot.cpp` 控制任务尾部与发布回调 | 控制核采集位姿/四轮/IMU，短临界区提交，通信核仅读整组副本；尚未有首份快照时不发布；锁内无I/O/NVS/发布 |
| 快照时间戳 | 同上 | odom/IMU使用快照采集时的Agent epoch，不在发布时重打新戳。它是控制周期取样时刻，不声称编码器/IMU硬件同步采样；`/wheel_speeds`仍无header |
| IMU SI单位 | `lib/Imu/ImuDriver.cpp` getImuDriverData | 已安装MPU6050_light的MPU/LSM分支输出deg/s、g；转换成rad/s、m/s²。姿态和getYaw旧语义保留；不调轴向/协方差、不启用融合 |
| 电机输出数值边界 | `src/fishbot.cpp` Twist与控制循环 | 空Twist/非有限逆解拒绝；非有限目标、测量或PID输出写四轮零并清命令；先检查全部四轮再输出；PWM限制±100百分比接口范围，避免非法float向整数转换 |

0—100与±100来自MCPWM百分比接口，不是新增实车车速、制动力、堵转或安全运动阈值。有限的负增益等数学上可解析值没有被自动当成安全调参值，物理范围仍待决策和测量。没有写入任何配置值或改变标定。

生产文件共6个：`src/fishbot.cpp`、`src/fishbot_config.cpp`、`src/main.cpp`、`include/fishbot_config.h`、`include/fishbot.h`、`lib/Imu/ImuDriver.cpp`。另扩展配置测试工具并新增解析/启动/快照/IMU/控制原生支架与验证入口；架构进度文档同步更新。没有大规模移动任务或更换通信架构。

## 验证结果与证据口径

| 类别 | 结果 | 最终证据 |
|---|---|---|
| 配置/四轮交接原生检查 | 26组PASS，含非法文本/NaN/Inf、限幅语法、固定缓冲与既有受影响应答路径 | `config_green/` |
| 串口解析原生检查 | 10组PASS，含2000轮确定种子的随机输入、字段/行越界、换行后恢复 | `parser_green/` |
| 启动失败原生检查 | 7组PASS，假任务/电机输出；启动锁定、任务创建失败、未知模式 | `startup_green/` |
| 快照原生检查 | 4组PASS，含20000次完整快照并发与重复读取保留时间戳 | `snapshot_timestamp_green/` |
| IMU真实驱动原生检查 | 4组PASS，编译生产ImuDriver.cpp，替代底层getters；SI数值与旧姿态语义 | `imu_green/` |
| 控制边界原生检查 | 10组PASS，编译真实控制/Twist函数，假PID/运动学/电机 | `control_green/` |
| 原生总计 | 61组，不重复计算中间快照测试；全部带ASan/UBSan，控制支架另启float-cast-overflow | 各report.json/tests.log |
| 静态检查 | 6个Python入口AST检查通过；人工核对diff、实际依赖API、固定字符串反序列化容量边界 | `review/`、`static_review.json`、`dependency_evidence/` |
| 完整固件 | PlatformIO PASS，15.92s；RAM 114152/327680，Flash 898909/2097152 | `platformio_control_build.log`、`firmware/` |
| 本批纯Python业务逻辑/隔离ROS | 未新增运行；继承历史有效证据，没有把原生C++当作ROS集成 | null，原因：未改主机业务逻辑 |
| 真实链路静止检查 | BLOCKED | null，原因：既定硬件禁动前提不满足 |
| 固件烧录/真实配置服务/实车运动 | NOT_TESTED | 未执行upload、未连接串口、未调用ROS服务、未发送运动 |

配置、启动等早先通过的函数在后续修改中未变化，`evidence_reuse.json` 对照实际函数体/区域SHA证明其不受后续补丁影响，因此未为形式重复运行。6个原生入口的实际命令和源码哈希在各report.json中，临时编译目录不要求保留，生产源码与支架另存sources/。

修改前失败证据：`parser_red/` 为字段越界/ASan失败；`pid_red/` 为旧保存路径接受非法PID；`startup_red_fixed/` 为传输初始化固定返回成功；`imu_red/` 为原deg/g数值不符合ROS SI；`control_red_fixed/` 为原Twist路径接受非有限逆解结果。快照缺少跨核互斥由原生产代码直接证实，没有伪造确定发生的实车混读。

保留失败尝试：startup_red第一次因为旧setup_success变量触发Werror，随后只对旧源关闭unused-but-set-variable后得到正确红测；platformio_final_build因显示接口非const引用失败，已改用发布任务本地快照的可写引用；control_red首次选择了不含新增stop函数的旧整文件，工具增加单独旧Twist输入后得到正确红测。中间日志全部保留，不将这些失败归为硬件故障。

## 当前环境与未测字段

- SSH严格主机校验连接 `.126` 成功；Ubuntu hostname、日期、Agent容器状态及进程见 environment_final.txt。
- 原micro_ros Agent保持运行，host网络，UDP8888；started时间仍为2026-11-22T12:37:29.221949984Z，未重启。
- recovery.py源码/install SHA均为 `2c7da49c1110dda62a8ecf1eef9dddfa474b43fe9d0a0e87f525c928a948715b`，本批未修改。
- 本批没有启动SLAM、Nav2、雷达驱动、Gate、Explorer或隔离ROS节点。没有采集真实Domain0端点/话题/TF，不能声称ROS图为空或cmd_vel已实测全零。
- 参数、端点数、CPU、电量、TF、实际传感器频率/最大间隔/地图与现场运动记录均为null，原因是本批仅离线验证，未进行真实机器人采样。没有新地图。

## 尚未闭环与后续顺序

1. F01：控制循环仍含显示、I²C、IMU、电池读取，任务自己阻塞时同循环500ms检查不能独立保证停车。新软件入口锁定和PWM零值均不能代替硬件禁动。下一项优先审查控制/I/O隔离及独立健康保护，必须保留真实执行时延/阻塞故障台架门槛。
2. F02：未实现完整编码器异常、堵转/超速检测和应用级严重故障锁存。非有限值路径清命令后可接受后续新指令，不能声称完成F03重新授权。没有根据编码器零速识别真实碰撞。
3. F06：底层电机/显示/编码器API部分无返回值，setup_fishbot仍非完整硬件自检；不把新入口return检查当成硬件初始化全部可诊断。
4. F07/F19：没有完整配置注册表/其他键语义、实测物理增益范围、应用版本号/读回或板端时序验收。原NVS值没有迁移/重写，不声称已存旧值已被清理。
5. F09/F10/F11/F12：异常dt、PCNT累计快照、PID时间基准和外部精度仍未验；快照只解决已列出的发布侧共享读取。显示状态等其他共享对象未因此获得整体线程安全证明。
6. F13：不重打发布戳仅局部改善；时间同步失败、Agent时间跳变、TF主机重打戳、scan真实采样时刻、硬件轮询延迟仍需实测。控制阻塞时可能重复发布旧快照，但保留旧采集戳供新鲜度检查，不声称已完成诊断计数。
7. F15：真实芯片身份、LSM底层寄存器/量程、轴向、安装、偏置/协方差、IMU新鲜度与融合未闭环。SI数学转换不证明实际硬件数值正确。
8. F05/F14/F20：会话根因、完整UDP包边界和长期网络、Git/完整依赖锁定/干净构建复现仍待完成。包清单、源码/二进制SHA只是候选版本证据。
9. V01—V10及有效A/B、长时建图、真实静态导航/续建仍未获得本批实车证据。整车保持断电，当前设备不能满足独立禁动门槛，实车阶段暂停；不再次要求用户拆线或分供电。

## 回滚与候选固件使用边界

修改前Windows/Ubuntu生产源码已逐文件核对SHA；before/与before_*json保留基线，sources/与changes.json记录候选版本。回滚时只恢复本批6个生产文件并pio run重建，保留更早F19/F07/F14基线；不要整包覆盖工作空间。若保留本批传感器快照，其相关修改应作为同一组恢复，避免只还原类型/声明导致构建不一致。测试工具可停用，地图、历史证据和配置均不删除。

firmware/只用于留证，不是烧录授权。固件未进入板端，也未完成硬件故障注入、停距/锁存/时间链测试，不放行扩速或长时运动。没有自动上电、停启Agent、修改用户SSH信任记录或恢复已取消的标定任务。
