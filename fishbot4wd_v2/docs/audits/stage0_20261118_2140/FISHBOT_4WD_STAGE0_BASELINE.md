# FishBot 4WD 阶段 0：权威版本与静态基线

日期：2026-11-18（北京时间）。本轮查询开始于21:40；每组证据保留UTC采集时刻。任务来源为用户最新《FishBot 4WD 阶段0》指令；本文件的F01—F18使用该指令编号，与之前全系统报告的F编号不同。

本阶段只建立基线。只在本次新建的专用审查目录中生成本文件及 FISHBOT_4WD_STAGE0_NEXT_ACTIONS.md。未修改生产源码、配置、参数、已有报告、依赖或容器；未构建、刷写、请求上电、打开板端串口、发送 /cmd_vel、导航目标或运动启用请求。SHA-256是对文件字节的指纹，不记录文件中的凭据值。

## 1. 项目环境概览

证据分类：**已证实**表示本轮源文件/哈希/查询直接支持；**有证据支持但未完全验证**表示已有日志或源码路径，但缺运行或硬件闭环；**推测**仅列可能性，不作事实；**当前无法验证**列出缺少条件。`BLOCKED - 等待硬件条件`不等于代码失败。

| 范围 | 本轮结果 | 边界 |
|---|---|---|
| Windows | E:/ROS2开发/fishbot4wd_v2；系统为Windows主机，PowerShell | 未全盘扫描个人目录；仅检查已知开发目录及工程内备份 |
| Ubuntu | Ubuntu 26.04.1 LTS；kernel 7.0.0-43-generic；192.168.1.126 | 172.17.0.1是docker网桥地址，不能用作板端服务器地址 |
| ROS 2 | /opt/ros仅lyrical；查询shell显式source Lyrical、fishbot_ws、ydlidar_ws | 不是从未过滤的环境变量全集推断 |
| 机器人 | 用户本次说明无电池，未为审查请求上电 | 21:37有新XRCE会话，设备归属与传感器健康仍无法确认 |
| 运动 | gate disabled；8秒观察158条/cmd_vel均零；explorer ready_disabled | 零速度由已有gate发布，审查节点只订阅，不发送控制 |
| 交付 | 两份Markdown，内嵌清单和证据摘要 | 不另建JSON/CSV、脚本、备份、Git仓库或工程副本 |

过程偏差：首次全文读取旧AGENTS.md时，其中的历史Wi-Fi凭据进入了工具输出，这不符合本阶段的凭据读取限制。之后改为非敏感字段白名单与事件筛选；不在本报告复述凭据，也未写入新文档、提交或修改任何凭据。该偏差如实记录，不能将本轮说成完全没有接触过敏感内容。

本轮证据：Q1 Windows清单 2026-11-18T13:40:43.8878500Z；Q2 Ubuntu目录/清单 2026-11-18T13:41:28.593624+00:00；Q3 ROS被动观察 2026-11-18T13:43:01.868302+00:00；Q4 Docker/进程/日志 2026-11-18T13:45:08.674395+00:00；Q5安装依赖/源码复核 2026-11-18T13:46:38.667300+00:00；Q6运行参数复查 2026-11-18T13:47:04.317621+00:00；Q7旧工程/备份/框架 2026-11-18T13:48:57.586939+00:00。所有查询均为本轮重新执行；旧报告仅辅助定位，不当作当前状态。

## 2. Windows与Ubuntu工程目录

| 编号 | 实际路径 | 用途/状态 | 版本管理 |
|---|---|---|---|
| W | E:/ROS2开发/fishbot4wd_v2 | Windows完整开发副本；固件、ROS包、tools、地图、文档 | 无.git，.github不等于Git仓库 |
| U | /home/kiki/fishbot4wd_v2 | Ubuntu固件工程、.pio缓存/产物；含部分旧ROS副本 | 无.git |
| S | /home/kiki/fishbot_ws/src | 当前ROS主要源码；install部分符号链接到这里 | src与工作空间根未见.git；包级仓库需按清单判断，不初始化 |
| L | /home/kiki/ydlidar_ws/src/ydlidar_ros2 | 当前雷达源码；install包含复制产物 | 工作空间src未见.git |
| O | /home/kiki/fishbot4wd | 额外旧固件工程；与v2多处不同 | 无.git；不能当当前构建入口 |
| M | /home/kiki/fishbot_maps | 32个地图/位姿图文件 | 作为数据集单独保留 |
| B | /home/kiki/fishbot_backups | 3个历史备份子目录，共18文件 | 不当运行源码 |

W的backups存在（6个文件，子目录collision_20261117_gate），backup_orig不存在。U的backup_orig存在4文件，backups存在19文件，子目录sensor_recovery_20261117_191951、slam_recovery_20261117_193742、speed015_20261117_201314。B含odom-reconnect-before-20261115、before-autonomy-20261116、lidar-before-20261116。本轮只登记与散列，没有创建备份或证明备份可完整恢复。

同名/相似工程已发现U与O两套；Windows已知开发根下只有fishbot4wd_v2工程目录。此结论限定于已扫描路径，不声称所有磁盘都无其他副本。修改时间可用于定位，不能代替SHA或烧录身份。

## 3. 源码版本与SHA-256对比

清单范围：W的platformio.ini、src/include/lib/boards、extra_packages、tools和maps，共102文件；U同范围排除缓存/安装/备份，共90文件；S 32文件；L 13文件。W/U共同相对路径88个，其中80个字节一致、8个不同。25个固件文件（platformio.ini及src/include/lib/boards）全部一致。附录逐文件列出所属副本、相对路径、大小、UTC修改时间、完整SHA及对照结果。

8个差异均另行比较了CRLF→LF归一化后的SHA，仍不同，不能解释为只有Windows/Linux换行差异。

| 相对路径（W/U） | W与实际工作空间 | U旧副本差异/影响 |
|---|---|---|
| extra_packages/fishbot_autonomy/config/navigation.yaml | W=S，且运行install指向S | U yaw容差3.15，W/S/本轮运行0.35 |
| extra_packages/fishbot_autonomy/fishbot_autonomy/frontier_explorer.py | W=S | U为不同版本；重同步可能回退禁用状态/超时等逻辑 |
| extra_packages/fishbot_autonomy/test/test_safety.py | W与U/S均不同 | U/S test目录旧829字节；S另有包内test_safety.py，测试归属需统一 |
| extra_packages/fishbot_bringup/config/mapping.rviz | W、U、S三者不同 | U 9184字节，W 3101，S/install 1789；入口不同会加载不同界面 |
| extra_packages/fishbot_bringup/config/slam.yaml | W=S=install | U restamp_tf/min_pass_through仍旧值；实际运行true/1 |
| extra_packages/fishbot_description/fishbot_description/odom_tf_broadcaster.py | W=S=install解析文件 | U旧副本1435字节；W/S 1723字节含接收重打戳 |
| extra_packages/ydlidar_ros2/test/test_connection_lifecycle.py | W=L | U旧测试 |
| extra_packages/ydlidar_ros2/ydlidar/ydlidar_node.py | W=L=install内容 | U旧58171字节；W/L/install59627 |

W独有14文件：12个maps数据文件以及tools/restart_motion_board.py、tools/run_distance_calibration.py。U独有2文件：extra_packages/fishbot_bringup/config/mapping.rviz.before_nav_goal_20261117和extra_packages/fishbot_autonomy/fishbot_autonomy/test_safety.py。上述“独有”只针对W/U本次排除缓存后的范围；地图实际在VM的M目录另存。

S还存在fishbot_description/urdf/fishbot.urdf.xacro，W/U无此文件；L的package.xml与W/U不同，L仅声明rclpy依赖等元数据。不能因驱动.py相同就认为整个雷达包相同。

## 4. 建议采用的权威源码副本

**建议将W作为后续统一开发的候选主工程，同时以S/L及实际install建立逐文件例外表；本轮不进行复制或同步。** W包含25个与U一致的固件文件，也包含与实际ROS运行源码一致的主要修复和已保存地图，因此最适合作为完整开发入口。但“最完整”只指本次查验的主工程内容，不表示它包含所有依赖、脚本、地图或运行例外。

| 模块 | 后续候选修改基准 | 理由与待决项 |
|---|---|---|
| ESP32固件 | W（与U 25/25一致）；U是已有构建产物所在地 | 保留双侧原SHA；依赖安装/历史产物不证明板上身份 |
| autonomy主要源码/Nav2配置 | S及W相同文件 | install实指S；test_safety两种布局需单独确认 |
| description/TF | S与W共同版本 | odom TF与URDF的install实指S；新增xacro需说明用途 |
| SLAM配置 | S与W，以及相同SHA的install副本 | U extra_packages内旧副本不能覆盖 |
| 雷达 | L为Ubuntu构建/安装来源，W同版驱动为开发参考 | package.xml例外、复制型install必须同时记录 |
| RViz | 暂不宣布单一权威配置 | open_mapping_rviz.sh读U；mapping.launch读install；W/S/U界面不同 |
| 地图 | M为VM现有全集，W保留4套已复制地图 | W 12文件逐个与M同名文件SHA一致；全集未搬迁 |

固件.bin与.elf的SHA在附录记录。**实际烧录固件版本：当前无法确认。** `{VERSION}`宏、源码文件时间、存在firmware.bin或近期create_client都不能证明板端运行该产物。必须后续有受控上电条件与身份读取方法，不在阶段0推断。

## 5. PlatformIO和依赖静态基线

| 项目 | 本轮实际文件/值 | 证据 |
|---|---|---|
| env/board | fishbot_motion_control_four_driver_v2 | platformio.ini:12,14 |
| platform/framework | espressif32@6.8.1 / arduino | platformio.ini:13,15 |
| transport/distro | custom / humble | platformio.ini:18-19；这是构建配置，非板端版本读回 |
| micro_ros_platformio | cfee17faffaa532363b7151dd13af6a85c69d3c1 | U .pio/libdeps/.../micro_ros_platformio Git提交；本轮只rev-parse |
| MTU | UXR_CONFIG_CUSTOM_TRANSPORT_MTU=2048 | 已生成uxr/client/config.h:60；不把UDP_PROFILE512混作custom值 |
| 依赖锁定 | 5项Git URL未固定提交；SSD1306/OneButton/Time使用版本范围 | platformio.ini:20-28 |
| 板型 | ESP32-S3，4MB flash，ARDUINO_RUNNING_CORE=1 | boards/fishbot_motion_control_four_driver_v2.json:11,43 |

U同时安装了通用framework-arduinoespressif32版本4.30312.261024以及带后缀的3.20017.241212+sha.dcc1105b。**不能把通用目录中的新框架当成现有产物使用的框架。** firmware.elf的只读strings含后者绝对路径；该2.x框架cores/esp32/main.cpp:71创建loopTask（优先级1），:14定义默认8192字节栈。最终栈由宏/构建定义决定，板上实际任务栈和运行优先级仍未测量。未运行pio包解析或构建，因此也不保证未来一次干净构建一定选择相同依赖。

该2.x框架WiFiUdp.cpp:270-274的flush会删除接收缓冲；:47,192,216涉及1460字节缓存/收发边界。源码write末尾调用flush，存在条件性丢弃回复风险；custom MTU2048与底层单包处理需后续独立验证。没有包级证据时不认定为当前断流根因，也不退回MTU512。

Humble/Jazzy/Lyrical组合已有历史互通证据，本轮又看到一次XRCE建会话，仍不足以证明全部接口和长期稳定性。本轮未升级/降级。已安装micro_ros_platformio的repositories.py历史审查定位Humble/Jazzy构建源；本轮未进行新发行版构建验证。

## 6. micro-ROS传输结构

| 函数/位置（U与W一致） | 静态行为 | 基线结论 |
|---|---|---|
| main.cpp:18-24 fishbot_loop_transport_task | setup_fishbot_transport后循环loop_fishbot_transport | 独立通信任务；忽略setup返回 |
| fishbot.cpp:298-321 setup_fishbot_transport | 按NVS传输模式注册UDP/串口；计算setup_success但最终true | 初始化结果被掩盖；未修复 |
| fishbot.cpp:619-645 microros_setup_transport_udp_client_ | IP/port由config getter取NVS/默认；设置WiFi transport | 当前NVS值未读取 |
| MicroRosRwm/micro_ros_transport_wifi_udp.h:37-75 | STA、自动重连、禁休眠，等待最多4×500ms；未连上仍注册返回true | 不是稳定已连接就绪判据 |
| ...wifi_udp.cpp:16-25 open/close | ESP32 begin(locator->port)本地绑定；stop关闭 | 本地8888/目标8888/Agent8888是三个不同角色 |
| ...wifi_udp.cpp:28-43 write | beginPacket(address,port)→write→endPacket→flush | 忽略errcode；flush边界待测 |
| ...wifi_udp.cpp:45-65 read | 按timeout parsePacket，delay(1)让出，再read | 不将函数存在视作报文已经到达 |
| fishbot.cpp:328-403 create_fishbot_transport | 清零句柄/default allocator/support/node/3pub/sub/service/timer/executor；各步检查 | 现有重连修复已在；executor容量3 |
| fishbot.cpp:410-440 destory_fishbot_transport（源码原拼写，负责销毁） | 先executor，再timer/service/sub/3pub/node/support | 部分初始化失败亦清理；不重复指控旧遗漏 |
| fishbot.cpp:500-614 loop_fishbot_transport | WAITING/AVAILABLE/CONNECTED/DISCONNECTED；2s ping，3次失败断开；spin错误重建 | 断开先使运动目标无效；静态路径不等于本轮已走完 |

发布/订阅：odom、imu、wheel_speeds与Twist均best effort；配置服务default；传感器timer按NVS odom_pub_period，默认50ms。allocator/support/entity是生命周期资源，不能仅凭图中的重复名字认定重建泄漏。

新观察到两组同名fishbot_motion_control端点，含不同GID，且21:37新增客户端`.135:47138`。可能是旧会话残留或另一客户端等，**当前无法唯一归因**；没有板端身份/有效数据，不将其写成“两台机器人在线”，也不清理实体来试验。

## 7. 控制任务、底盘和共享数据结构

| 路径/函数 | 已证实结构 | 未验证边界 |
|---|---|---|
| main.cpp:30-41 setup | setup_fishbot后xTaskCreatePinnedToCore；core0/priority1/stack10240 | 不检查任务创建返回值；未观测调度 |
| main.cpp:47-50 loop | delay(10)后loop_fishbot_control；Arduino core1 | 理论节拍，不是严格10ms周期 |
| fishbot.cpp:183-233 setup_fishbot | 配置、OLED、按钮、IMU、电机、PCNT、4PID、运动学、ADC | 硬件初始化结果未形成统一禁动故障态 |
| fishbot.cpp:752-771 Twist回调 | finite检查；m/s×1000；差速逆解；锁内更新四轮目标/received_ms/valid | 无板端物理速度硬限值；Twist无源生成时间 |
| fishbot.cpp:446-478 control | 锁内读目标；500ms过期归零；PCNT→运动学→4PID→PWM | 控制任务自身阻塞时该检查也不运行 |
| fishbot.cpp:480-494 | ADC/OLED/button.tick/imu.update在同控制任务 | OLED约1s刷新一次，I2C最坏阻塞时间未知 |
| fishbot.cpp:689-743 publish callback | 从kinematics读取odom和各轮速度；读取IMU | 跨核多字段无统一采样快照 |
| fishbot.cpp:777-805 config service | 任意key/value保存；PID仅改0/1两路；sprintf应答value误写key | 参数竞态、应答ROS字符串size、保存结果均需后续审查修复 |

指令失效：全局valid初始false；invalid/超时置零；通信DISCONNECTED也invalidate。目标由非零转零时reset保留PID增益，已有修复；零目标直接PWM0，不继续闭环维持轮速0。**PWM0是否滑行/制动、机械停距和紧急断电可靠性：BLOCKED - 等待硬件条件。**

| 轮号 | 代码约定位置 | 电机IN1/IN2 | 编码器A/B |
|---|---|---|---|
| 0 | 左前 | 5/4 | 6/7 |
| 1 | 右前 | 15/16 | 18/17 |
| 2 | 左后 | 3/8 | 20/19 |
| 3 | 右后 | 46/9 | 11/10 |

证据fishbot.cpp:207-214及Kinematics.cpp:210-213,235-239。差速轮缘线速度为mm/s：左0/2=v−ωL/2，右1/3=v+ωL/2；正解相匹配，不应再除轮半径。接线与极性只是代码约定，实物核对未执行。

Kinematics.h:43,47-49：speed_factor uint32、motor_speed int16、last_encoder_tick int64、last_update_time uint64。Kinematics.cpp:118-132：dt uint32，dticks int32，先整数除法再乘，明确损失小数；无dt0保护。signed dticks参与unsigned乘法再窄化int16存在边界/移植风险，不能简化为所有负速必然错误。int64差分窄化int32、编码器累计回绕和PCNT一致快照未有完整策略。

已安装PCNT库已有±100事件累加，不能说没有溢出机制；Esp32PcntEncoder.cpp:117-122硬件计数与ISR accumu_count分开读取，可能得到不一致快照。Kinematics.cpp:150还先截微秒至毫秒；正常32位micros一次回绕在短间隔无符号差可工作，不能宣称必然71分钟出错。

PidController.cpp:24-47积分error_sum+=error、D=last−current，均不考虑实际dt；已有积分±2500夹紧与输出限幅。历史kd0意味着D问题不能直接当成已发生偏航根因。ROS配置只改两轮、串口路径259-283改四轮，接口差异由源码确认；实际是否近期触发未知。

## 8. ROS 2环境与运行来源

查询shell显式按`/opt/ros/lyrical/setup.bash → /home/kiki/fishbot_ws/install/setup.bash → /home/kiki/ydlidar_ws/install/setup.bash`加载，Python用/usr/bin/python3，禁写字节码。查询shell ROS_DOMAIN_ID未设，按默认域发现；真实controller/gate等进程environ已选取核对ROS_DOMAIN_ID=0、ROS_DISTRO=lyrical。不读取/输出环境变量全集。

AMENT_PREFIX_PATH（前项优先）：ydlidar_ws/install/ydlidar → fishbot_ws/install/fishbot_interfaces → fishbot_bringup → fishbot_description → fishbot_autonomy → /opt/ros/lyrical。两个工作空间的build/install目录存在。存在构建目录不证明所有当前源码都已重建。

| 包 | 实际发现prefix |
|---|---|
| fishbot_interfaces | /home/kiki/fishbot_ws/install/fishbot_interfaces |
| fishbot_autonomy | /home/kiki/fishbot_ws/install/fishbot_autonomy |
| fishbot_bringup | /home/kiki/fishbot_ws/install/fishbot_bringup |
| fishbot_description | /home/kiki/fishbot_ws/install/fishbot_description |
| ydlidar | /home/kiki/ydlidar_ws/install/ydlidar |
| slam_toolbox | /opt/ros/lyrical |
| nav2_controller | /opt/ros/lyrical |
| nav2_planner | /opt/ros/lyrical |
| nav2_bt_navigator | /opt/ros/lyrical |
| nav2_map_server | /opt/ros/lyrical |
| nav2_amcl | /opt/ros/lyrical |

| 运行进程 | PID | 执行/配置来源 |
|---|---|---|
| python3 | 27306 | /usr/bin/python3<br>/home/kiki/ydlidar_ws/install/ydlidar/lib/ydlidar/ydlidar_node |
| robot_state_pub | 31490 | /opt/ros/lyrical/lib/robot_state_publisher/robot_state_publisher<br>/tmp/launch_params_a1hlznfw |
| python3 | 31491 | /home/kiki/fishbot_ws/install/fishbot_description/lib/fishbot_description/odom_tf_broadcaster.py<br>/tmp/launch_params_f9nov52q |
| async_slam_tool | 31528 | /opt/ros/lyrical/lib/slam_toolbox/async_slam_toolbox_node<br>/tmp/launch_params_414clgcu<br>/tmp/launch_params_3j1_ijd9 |
| controller_serv | 39697 | /opt/ros/lyrical/lib/nav2_controller/controller_server<br>/home/kiki/fishbot_ws/install/fishbot_autonomy/share/fishbot_autonomy/config/navigation.yaml<br>/tmp/launch_params_ya3gpydh |
| planner_server | 39698 | /opt/ros/lyrical/lib/nav2_planner/planner_server<br>/home/kiki/fishbot_ws/install/fishbot_autonomy/share/fishbot_autonomy/config/navigation.yaml |
| bt_navigator | 39699 | /opt/ros/lyrical/lib/nav2_bt_navigator/bt_navigator<br>/home/kiki/fishbot_ws/install/fishbot_autonomy/share/fishbot_autonomy/config/navigation.yaml<br>/tmp/launch_params_4g39l966 |
| lifecycle_manag | 39700 | /opt/ros/lyrical/lib/nav2_lifecycle_manager/lifecycle_manager<br>/home/kiki/fishbot_ws/install/fishbot_autonomy/share/fishbot_autonomy/config/navigation.yaml |
| velocity_gate | 39701 | /usr/bin/python3<br>/home/kiki/fishbot_ws/install/fishbot_autonomy/lib/fishbot_autonomy/velocity_gate<br>/tmp/launch_params_difuhebw |
| frontier_explor | 39702 | /usr/bin/python3<br>/home/kiki/fishbot_ws/install/fishbot_autonomy/lib/fishbot_autonomy/frontier_explorer<br>/tmp/launch_params_1ap78y62 |

fishbot_autonomy/navigation.yaml、exploration.launch.py、velocity_gate.py，description的odom TF脚本与URDF均经install符号链接实指S。SLAM install配置是复制文件，但与W/S SHA一致，运行临时参数文件也同SHA。雷达install的Python是复制文件，与L/W内容一致；重建前后应重新核对。

读取当前进程参数文件路径及其SHA，而不修改/tmp文件；其值由只读GetParameters查询补证。**鱼bot雷达节点参数服务本轮未成功响应**，protocol/net、8889、laser_type2以现进程argv及已加载源码支撑，不能把源默认写成参数服务读回。控制器第一次查询未取全，复查收到5/5值；不将检查脚本查询问题当产品故障。

## 9. Docker Agent与UDP 8888基线

| 项目 | 本轮值 |
|---|---|
| 容器/状态 | /micro_ros / running |
| 镜像标签 | microros/micro-ros-agent:jazzy |
| 镜像ID/digest | sha256:76b7a4382ea1d34f65027449c518335dea5641154bcaa62bfe84b1691eb33c53 |
| Cmd / 网络 | udp4 --port 8888 / host |
| 重启策略/计数 | always / RestartCount=0 |
| StartedAt UTC | 2026-11-17T11:18:42.912686674Z |
| host进程 | 25223 ros2包装进程 → 25252 micro_ros_agent二进制 |
| UDP监听 | 0.0.0.0:8888；/proc inode835251；容器PID11 fd3 |
| 端口结论 | 当前一个绑定socket归属该Agent；父子进程不是两个Agent实例 |

端口通过ss查询及容器/proc/net/udp与fd链接交叉核实。13:45 UTC的tx_queue为00007BC0，13:48再次ss队列为0；这是时点状态，不据此推断原因。没有杀进程、停止/重启/删除容器或修改策略。当前单一socket不能反推历史errno98当时占用者。

`/home/kiki/start_agent.sh:9-14`仍无条件docker rm -f后创建；:4 set +e，:16总打印启动。只读查看并记录SHA，**未执行**。当前容器与此脚本相符不证明每次重复调用安全。启动脚本自身幂等性与历史内部socket重初始化应分开取证。

日志按docker timestamps保留UTC；扫描当前容器末30000行，仅筛选XRCE/Agent事件，不保存敏感环境或原始完整日志。create_participant事件不是create_node字样，不能用后者0次断言没有节点；节点名另由ROS图证明。

| 事件 | 选定UTC时间与证据 | 判断 |
|---|---|---|
| create_client / establish_session | 2026-11-17T11:19:26.555Z；client_key0x681DDC63，192.168.1.123:47138 | 历史会话成立，47138是源端口 |
| create_participant | 2026-11-17T13:14:45.015Z；0x3B4612D6，participant0x000(1) | 历史DDS实体创建；节点名需ROS发现补证 |
| publisher/datawriter | 2026-11-17T11:19:26.578Z / .585Z等 | 历史有3路publishers及writers |
| subscriber/datareader | 2026-11-17T11:19:26.666Z / .687Z | 历史订阅实体创建 |
| errno98 | 2026-11-18T09:09:07.642Z，port8888 errno98 | 历史EADDRINUSE，冲突瞬间占用者未知 |
| stopped/running | 2026-11-18T09:09:08.143Z先server stopped再running | 同日志服务重建；不等于Docker容器重启 |
| 近期新会话 | 2026-11-18T13:37:40.077Z（北京21:37:40），client0x2D6799FC，192.168.1.135:47138 | 本轮开始前约3分钟有客户端建立会话，身份未核 |
| 近期新实体 | 同日13:37:40.098Z participant；.213/.224Z publisher/writer；.294/.303Z subscriber/reader | 只证明该时刻建实体，非当前数据持续正常 |

日志尾部中create_client12、establish_session13、publishers36、subscribers12、writers36、readers12、bind error14888、server stopped14892、running6；这些是截断尾部内计数，不代表系统全生命周期总次数，也不能以多次create推断内存泄漏。最近一次绑定错误与当前socket归属不是同一时刻证据。

## 10. 话题、节点与被动数据状态

观察8.00秒左右，未向任何控制话题发布。临时观察节点关闭rosout和参数服务，完成后销毁。首轮误订阅了不存在的`/autonomy/status`，因DDS订阅发现短暂使其出现在图中；该订阅随观察节点退出删除，后续复查只剩原有/autonomy/cmd_vel_raw、exploration_status、gate_status。报告不把此观察副作用计入系统话题或功能。

| 话题 | 真实类型 | 发布者→订阅者（排除审查节点） | 本轮数据 |
|---|---|---|---|
| /cmd_vel | geometry_msgs/msg/Twist | fishbot_velocity_gate → 两组fishbot_motion_control | 158条，约20.008Hz，全部零 |
| /autonomy/cmd_vel_raw | geometry_msgs/msg/TwistStamped | controller_server → fishbot_velocity_gate、已有_ros2cli_40582 | 本轮未发布、未触发目标 |
| /odom | nav_msgs/msg/Odometry | 两组fishbot_motion_control → odom_tf/controller/bt/gate | 0条 |
| /wheel_speeds | std_msgs/msg/Float32MultiArray | 两组fishbot_motion_control → 无原有订阅者 | 0条 |
| /scan | sensor_msgs/msg/LaserScan | fishbot_laser_driver_node → SLAM/local/global/gate | 0条 |
| /imu | sensor_msgs/msg/Imu | 两组fishbot_motion_control → 无原有订阅者 | 0条 |
| /joint_states | sensor_msgs/msg/JointState | 无发布者 → robot_state_publisher | 仅订阅发现，不表示关节数据存在 |
| /tf | tf2_msgs/msg/TFMessage | robot_state_publisher/odom_tf/slam_toolbox（2端点） | 未据发布者数量断言重复TF边 |
| /tf_static | tf2_msgs/msg/TFMessage | robot_state_publisher → TF consumers | 固定变换 |
| /map | nav_msgs/msg/OccupancyGrid | slam_toolbox → global/frontier/cloud/slam | 本轮只核图，未重新评价地图质量 |

QoS端点查询：cmd_vel gate可靠、板端best_effort，兼容；odom/wheels/imu best_effort；scan发布为RELIABLE，SLAM/costmap等best_effort订阅兼容。graph端点的存在、GID、历史establish_session均不能证明板端真正持续收到或发布。详见附录端点快照。

同名fishbot_motion_control发现2条；/odom等2个publisher的GID不同。可能为Agent保留旧会话或其他客户端，**未确认是重复硬件或同一板重连**。只有一个本轮观察到的Agent二进制和一个SLAM主进程；SLAM两个/tf端点也不等于同一TF边重复发布。

运行读回：fishbot_velocity_gate disabled、health_reason=scan_stale；max=.15m/s/.30rad/s，max_run_seconds1200；controller_frequency15Hz、desired_linear_vel.15、max_angular_vel.30、rotate_to_heading_angular_vel.30、general_goal_checker yaw=.35；explorer ready_disabled、enabled=false、candidate_count0。没有把这些值写回配置。

用户无电池的条件与近期新会话形成需要核对的边界：可以确认近期有客户端建会话、当前图有实体、此观察窗未有传感器新样本；**不能进一步确认实体就是目标车、板端供电状态或持续在线健康。** 因此F04和真实传感器项维持BLOCKED，而非将0Hz归为固件故障。

## 11. 参数来源、配置、TF与地图

参数分类：D=源码编译默认；Y=ROS配置文件；N=ESP32持久化；R=本轮上位机参数读回；H=历史现场记录。D/Y/H不替代N。**NVS 当前值：未验证，等待设备上电后读取。** 本轮无电池且不授权访问硬件，不使用配置服务或打开串口。

| 参数 | D/Y文件值 | N当前值 | R或H（明确来源） | 加载位置 |
|---|---|---|---|---|
| motion | first_startup写differential | 未验证 | H differential | fishbot_config.cpp:24,289；fishbot.cpp:222 |
| Agent IP/port | D 192.168.2.105 /8888 | 未验证 | H s_ip192.168.1.126；日志源端点不等于NVS地址 | config.h:27-28；config.cpp:189-195 |
| PID kp/ki/kd | D .30/.02/0 | 未验证 | H .8/.05/0 | config.h:38-40；config.cpp:273-283；fishbot.cpp:219 |
| 输出限幅 | D±100 | 未验证 | H100；不能证明H桥制动方式 | config.h:41-42；config.cpp:285-287 |
| dspeed_factor | D103.133 | 未验证 | H103.13 | config.h:44；config.cpp:249-251；fishbot.cpp:221乘1000 |
| wheel_dist | D360mm | 未验证 | H170mm；不得直接覆盖默认或读成当前 | config.h:53；config.cpp:237-239 |
| calib_dx/dyaw | D1.24/1.0 | 未验证 | H1.457/1.0，未重做标定 | config.h:47,49；config.cpp:261-271 |
| ROS域 | D0，NVS键ros2_domainid | 未验证 | R上位机进程0；源码未见将getter设置到init_options | config.cpp:211-213；fishbot.cpp:356 |
| odom周期 | D50ms | 未验证 | H约20Hz；本轮0样本 | config.h:64；config.cpp:228-230；fishbot.cpp:389 |
| odom/cmd/frames | D odom、cmd_vel、odom、base_footprint | 未验证 | R图类型有端点；没有新odom确认frame | config.h:60-63；config.cpp:216-234 |
| Nav2速度 | Y .07m/s/.25rad/s；rotation Y .22；launch默认覆盖为.25 | 非NVS项 | R .15/.30，rotation .30 | navigation.yaml:36,38,49；exploration.launch.py:18-24 |
| gate斜坡 | 源码 .10m/s²、.4rad/s² | 非NVS项 | 属于输出命令斜坡，不是测得机械加速度 | velocity_gate.py:144-145 |
| SLAM | Y mapping、restamp_tftrue、min_pass_through1 | 非NVS项 | R同值 | slam.yaml:10-26,57 |

Preferences namespace为fishbot（config.h:69），init在first_startup时写默认，随后标false（config.cpp:13-57）；一般config()直接putString，无物理范围校验（:66-69）。mspeed因子键已有拼写mspeed_facotr，不能在基线阶段改名。服务/UART可改NVS，但本轮未调用；服务成功应答不能自动证明全部四轮运行参数一致。

ROS配置/控制链：NavFn A* → RPP controller（15Hz）→ /autonomy/cmd_vel_raw TwistStamped → velocity_gate（20Hz）→ /cmd_vel Twist → Agent → ESP32。gate源初值disabled，运行状态另有本轮证据。当前BT仅1Hz规划+FollowPath，未配Behavior Server恢复，不能当成无条件应补spin/倒车。

frames：SLAM map→odom；odom_tf_broadcaster odom→base_footprint；URDF base_footprint→base_link z=.075、base_link→laser_frame(-.09,0,.07)，总高度.145m。四轮joint固定；/joint_states没有发布者不会阻断固定TF。odom_tf脚本接收重打戳（:25）；laser_driver发布时重打戳（ydlidar_node.py:1374-1376）；采样时间/延迟仍需硬件数据。

IMU frame写为imu（fishbot.cpp:349），当前URDF无连接它到车身的固定TF。安装fishros/MPU6050_light库实际支持LSM6DS3，不能凭库名断言不支持；getGyro为deg/s、getAcc为g，而ImuDriver.cpp:87-93直接填ROS字段，SI转换缺失已证实。芯片身份、量程、轴向、数据有效性及协方差：BLOCKED - 等待硬件条件。当前无EKF融合。

Nav2 costmap：local frame odom/global frame map，base_footprint，5cm分辨率，.28×.185m矩形、padding.04m、inflation.35m；障碍源/scan。SLAM /scan、odom、map、base_footprint，5cm地图、2s更新、TF .05s、timeout.3、buffer30。保存图的yaml origin/尺寸不能替代AMCL初始位姿。

地图核验：M共32文件，其中14份YAML均引用存在的PGM；resolution .05、trinary、negate0、occupied.65/free.196。W四套共12个文件与M对应同名数据逐个SHA一致。endofday和exploration_attempt两套有posegraph/data；仅PGM/YAML不能恢复完整SLAM优化状态。本轮未加载地图、反序列化位姿图或评估几何准确度。

当前启动链只有在线SLAM，无独立map_server/AMCL模式。RViz三个不同副本导致工具/显示来源不一致：W含Nav2 Goal但无2D Pose Estimate；S/install旧界面仅基础工具；U需逐文件确认后再选择。map_to_cloud输出VOLATILE且只回调发布，W MapCloud也VOLATILE，静态图晚订阅存在错过风险；S/install用原生Map，不能把点云风险套到所有RViz入口。

## 12. 已知问题F01—F18

| 编号/风险 | 当前状态与证据 | 是否证实/硬件 | 下一步（未执行） |
|---|---|---|---|
| F01 P1待定 | Humble配置/Jazzy Agent/Lyrical主机已证实；近期XRCE会话与历史数据成功；没有长期兼容验收 | 组合已证实，兼容性部分支持；完整验收BLOCKED | 保持版本，阶段1A先归因，1B隔离接口回归，不盲升降级 |
| F02 P1 | 历史errno98和stopped/running带UTC时间；当前8888只有Agent socket | 历史冲突已证实；瞬间占用者未知；不必先动硬件才能做被动取证 | 捕捉冲突同时间ss/proc/容器事件，勿换端口或杀进程 |
| F03 信息 | 当前micro_ros running、Jazzy固定digest、host8888、RestartCount0 | 本轮已证实；不代表ESP32健康 | 保持现服务；后续审查幂等启动 |
| F04 阻塞 | 图含两组底盘实体；21:37新.135源会话；8秒0传感器 | 近期客户端建会话证实；目标设备当前健康无法验证；BLOCKED - 等待硬件条件 | 人工确认客户端归属，受控供电后静止验身份 |
| F05 P3 | W/U25个固件文件相同；ROS副本8文件不同，S/L有例外 | SHA已证实；无需硬件 | 按模块权威表决策，禁止整目录覆盖 |
| F06 阻塞/P1 | bin/elf已散列，ELF引用2.x框架；无法读板端身份 | 磁盘产物证实；实际烧录BLOCKED - 等待硬件条件 | 定义只读版本指纹方法；未授权不重刷 |
| F07 阻塞 | D/H/N/R区分；未打开串口/调用配置服务 | NVS 当前值：未验证，等待设备上电后读取。 | 受控禁动下读非敏感键，输出脱敏；不自动恢复历史值 |
| F08 P2/P0条件 | loop延时10ms加I/O；通信独立core0；实际周期未测 | 结构已证实；周期/阻塞停车BLOCKED - 等待硬件条件 | 先计时设计；控制阻塞风险另列P0 |
| F09 P2 | Kinematics.cpp:132先整数除法，.h:43/47整型保存；dt0无保护 | 源码已证实；真实影响未量化 | 后续单模块浮点/边界测试，暂不调PID补偿 |
| F10 P2/P0条件 | PCNT cpp:117-122非一致读；.h:33 int累计；delta窄化、int16速度边界 | 风险结构已证实；触发率BLOCKED - 等待硬件条件 | 先溢出模型/原始计数证据，勿仅加volatile或误报正常micros回绕 |
| F11 P2 | PidController.cpp:24-47不按dt；已有积分夹紧/输出限幅；D反常符号 | 源码已证实；kd历史0，实际参数未核 | 先周期和量化，再辨识；不直接换增益 |
| F12 P0残余 | fishbot.cpp:47-59,446-462,601-604有500ms失效与断线invalidate；同任务I2C可卡检查 | 已有保护已证实；阻塞停距未测 | 验证自身阻塞覆盖、恢复锁存；禁止声称安全已完整 |
| F13 P0边界 | fishbot.cpp:465-478零目标直接PWM0；实际H桥模式未知 | 软件动作已证实；可靠制动BLOCKED - 等待硬件条件 | 原理图/真值表及外部停距验证；不要拿odom0自证 |
| F14 P0/P1 | gate raw→cmd链已证实；当前disabled；health失败不清enabled；其他发布者仅enable时检查 | 源码/运行状态已证实；真机恢复行为未测 | 后续严重故障锁存/目标取消/双层边界，保持禁动 |
| F15 P2 | getGyro deg/s、getAcc g直填；frame imu未连接；无当前样本 | 单位/TF缺口证实；身份/轴向BLOCKED - 等待硬件条件 | 先身份/尺度/轴向，未合格不启EKF |
| F16 P2/P0盲区 | /scan0样本；雷达和odom TF重打戳；单平面低障碍不可保证 | 源码证实，当前数据有效性BLOCKED - 等待硬件条件 | 恢复后静止时间/方向验证，低障碍边界单独验收 |
| F17 P1/P2 | YAML14份引用完好；W12地图与M相同；静态图定位launch缺失；RViz三副本不同 | 文件/配置已证实；定位精度/驱动效果BLOCKED - 等待硬件条件 | 后续独立map_server/AMCL与统一RViz来源；不先移动 |
| F18 P3 | 主工程无.git；历史备份存在但不完全；.pio内MTU补丁/依赖未锁 | 目录/哈希已证实；可恢复性未验 | 经授权后保存权威快照/依赖，再建立版本管理；本轮不做 |

附加静态疑点：ROS域getter未见用于rclc init options；四轮服务配置只更新两路；服务应答value误写key且字符串长度未维护；有限但超大速度/NVS限幅无板端物理约束。它们与F07/F12/F14/F18相关，不因本轮没有运动而视为已修。

## 13. 未验证项目与硬件阻塞项

| 项目 | 标记 | 原因 |
|---|---|---|
| 板端实际供电、客户端.135身份、烧录版本、NVS非敏感参数 | BLOCKED - 等待硬件条件 | 用户无电池；本轮不访问硬件；近期会话不能绑定设备身份 |
| 四轮接线/编码器方向、有效轮距、距离和角度精度 | BLOCKED - 等待硬件条件 | 只能核软件轮序；不进行标定或运动 |
| 控制周期/栈水位、编码器溢出与堵转、PWM电气动作/停距 | BLOCKED - 等待硬件条件 | 需要独立台架与明确授权 |
| IMU身份/尺度/轴向、雷达采样时间/TF、真实扫描质量 | BLOCKED - 等待硬件条件 | 未收到新数据；不能从topic list推出正常 |
| Nav2定位/规划/跟踪、地图几何/回环质量 | BLOCKED - 等待硬件条件（真机部分） | 本轮不发目标；离线规划/回放亦未授权实施 |
| RViz最终权威文件、package.xml/xacro与测试布局归属 | 待版本决策，不是硬件阻塞 | 新旧配置目的不同，需要用户选基线后才迁移 |
| 历史errno98唯一根因 | 当前无法验证 | 缺冲突瞬间同时占用者/线程证据；先被动取证 |
| 未来干净构建可重现性 | 未执行，需下一阶段授权 | 本阶段明确禁止构建/依赖变动 |

## 14. 风险等级与优先前五项

| 顺序/等级 | 风险 | 证据与边界 |
|---|---|---|
| 1 / P0 | 控制任务卡住可使500ms软件超时检查失效，PWM可能保持 | fishbot.cpp:446-494；I2C/OLED/IMU与控制同任务；未发生本轮失控证据 |
| 2 / P0 | 严重健康故障恢复后可继续旧目标；新增直接cmd发布者可绕过主机门控 | velocity_gate.py:103-108,120-149；源码确认，当前disabled |
| 3 / P0 | 反馈故障/堵转/超大有限目标或非法配置缺少板端故障锁存/物理硬限 | fishbot.cpp:752-771,464-478；fishbot_config.cpp:66-69；阈值不能凭空定 |
| 4 / P0边界 | PWM0机械制动未确认、单平面雷达看不到近地椅横杆等 | fishbot.cpp:465-478；safety.py:13-20；URDF laser总高.145；历史碰撞不唯一归因 |
| 5 / P1 | Agent历史8888绑定失败和多副本漂移可造成通信/部署不可靠 | 带UTC errno98日志；start_agent.sh:9；8文件差异；当前监听正常不能消除历史问题 |

P2包括整数测速/积分时间精度、PID时间基准、快照/时标、IMU单位和地图显示；P3包括无版本库、依赖未锁和测试布局漂移。P0是故障条件下潜在后果，不表示本轮机器人正在失控。

## 15. 本阶段结论

阶段0的可执行静态审查、当前环境查询与源码清单已完成；硬件相关验证明确保持`BLOCKED - 等待硬件条件`。未将硬件项伪报通过，也不把近期XRCE建会话当成持续在线。

建议权威入口为W的完整开发工程，固件与U一致；ROS以S/L实际运行来源为核对基准，RViz/测试/包元数据/xacro保留明确例外。现有bin/elf指纹可记录，但实际烧录版本和NVS不能确认。

本轮只新增本目录两份Markdown；原生产文件和已有报告未修改。交付前已于2026-11-18T13:58:58Z复核U90/S32/L13、旧工程21、backup_orig4和地图32文件，所有分组原始字节SHA均无差异；所扫描Ubuntu工程/工作空间未发现.git。2026-11-18T14:01:07Z再核对12个安装/产物/外部脚本文件，均无差异。Windows于14:01:26Z核对188个既有文件，无改动或缺失，新增文件恰为规定的两份Markdown；检查范围排除.pio/.git和Python缓存。新文档的本地链接均存在、围栏闭合、未发现凭据赋值行；首次旧交接文件读取偏差仍按第1节如实记录。不做修复、不同步、不建Git、不重启、不刷写、不运动。阶段1A/1B仅列建议，详见配套NEXT_ACTIONS。

## 附录 A：完整文件指纹清单

“同/异/缺”只表示本次指定副本同一路径的字节对比；没有同名文件不意味着整个系统缺功能。配置头的对照记录仅使用散列和非敏感宏，不在此复制凭据；旧交接文件首次读取的过程偏差已在第1节记录。备份只散列，不作为权威运行版本。未将mtime当版本ID。

### A1 W：Windows开发工程（102文件）

根目录：E:/ROS2开发/fishbot4wd_v2。以下SHA均按原始字节计算；时间是UTC，文件大小单位字节。

| 相对路径 | 字节 | 修改时间UTC | SHA-256 | 对照 |
|---|---|---|---|---|
| boards/boot_app0.bin | 8192 | 2026-11-14T07:23:21.0000000Z | f94c5d786a7a8fab06ac5d10e33bf37711a6697636dc037559ea19cc410a17f0 | U:同 |
| boards/fishbot_motion_control_four_driver_v2.json | 1108 | 2026-11-14T07:23:21.0000000Z | 7437d5ca1cc70930caaadfaa4e90faaba92828c5e980f2f21dc77c8c0e1bea4f | U:同 |
| extra_packages/fishbot_autonomy/CMakeLists.txt | 367 | 2026-11-16T09:09:17.6154020Z | 4c518adbed5beedd0bb7ed931f1d151af8b51a527da8ca4975ab49ac90117b2d | U:同; S:同; L:缺 |
| extra_packages/fishbot_autonomy/config/exploration_tree.xml | 621 | 2026-11-16T09:18:05.1486338Z | 61b047bdd3e0066a31fa5b003c09b67c658da73b80ad369c9a1bc09025a6ecf0 | U:同; S:同; L:缺 |
| extra_packages/fishbot_autonomy/config/navigation.yaml | 5395 | 2026-11-17T13:21:42.5538427Z | bc18ec2fcdc174d989a6668a7a1f4bbb9f698385be01acb1c49578da28632255 | U:异; S:同; L:缺 |
| extra_packages/fishbot_autonomy/fishbot_autonomy/__init__.py | 42 | 2026-11-16T09:09:17.6200437Z | 5b3d88f1588c37afcf74df6a0fec28175e091be6ef395895872b110dfb325249 | U:同; S:同; L:缺 |
| extra_packages/fishbot_autonomy/fishbot_autonomy/frontier_explorer.py | 8735 | 2026-11-17T12:29:22.5693609Z | e00cecd1e2b99f55290c36a5468fd7f5d9b9acb71304312b3b01df8b18884ef4 | U:异; S:同; L:缺 |
| extra_packages/fishbot_autonomy/fishbot_autonomy/frontiers.py | 4632 | 2026-11-16T10:00:59.4949147Z | 8682a73c59a1395507210b1fe80c2485f574060a02501faaf490a9883c29ca4e | U:同; S:同; L:缺 |
| extra_packages/fishbot_autonomy/fishbot_autonomy/safety.py | 1394 | 2026-11-17T06:35:20.3949658Z | 0948374f7add934409561e39dda03690a0b8b425672e33ee615701af238a718e | U:同; S:同; L:缺 |
| extra_packages/fishbot_autonomy/fishbot_autonomy/velocity_gate.py | 7661 | 2026-11-17T12:17:58.8110249Z | bbda7a54a276ed9a03e866e0f86963cfefe17d7222bb7362fb885d82f2269735 | U:同; S:同; L:缺 |
| extra_packages/fishbot_autonomy/launch/exploration.launch.py | 2406 | 2026-11-16T15:52:53.2753378Z | 734ca03b85b5a13452df4e73b9ef73ca6325a3eb1034ed0636fc69ef43f0b7da | U:同; S:同; L:缺 |
| extra_packages/fishbot_autonomy/package.xml | 1137 | 2026-11-16T15:46:25.9380500Z | 2625fdf849dc62911e0e7db0d13b7df94085a6deba052ddf9434a20c93420492 | U:同; S:同; L:缺 |
| extra_packages/fishbot_autonomy/scripts/frontier_explorer | 78 | 2026-11-16T09:09:17.6241397Z | d9afc3652624f2399c9062a0c73f890251fcdf049af16e24ddee2150edc903c1 | U:同; S:同; L:缺 |
| extra_packages/fishbot_autonomy/scripts/velocity_gate | 74 | 2026-11-16T09:09:17.6231081Z | c5ef4154eb5018f6dd7f5678d8fa5eb9eb50acf45aaf9e44eda8242d2a391733 | U:同; S:同; L:缺 |
| extra_packages/fishbot_autonomy/test/test_frontier_timeout.py | 3543 | 2026-11-16T16:05:57.8551748Z | b20bbf53dd1b2778521625088078cc8af70c874e68661b9a348d2e83d6ec25c4 | U:同; S:同; L:缺 |
| extra_packages/fishbot_autonomy/test/test_frontiers.py | 1454 | 2026-11-16T10:00:59.5005355Z | f6f3976cabbe1dd2cc70133991fb354f38f6c0c8d05e9616dda124d87e9e3f55 | U:同; S:同; L:缺 |
| extra_packages/fishbot_autonomy/test/test_safety.py | 1963 | 2026-11-17T12:17:58.8125583Z | 58fd08dc05ac6301352cb6db36b08367e59c0e79c83462f64f7455c83f49bfec | U:异; S:异; L:缺 |
| extra_packages/fishbot_bringup/CMakeLists.txt | 180 | 2026-11-16T08:52:14.3367769Z | ca4c84716fffdc0be886771c79c10aa8d6f5b7b8b173963a2c084630f938fc72 | U:同; S:同; L:缺 |
| extra_packages/fishbot_bringup/config/mapping.rviz | 3101 | 2026-11-17T13:05:37.8050552Z | 44fd94f6de3dac623a10fbd17947582cb191b23d795947104553d478acf1fe39 | U:异; S:异; L:缺 |
| extra_packages/fishbot_bringup/config/slam.yaml | 1896 | 2026-11-16T10:05:41.4288457Z | 98f196eb18e5ab8b22d1eda5b36b089bd1935c7da84131808f89aeae3950b2ef | U:异; S:同; L:缺 |
| extra_packages/fishbot_bringup/launch/mapping.launch.py | 2097 | 2026-11-16T08:52:14.3408369Z | 8a1dd0dcf06c4e573e6f9793fd67cc4d294c6cc8df468d5c7e0ffab9edf2562d | U:同; S:同; L:缺 |
| extra_packages/fishbot_bringup/package.xml | 713 | 2026-11-16T08:52:14.3383133Z | 2c3e6af65912f75f603e8cf49e1de09ee915543dcc826e9713e8d1308d01ce28 | U:同; S:同; L:缺 |
| extra_packages/fishbot_description/CMakeLists.txt | 386 | 2026-11-16T08:34:41.7073764Z | 165098d4548619a75eb758c2a3d694c29fbb1e7c432fc7687a18476496d0d11c | U:同; S:同; L:缺 |
| extra_packages/fishbot_description/config/README.md | 1059 | 2026-11-16T08:35:11.4004115Z | 50ec7c2676ce91684b6906a65695bd1001839c411b03e46173392bed4087df57 | U:同; S:同; L:缺 |
| extra_packages/fishbot_description/fishbot_description/odom_tf_broadcaster.py | 1723 | 2026-11-17T11:58:09.1445870Z | b3633383c7f0fc2dd61d6a4976a44c1896d1662a569d79a2c6afbaf0e4d149b4 | U:异; S:同; L:缺 |
| extra_packages/fishbot_description/launch/description.launch.py | 2349 | 2026-11-16T08:35:11.3988570Z | 5605879e1e5c41bb7735613c4aff36cb5074d122abfe79c50b2122663ef8bb8a | U:同; S:同; L:缺 |
| extra_packages/fishbot_description/package.xml | 713 | 2026-11-16T08:34:41.7089432Z | 3fe937ab9619cd386ea6c644c3bc9c1c5a21b35d70c9659a0d5e107121e1706e | U:同; S:同; L:缺 |
| extra_packages/fishbot_description/urdf/fishbot.urdf | 2652 | 2026-11-16T08:35:11.3945490Z | 136bf189848a2bedb875d80a9b44fbad54a860ad06c5c8f6290b0a7a8b404f6f | U:同; S:同; L:缺 |
| extra_packages/fishbot_interfaces/CMakeLists.txt | 986 | 2026-11-14T07:23:21.0000000Z | 56d0fbda97df4b0f9395d1e6a76b811b4ce8deda56e0a7602ebf058412f63bcd | U:同; S:同; L:缺 |
| extra_packages/fishbot_interfaces/msg/MyCustomMessage.msg | 225 | 2026-11-14T07:23:21.0000000Z | 29ad9190ca689c612cc447fb550cef3001bb8373f570ad6d9034638f58391734 | U:同; S:同; L:缺 |
| extra_packages/fishbot_interfaces/package.xml | 775 | 2026-11-14T07:23:21.0000000Z | 7b1e82280f04c36f0000802d319057c9d36d5cb5fdb524523a8244262d31a392 | U:同; S:同; L:缺 |
| extra_packages/fishbot_interfaces/srv/FishBotConfig.srv | 51 | 2026-11-14T07:23:21.0000000Z | 95619a30bd8e27c20fc3cbf89845c945a78156c4ba1e77d39d3950fdf8f850f5 | U:同; S:同; L:缺 |
| extra_packages/ydlidar_ros2/package.xml | 762 | 2026-11-16T08:55:36.5301760Z | 9032eb7e9cb6135a6f8ec28a7114d5eef3f3db2f887015f081386bf1ccb4fb0b | U:同; S:缺; L:异 |
| extra_packages/ydlidar_ros2/README.md | 234 | 2026-11-16T08:46:01.9997506Z | 53199eb158b4b474fbb5495911a57cd224bc0d190c2d06f1d58749ff420a0dcc | U:同; S:缺; L:同 |
| extra_packages/ydlidar_ros2/resource/ydlidar | 0 | 2026-11-16T08:46:02.0330054Z | e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855 | U:同; S:缺; L:同 |
| extra_packages/ydlidar_ros2/setup.cfg | 83 | 2026-11-16T08:46:02.0230996Z | b4f583b4172c24733224c59a90ba25a12fa4fb00dea89a411ecf402387f2256d | U:同; S:缺; L:同 |
| extra_packages/ydlidar_ros2/setup.py | 729 | 2026-11-16T08:46:02.0345443Z | 5af0e4146d1b0ff4b75b67eb38ce00d48a1d2b9e13aec2c1d94f064fc178d26a | U:同; S:缺; L:同 |
| extra_packages/ydlidar_ros2/test/test_connection_lifecycle.py | 1352 | 2026-11-16T09:57:25.8563253Z | 38e5a90bf5c10df4e3fdfd59b3f61619f357fde718fd3486e523442a06ae9f07 | U:异; S:缺; L:同 |
| extra_packages/ydlidar_ros2/test/test_copyright.py | 962 | 2026-11-16T08:46:02.0421533Z | ea71bbbc6247b5c14d176ed09f39ee274d563cc9b2ec355828ea451ceff31757 | U:同; S:缺; L:同 |
| extra_packages/ydlidar_ros2/test/test_flake8.py | 884 | 2026-11-16T08:46:02.0446818Z | 37a813a0507f0ce51a2d0b57312d2cc078a0307a3ca85580ea801b0d2f9755d2 | U:同; S:缺; L:同 |
| extra_packages/ydlidar_ros2/test/test_pep257.py | 803 | 2026-11-16T08:46:02.0396180Z | e8b88d49ee296987b1b40069f81019b5fa09b1aa1bfee9a1faae45bb5cf53eda | U:同; S:缺; L:同 |
| extra_packages/ydlidar_ros2/test/test_x2k_stream.py | 1521 | 2026-11-16T08:47:09.7658113Z | 8b3f83e62c6e53f9f293503bc5c2b3c9aa764fa843a268e221221693e6c1e19d | U:同; S:缺; L:同 |
| extra_packages/ydlidar_ros2/ydlidar/__init__.py | 0 | 2026-11-16T08:46:02.0162559Z | e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855 | U:同; S:缺; L:同 |
| extra_packages/ydlidar_ros2/ydlidar/x2k_stream.py | 2538 | 2026-11-16T08:47:09.7627134Z | 0deb01df164680df4864f5276126b34098201687de9ac980b7cf59a344dd5146 | U:同; S:缺; L:同 |
| extra_packages/ydlidar_ros2/ydlidar/ydlidar_node.py | 59627 | 2026-11-16T09:57:25.8650262Z | b00ee9961629d1027c0b83ecf113f0ea792799949764132cab10d4218b902334 | U:异; S:缺; L:同 |
| include/fishbot_config.h | 5890 | 2026-11-14T07:23:21.0000000Z | 39ee9971755223e44f7e332b4f45cbbd42e58b65366466929025e9ba33f634c3 | U:同 |
| include/fishbot.h | 3047 | 2026-11-14T07:23:21.0000000Z | 4c085bb64e995fcd5a0185823ae1859b449fee4ca2d6b195114abd3de2453a47 | U:同 |
| include/fishlog.h | 2500 | 2026-11-14T07:23:21.0000000Z | 225c91fb2ff47cb5013a8ff65b0501e4a592ac84738c4757f231822a8db01c9c | U:同 |
| include/README | 1386 | 2026-11-14T07:23:21.0000000Z | af0e186680b645fa539e1db9ec876c13bc54478bbd967c1a916bf486f15a11c4 | U:同 |
| lib/Displays/fishbot_display.cpp | 5910 | 2026-11-14T07:23:21.0000000Z | c25d75a72a7bc9bc86c60290a74d26b0d050b7293c1c44d179bb628fa292606b | U:同 |
| lib/Displays/fishbot_display.h | 2226 | 2026-11-14T07:23:21.0000000Z | 8d553cf22977898437aa8ba402746fc4d4036d1086819d4de177ca19eb17e844 | U:同 |
| lib/FishbotUtils/fishbot_utils.cpp | 297 | 2026-11-14T07:23:21.0000000Z | be02dd760892ec1eb01726a4f26f926a103f1b983067c1bd3532afdf6987ae6c | U:同 |
| lib/FishbotUtils/fishbot_utils.h | 190 | 2026-11-14T07:23:21.0000000Z | ae06a7d852496591d7c4f65861fad52bb6ca0f2b6f1e2c6aac7eea97b2efdbcc | U:同 |
| lib/Imu/ImuDriver.cpp | 2276 | 2026-11-14T07:23:21.0000000Z | 99d1217c998bcfea1910cdabeb7af57e0a762f572bd786fa5a16027963e4853b | U:同 |
| lib/Imu/ImuDriver.h | 1562 | 2026-11-14T07:23:21.0000000Z | 7ba489dad7cdbc87252ed29d4d17081da61f824ab711f57808867af3cd986d56 | U:同 |
| lib/Kinematics/Kinematics.cpp | 13890 | 2026-11-14T12:52:04.0000000Z | fbcec27f80e7b384e74c5cb63e4cfec8b15318b8f2540f157c41aba49b8fa7bb | U:同 |
| lib/Kinematics/Kinematics.h | 5751 | 2026-11-14T07:23:21.0000000Z | ca3f8e6e4d43a66d7238a1fb8d13dad619236750fef4fea7fcfc5c4c22370b45 | U:同 |
| lib/MicroRosRwm/micro_ros_transport_serial.cpp | 1012 | 2026-11-14T07:23:21.0000000Z | a02af5953b5f7c6935683ff48a43de43686acc64b0178a800a3baf3055a42825 | U:同 |
| lib/MicroRosRwm/micro_ros_transport_serial.h | 709 | 2026-11-14T07:23:21.0000000Z | 666ef17a00576288fc32bb62cd4f75960b4b0e599fd183cd957937de518fae6a | U:同 |
| lib/MicroRosRwm/micro_ros_transport_wifi_udp.cpp | 1647 | 2026-11-14T07:23:21.0000000Z | b70f82aee0eb2d96b94eefa2185bb7df266aa2eedc2b16977a3eec92fdd3aa0c | U:同 |
| lib/MicroRosRwm/micro_ros_transport_wifi_udp.h | 2731 | 2026-11-14T07:23:21.0000000Z | 8785851b8911a67daf57ccfa580de11a8a1bd197ff88e04619f74906413fb2ef | U:同 |
| lib/PidController/PidController.cpp | 3733 | 2026-11-16T10:10:36.1742314Z | 80a679e9ed9b73e0b3f518c66954f6da467698de314d47b25be7d047981cc229 | U:同 |
| lib/PidController/PidController.h | 668 | 2026-11-14T07:23:21.0000000Z | 6fe6a1c96ea74e12445c84c91bbd982cf13c80de63215047a967636e507ff790 | U:同 |
| lib/README | 1037 | 2026-11-14T07:23:21.0000000Z | 5ccf01dc5777aa95fb4489f4bcbac3ab8d0372151d2c194c8bfc464e180c807f | U:同 |
| maps/autonomous_first_success_20261116.pgm | 17415 | 2026-11-16T10:09:55.4328023Z | fa11bd8d1f87f1ae5f0091365be774b4d2bd4c5a719a0cd5f79b0018143cb446 | U:缺 |
| maps/autonomous_first_success_20261116.yaml | 155 | 2026-11-16T10:09:55.8971964Z | 09cde3037ebc3328e64e7cf618e11632d1d1db174042305cc57c08c593379b8c | U:缺 |
| maps/endofday_20261117/endofday_20261117_001017.data | 861231 | 2026-11-16T16:10:49.7600607Z | 98c9df0e1631ff4d2526fa91bbc75c1df9ed5f9b8d33aff74fd866025ef68dd6 | U:缺 |
| maps/endofday_20261117/endofday_20261117_001017.pgm | 81791 | 2026-11-16T16:10:49.7772810Z | 525ef1f593caecc94d8b6628928e063e9134419724d1d330afa85db6e90f379e | U:缺 |
| maps/endofday_20261117/endofday_20261117_001017.posegraph | 4295216 | 2026-11-16T16:10:50.1023550Z | 63b2c9b02f149c6b72b77d85c5d605285acd93d26f35d029fd0f5c18452a1e8b | U:缺 |
| maps/endofday_20261117/endofday_20261117_001017.yaml | 146 | 2026-11-16T16:10:50.1050013Z | ecce806932ebd48e40b626639f34a53d39758c8bd5094de6beda93b58c4392a4 | U:缺 |
| maps/exploration_attempt_20261117_2038/exploration_attempt_20261117_2038.data | 1895807 | 2026-11-17T12:44:49.4444599Z | 214f8486afa217d0ffa596200225cc45d7691e7f6fac4e21de767bc08c401a2f | U:缺 |
| maps/exploration_attempt_20261117_2038/exploration_attempt_20261117_2038.pgm | 98799 | 2026-11-17T12:44:48.4711865Z | 6036fca753d63089ac50860ba8e1962b63c468e52a4497a939e534584ad6bb72 | U:缺 |
| maps/exploration_attempt_20261117_2038/exploration_attempt_20261117_2038.posegraph | 5344096 | 2026-11-17T12:44:48.9989301Z | cabc2c4fb8516a9c85a97560aa9b59a796f1b4bce565817a0249b48ebf6cb0a8 | U:缺 |
| maps/exploration_attempt_20261117_2038/exploration_attempt_20261117_2038.yaml | 155 | 2026-11-17T12:44:48.1345696Z | 37dc77b309fa6e98949238c9fa12e18f995aab3a4ab82a9217d789a7420b8f7a | U:缺 |
| maps/startup_snapshot_20261116.pgm | 34728 | 2026-11-16T08:59:48.7014182Z | abf27d50f1f32d54d471292de90670634c0f73751cb8363f8e7d9c0f873d6ba0 | U:缺 |
| maps/startup_snapshot_20261116.yaml | 147 | 2026-11-16T08:59:49.0764042Z | 2efbf111c656a98e0841051a6573a6736d240a50cadfd687ca05c5dbacc1fb80 | U:缺 |
| platformio.ini | 1036 | 2026-11-14T07:23:36.0000000Z | 693bbe3bc63a3b7cd97635300a76187a964eade01ff7ad5f4f856756068f5890 | U:同 |
| src/fishbot_config.cpp | 11559 | 2026-11-14T07:23:21.0000000Z | 166fccad15f960f35927b93a47587cbc5282d78285c1c39d6ac81ade75d3a40e | U:同 |
| src/fishbot.cpp | 39562 | 2026-11-16T09:06:24.9195274Z | e404cd76383279a37c4ba688112254ec91627f075eaa4bc562b8576ee17f2dd1 | U:同 |
| src/main.cpp | 2100 | 2026-11-14T12:52:04.0000000Z | 9d929a803190bf362283e2e35fbd620994068193d858407ad9d86f38cd82a13c | U:同 |
| tools/capture_motion_serial.py | 1061 | 2026-11-15T15:35:44.9840940Z | 825af8f3e00e6a40750fd19b389c488f45168dfb0cd9681d249958e0cd7f1a1a | U:同 |
| tools/diagnose_motor_motion.py | 3069 | 2026-11-16T09:59:11.0863267Z | 25d2f3ff03d9517566fadc0496f37ab3b2e1bb43ad2855c3624528444f1a59ec | U:同 |
| tools/inspect_exploration_space.py | 1814 | 2026-11-16T10:02:38.7604466Z | 812c427b5105f28db91b989cdd49d78a7d585de246a4c24f845f40f9bff3f74d | U:同 |
| tools/map_to_cloud.py | 2571 | 2026-11-16T10:47:48.5534139Z | b324d667d06ba53b180f559933129167114687d6b95e3fd8e95a512e505538e6 | U:同 |
| tools/mapping_teleop.py | 2138 | 2026-11-16T08:58:14.1744429Z | bd0155fa460b5168f6f9216c0ca882ba31f80c61d29e2bbdebbd767dea41736d | U:同 |
| tools/observe_autonomy.py | 7266 | 2026-11-16T15:56:59.3165134Z | cc185895bef5c932922fc6b327c246f2ab48cbaef54e4f530f8e5a0584c8801c | U:同 |
| tools/open_mapping_rviz.sh | 867 | 2026-11-16T15:30:51.3967535Z | 541100ab7443ba85aa4921ec1ef13e0e91f0e59e9fa7cca1ae93cd9e3cd3eeb5 | U:同 |
| tools/restart_motion_board.py | 335 | 2026-11-16T08:09:44.3259842Z | 04a23348b3435fb4fff10f9b2a2737399adc0c8f20f26965f7d3c2d15b1a5a63 | U:缺 |
| tools/run_distance_calibration.py | 2823 | 2026-11-16T07:59:37.5726664Z | 07419ba5b90ad3eab05c6380c70ce25d4c43419ed84f9754461f9da582c0dcae | U:缺 |
| tools/run_reconnect_check.sh | 506 | 2026-11-15T15:33:57.6357459Z | 8dbbf470366e38f20c5e8d8de651212e857f709b4e1bc7b6fc6e5ac032b7faf7 | U:同 |
| tools/save_mapping.sh | 571 | 2026-11-16T08:58:14.1775448Z | d115a128c9cfa7c6431cdf7afea93d230a8e07e8fc700900dd9583b3c98efe99 | U:同 |
| tools/scan_direction_probe.py | 2213 | 2026-11-16T09:07:13.8808589Z | 886783e910fc21e6049473ad23d88f506bbded8c6b8f4434fc57383701ace2b1 | U:同 |
| tools/start_autonomy.sh | 324 | 2026-11-16T09:18:05.1983906Z | 557babd6fe63bad932f4d709973e38c2d4a309bc6b4feb24fc0731c0c7940536 | U:同 |
| tools/start_description.sh | 242 | 2026-11-16T08:36:07.9363353Z | 370248e52f8e08b40e44992d7cba68a045dc607bd016c300ce96f6a3e881251b | U:同 |
| tools/start_laser.sh | 1129 | 2026-11-16T08:53:08.7039035Z | 29b28e6a3b7ac672efae7c4fc25536eae07055bf1fe803ff9b7cd78a3520f073 | U:同 |
| tools/start_mapping.sh | 339 | 2026-11-16T08:52:14.3458883Z | d03d166c17f9863e71268f934b8503b87553d31af51ed1666710310848b42ab2 | U:同 |
| tools/test_pid_restart.cpp | 532 | 2026-11-16T10:10:36.1711556Z | 33aab16dfddbae34937322ce343b8466e34aa42bf4b3a6fed5953cbebcbe0f1a | U:同 |
| tools/verify_mapping.py | 4105 | 2026-11-16T08:54:34.3471226Z | 52a99a8e8280b5eb140ab2c7d397b00b043378c121adb7aa5d9639503e4cf32b | U:同 |
| tools/verify_motion_watchdog.py | 2695 | 2026-11-16T09:34:05.2061636Z | e0d37a0088ba2b0cf7bcecdfa02b01bbb1a71c11ce047782ab0b4e2cd9e11170 | U:同 |
| tools/verify_odom_reconnect.py | 3773 | 2026-11-15T15:33:57.6027161Z | ed58f96e06dddf3a56d8e03370fce383d35bc3e3634007d502e8b6b1a9e751d8 | U:同 |
| tools/verify_tf.py | 2827 | 2026-11-16T08:36:07.9395006Z | 35209a7197b21236d9aa35bbc03f2d75f6b51a47af9d278d4e5139375354a22b | U:同 |
| tools/verify_velocity_gate.py | 6432 | 2026-11-17T12:17:58.8141077Z | f43c44a36e086523ea48110c9c14c1296fc9865ab68be3c555c52539a04ed961 | U:同 |

### A2 U：Ubuntu固件工程（90文件）

根目录：/home/kiki/fishbot4wd_v2。以下SHA均按原始字节计算；时间是UTC，文件大小单位字节。

| 相对路径 | 字节 | 修改时间UTC | SHA-256 | 对照 |
|---|---|---|---|---|
| boards/boot_app0.bin | 8192 | 2026-11-14T07:23:21.853472+00:00 | f94c5d786a7a8fab06ac5d10e33bf37711a6697636dc037559ea19cc410a17f0 | W:同 |
| boards/fishbot_motion_control_four_driver_v2.json | 1108 | 2026-11-14T07:23:21.853535+00:00 | 7437d5ca1cc70930caaadfaa4e90faaba92828c5e980f2f21dc77c8c0e1bea4f | W:同 |
| extra_packages/fishbot_autonomy/CMakeLists.txt | 367 | 2026-11-16T15:59:20.295564+00:00 | 4c518adbed5beedd0bb7ed931f1d151af8b51a527da8ca4975ab49ac90117b2d | W:同 |
| extra_packages/fishbot_autonomy/config/exploration_tree.xml | 621 | 2026-11-16T15:59:20.301564+00:00 | 61b047bdd3e0066a31fa5b003c09b67c658da73b80ad369c9a1bc09025a6ecf0 | W:同 |
| extra_packages/fishbot_autonomy/config/navigation.yaml | 5395 | 2026-11-16T15:59:20.304564+00:00 | 5fa0c5fb9fa66436114e34400edb2ab42765655e99198734cd3ce9f63f9ad5fb | W:异 |
| extra_packages/fishbot_autonomy/fishbot_autonomy/__init__.py | 42 | 2026-11-16T15:59:20.325564+00:00 | 5b3d88f1588c37afcf74df6a0fec28175e091be6ef395895872b110dfb325249 | W:同 |
| extra_packages/fishbot_autonomy/fishbot_autonomy/frontier_explorer.py | 8795 | 2026-11-16T16:05:57.309041+00:00 | fab6d7fe6de1d04d1d780057eef48218a1c0ec18612c44629a6770aeae0b0b77 | W:异 |
| extra_packages/fishbot_autonomy/fishbot_autonomy/frontiers.py | 4632 | 2026-11-16T15:59:20.310564+00:00 | 8682a73c59a1395507210b1fe80c2485f574060a02501faaf490a9883c29ca4e | W:同 |
| extra_packages/fishbot_autonomy/fishbot_autonomy/safety.py | 1394 | 2026-11-17T11:19:53.315478+00:00 | 0948374f7add934409561e39dda03690a0b8b425672e33ee615701af238a718e | W:同 |
| extra_packages/fishbot_autonomy/fishbot_autonomy/test_safety.py | 1963 | 2026-11-17T12:18:25.817396+00:00 | 58fd08dc05ac6301352cb6db36b08367e59c0e79c83462f64f7455c83f49bfec | W:缺 |
| extra_packages/fishbot_autonomy/fishbot_autonomy/velocity_gate.py | 7661 | 2026-11-17T12:18:25.812396+00:00 | bbda7a54a276ed9a03e866e0f86963cfefe17d7222bb7362fb885d82f2269735 | W:同 |
| extra_packages/fishbot_autonomy/launch/exploration.launch.py | 2406 | 2026-11-16T15:59:20.330564+00:00 | 734ca03b85b5a13452df4e73b9ef73ca6325a3eb1034ed0636fc69ef43f0b7da | W:同 |
| extra_packages/fishbot_autonomy/package.xml | 1137 | 2026-11-16T15:59:20.334564+00:00 | 2625fdf849dc62911e0e7db0d13b7df94085a6deba052ddf9434a20c93420492 | W:同 |
| extra_packages/fishbot_autonomy/scripts/frontier_explorer | 78 | 2026-11-16T15:59:20.336564+00:00 | d9afc3652624f2399c9062a0c73f890251fcdf049af16e24ddee2150edc903c1 | W:同 |
| extra_packages/fishbot_autonomy/scripts/velocity_gate | 74 | 2026-11-16T15:59:20.339564+00:00 | c5ef4154eb5018f6dd7f5678d8fa5eb9eb50acf45aaf9e44eda8242d2a391733 | W:同 |
| extra_packages/fishbot_autonomy/test/test_frontier_timeout.py | 3543 | 2026-11-16T16:05:58.600049+00:00 | b20bbf53dd1b2778521625088078cc8af70c874e68661b9a348d2e83d6ec25c4 | W:同 |
| extra_packages/fishbot_autonomy/test/test_frontiers.py | 1454 | 2026-11-16T15:59:20.344564+00:00 | f6f3976cabbe1dd2cc70133991fb354f38f6c0c8d05e9616dda124d87e9e3f55 | W:同 |
| extra_packages/fishbot_autonomy/test/test_safety.py | 829 | 2026-11-16T15:59:20.349564+00:00 | 6a50d55cb8a56c0e9c02bfbe2931f8e8527c498556c1f58493f1aaeeb2fb8baa | W:异 |
| extra_packages/fishbot_bringup/CMakeLists.txt | 180 | 2026-11-16T08:59:49.364175+00:00 | ca4c84716fffdc0be886771c79c10aa8d6f5b7b8b173963a2c084630f938fc72 | W:同 |
| extra_packages/fishbot_bringup/config/mapping.rviz | 9184 | 2026-11-18T09:12:19.786134+00:00 | d63cef05fada72ebc32865708599e8769f11627cde3ae840f0b83cf8865dc1b2 | W:异 |
| extra_packages/fishbot_bringup/config/mapping.rviz.before_nav_goal_20261117 | 2159 | 2026-11-16T15:06:53.405408+00:00 | 9e9fcf6801b7076f8cf1e92a0e92fc3337fe5ce65d50857fa0ae12cd6fa8d218 | W:缺 |
| extra_packages/fishbot_bringup/config/slam.yaml | 1897 | 2026-11-16T08:59:49.372175+00:00 | f7f0ade8f3f02dc451f671e7dcaba65aa6525a00fe889d292c188c812f13691b | W:异 |
| extra_packages/fishbot_bringup/launch/mapping.launch.py | 2097 | 2026-11-16T08:59:49.376175+00:00 | 8a1dd0dcf06c4e573e6f9793fd67cc4d294c6cc8df468d5c7e0ffab9edf2562d | W:同 |
| extra_packages/fishbot_bringup/package.xml | 713 | 2026-11-16T08:59:49.384175+00:00 | 2c3e6af65912f75f603e8cf49e1de09ee915543dcc826e9713e8d1308d01ce28 | W:同 |
| extra_packages/fishbot_description/CMakeLists.txt | 386 | 2026-11-16T08:40:55.117536+00:00 | 165098d4548619a75eb758c2a3d694c29fbb1e7c432fc7687a18476496d0d11c | W:同 |
| extra_packages/fishbot_description/config/README.md | 1059 | 2026-11-16T08:40:55.124920+00:00 | 50ec7c2676ce91684b6906a65695bd1001839c411b03e46173392bed4087df57 | W:同 |
| extra_packages/fishbot_description/fishbot_description/odom_tf_broadcaster.py | 1435 | 2026-11-16T08:40:55.131732+00:00 | edbd4a5cdd199ddb80e09219b07bcb4f1e5b814d72e4946d01cc3fac9f27b841 | W:异 |
| extra_packages/fishbot_description/launch/description.launch.py | 2349 | 2026-11-16T08:40:55.135920+00:00 | 5605879e1e5c41bb7735613c4aff36cb5074d122abfe79c50b2122663ef8bb8a | W:同 |
| extra_packages/fishbot_description/package.xml | 713 | 2026-11-16T08:40:55.138920+00:00 | 3fe937ab9619cd386ea6c644c3bc9c1c5a21b35d70c9659a0d5e107121e1706e | W:同 |
| extra_packages/fishbot_description/urdf/fishbot.urdf | 2652 | 2026-11-16T08:40:55.145921+00:00 | 136bf189848a2bedb875d80a9b44fbad54a860ad06c5c8f6290b0a7a8b404f6f | W:同 |
| extra_packages/fishbot_interfaces/CMakeLists.txt | 986 | 2026-11-14T07:23:21.853662+00:00 | 56d0fbda97df4b0f9395d1e6a76b811b4ce8deda56e0a7602ebf058412f63bcd | W:同 |
| extra_packages/fishbot_interfaces/msg/MyCustomMessage.msg | 225 | 2026-11-14T07:23:21.853711+00:00 | 29ad9190ca689c612cc447fb550cef3001bb8373f570ad6d9034638f58391734 | W:同 |
| extra_packages/fishbot_interfaces/package.xml | 775 | 2026-11-14T07:23:21.853817+00:00 | 7b1e82280f04c36f0000802d319057c9d36d5cb5fdb524523a8244262d31a392 | W:同 |
| extra_packages/fishbot_interfaces/srv/FishBotConfig.srv | 51 | 2026-11-14T07:23:21.853868+00:00 | 95619a30bd8e27c20fc3cbf89845c945a78156c4ba1e77d39d3950fdf8f850f5 | W:同 |
| extra_packages/ydlidar_ros2/package.xml | 762 | 2026-11-16T08:59:49.389175+00:00 | 9032eb7e9cb6135a6f8ec28a7114d5eef3f3db2f887015f081386bf1ccb4fb0b | W:同 |
| extra_packages/ydlidar_ros2/README.md | 234 | 2026-11-16T08:59:49.390175+00:00 | 53199eb158b4b474fbb5495911a57cd224bc0d190c2d06f1d58749ff420a0dcc | W:同 |
| extra_packages/ydlidar_ros2/resource/ydlidar | 0 | 2026-11-16T08:59:49.396175+00:00 | e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855 | W:同 |
| extra_packages/ydlidar_ros2/setup.cfg | 83 | 2026-11-16T08:59:49.402175+00:00 | b4f583b4172c24733224c59a90ba25a12fa4fb00dea89a411ecf402387f2256d | W:同 |
| extra_packages/ydlidar_ros2/setup.py | 729 | 2026-11-16T08:59:49.404175+00:00 | 5af0e4146d1b0ff4b75b67eb38ce00d48a1d2b9e13aec2c1d94f064fc178d26a | W:同 |
| extra_packages/ydlidar_ros2/test/test_connection_lifecycle.py | 1297 | 2026-11-16T08:59:49.408175+00:00 | 8fa41a69d975f3b9afe54630f926b553e289979dea758b3e5cd67ba5cd7775b9 | W:异 |
| extra_packages/ydlidar_ros2/test/test_copyright.py | 962 | 2026-11-16T08:59:49.412175+00:00 | ea71bbbc6247b5c14d176ed09f39ee274d563cc9b2ec355828ea451ceff31757 | W:同 |
| extra_packages/ydlidar_ros2/test/test_flake8.py | 884 | 2026-11-16T08:59:49.414175+00:00 | 37a813a0507f0ce51a2d0b57312d2cc078a0307a3ca85580ea801b0d2f9755d2 | W:同 |
| extra_packages/ydlidar_ros2/test/test_pep257.py | 803 | 2026-11-16T08:59:49.416175+00:00 | e8b88d49ee296987b1b40069f81019b5fa09b1aa1bfee9a1faae45bb5cf53eda | W:同 |
| extra_packages/ydlidar_ros2/test/test_x2k_stream.py | 1521 | 2026-11-16T08:59:49.420175+00:00 | 8b3f83e62c6e53f9f293503bc5c2b3c9aa764fa843a268e221221693e6c1e19d | W:同 |
| extra_packages/ydlidar_ros2/ydlidar/__init__.py | 0 | 2026-11-16T08:59:49.430175+00:00 | e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855 | W:同 |
| extra_packages/ydlidar_ros2/ydlidar/x2k_stream.py | 2538 | 2026-11-16T08:59:49.424802+00:00 | 0deb01df164680df4864f5276126b34098201687de9ac980b7cf59a344dd5146 | W:同 |
| extra_packages/ydlidar_ros2/ydlidar/ydlidar_node.py | 58171 | 2026-11-16T08:59:49.427175+00:00 | 8a6aea2b533620e1700bfdc50e89eb05d2b029e81c8dbd4aca88fa0f050a96a9 | W:异 |
| include/fishbot_config.h | 5890 | 2026-11-14T07:23:21.855465+00:00 | 39ee9971755223e44f7e332b4f45cbbd42e58b65366466929025e9ba33f634c3 | W:同 |
| include/fishbot.h | 3047 | 2026-11-14T07:23:21.855411+00:00 | 4c085bb64e995fcd5a0185823ae1859b449fee4ca2d6b195114abd3de2453a47 | W:同 |
| include/fishlog.h | 2500 | 2026-11-14T07:23:21.855517+00:00 | 225c91fb2ff47cb5013a8ff65b0501e4a592ac84738c4757f231822a8db01c9c | W:同 |
| include/README | 1386 | 2026-11-14T07:23:21.854931+00:00 | af0e186680b645fa539e1db9ec876c13bc54478bbd967c1a916bf486f15a11c4 | W:同 |
| lib/Displays/fishbot_display.cpp | 5910 | 2026-11-14T07:23:21.856620+00:00 | c25d75a72a7bc9bc86c60290a74d26b0d050b7293c1c44d179bb628fa292606b | W:同 |
| lib/Displays/fishbot_display.h | 2226 | 2026-11-14T07:23:21.856671+00:00 | 8d553cf22977898437aa8ba402746fc4d4036d1086819d4de177ca19eb17e844 | W:同 |
| lib/FishbotUtils/fishbot_utils.cpp | 297 | 2026-11-14T07:23:21.856725+00:00 | be02dd760892ec1eb01726a4f26f926a103f1b983067c1bd3532afdf6987ae6c | W:同 |
| lib/FishbotUtils/fishbot_utils.h | 190 | 2026-11-14T07:23:21.856778+00:00 | ae06a7d852496591d7c4f65861fad52bb6ca0f2b6f1e2c6aac7eea97b2efdbcc | W:同 |
| lib/Imu/ImuDriver.cpp | 2276 | 2026-11-14T07:23:21.856870+00:00 | 99d1217c998bcfea1910cdabeb7af57e0a762f572bd786fa5a16027963e4853b | W:同 |
| lib/Imu/ImuDriver.h | 1562 | 2026-11-14T07:23:21.856929+00:00 | 7ba489dad7cdbc87252ed29d4d17081da61f824ab711f57808867af3cd986d56 | W:同 |
| lib/Kinematics/Kinematics.cpp | 13890 | 2026-11-14T12:52:04.579305+00:00 | fbcec27f80e7b384e74c5cb63e4cfec8b15318b8f2540f157c41aba49b8fa7bb | W:同 |
| lib/Kinematics/Kinematics.h | 5751 | 2026-11-14T07:23:21.857048+00:00 | ca3f8e6e4d43a66d7238a1fb8d13dad619236750fef4fea7fcfc5c4c22370b45 | W:同 |
| lib/MicroRosRwm/micro_ros_transport_serial.cpp | 1012 | 2026-11-14T07:23:21.857117+00:00 | a02af5953b5f7c6935683ff48a43de43686acc64b0178a800a3baf3055a42825 | W:同 |
| lib/MicroRosRwm/micro_ros_transport_serial.h | 709 | 2026-11-14T07:23:21.857173+00:00 | 666ef17a00576288fc32bb62cd4f75960b4b0e599fd183cd957937de518fae6a | W:同 |
| lib/MicroRosRwm/micro_ros_transport_wifi_udp.cpp | 1647 | 2026-11-14T07:23:21.857219+00:00 | b70f82aee0eb2d96b94eefa2185bb7df266aa2eedc2b16977a3eec92fdd3aa0c | W:同 |
| lib/MicroRosRwm/micro_ros_transport_wifi_udp.h | 2731 | 2026-11-14T07:23:21.857257+00:00 | 8785851b8911a67daf57ccfa580de11a8a1bd197ff88e04619f74906413fb2ef | W:同 |
| lib/PidController/PidController.cpp | 3733 | 2026-11-16T10:10:37.692459+00:00 | 80a679e9ed9b73e0b3f518c66954f6da467698de314d47b25be7d047981cc229 | W:同 |
| lib/PidController/PidController.h | 668 | 2026-11-14T07:23:21.857365+00:00 | 6fe6a1c96ea74e12445c84c91bbd982cf13c80de63215047a967636e507ff790 | W:同 |
| lib/README | 1037 | 2026-11-14T07:23:21.857406+00:00 | 5ccf01dc5777aa95fb4489f4bcbac3ab8d0372151d2c194c8bfc464e180c807f | W:同 |
| platformio.ini | 1036 | 2026-11-14T07:23:36.818638+00:00 | 693bbe3bc63a3b7cd97635300a76187a964eade01ff7ad5f4f856756068f5890 | W:同 |
| src/fishbot_config.cpp | 11559 | 2026-11-14T07:23:21.862598+00:00 | 166fccad15f960f35927b93a47587cbc5282d78285c1c39d6ac81ade75d3a40e | W:同 |
| src/fishbot.cpp | 39562 | 2026-11-16T09:06:24.471755+00:00 | e404cd76383279a37c4ba688112254ec91627f075eaa4bc562b8576ee17f2dd1 | W:同 |
| src/main.cpp | 2100 | 2026-11-14T12:52:04.567518+00:00 | 9d929a803190bf362283e2e35fbd620994068193d858407ad9d86f38cd82a13c | W:同 |
| tools/capture_motion_serial.py | 1061 | 2026-11-15T15:40:03.054504+00:00 | 825af8f3e00e6a40750fd19b389c488f45168dfb0cd9681d249958e0cd7f1a1a | W:同 |
| tools/diagnose_motor_motion.py | 3069 | 2026-11-16T09:59:15.768095+00:00 | 25d2f3ff03d9517566fadc0496f37ab3b2e1bb43ad2855c3624528444f1a59ec | W:同 |
| tools/inspect_exploration_space.py | 1814 | 2026-11-16T10:02:39.596395+00:00 | 812c427b5105f28db91b989cdd49d78a7d585de246a4c24f845f40f9bff3f74d | W:同 |
| tools/map_to_cloud.py | 2571 | 2026-11-16T10:47:49.956441+00:00 | b324d667d06ba53b180f559933129167114687d6b95e3fd8e95a512e505538e6 | W:同 |
| tools/mapping_teleop.py | 2138 | 2026-11-16T08:58:14.285492+00:00 | bd0155fa460b5168f6f9216c0ca882ba31f80c61d29e2bbdebbd767dea41736d | W:同 |
| tools/observe_autonomy.py | 7266 | 2026-11-16T15:57:01.033695+00:00 | cc185895bef5c932922fc6b327c246f2ab48cbaef54e4f530f8e5a0584c8801c | W:同 |
| tools/open_mapping_rviz.sh | 867 | 2026-11-16T15:30:50.707993+00:00 | 541100ab7443ba85aa4921ec1ef13e0e91f0e59e9fa7cca1ae93cd9e3cd3eeb5 | W:同 |
| tools/run_reconnect_check.sh | 506 | 2026-11-15T15:34:12.956296+00:00 | 8dbbf470366e38f20c5e8d8de651212e857f709b4e1bc7b6fc6e5ac032b7faf7 | W:同 |
| tools/save_mapping.sh | 571 | 2026-11-16T08:58:14.291492+00:00 | d115a128c9cfa7c6431cdf7afea93d230a8e07e8fc700900dd9583b3c98efe99 | W:同 |
| tools/scan_direction_probe.py | 2213 | 2026-11-16T09:07:13.691344+00:00 | 886783e910fc21e6049473ad23d88f506bbded8c6b8f4434fc57383701ace2b1 | W:同 |
| tools/start_autonomy.sh | 324 | 2026-11-16T09:18:08.702250+00:00 | 557babd6fe63bad932f4d709973e38c2d4a309bc6b4feb24fc0731c0c7940536 | W:同 |
| tools/start_description.sh | 242 | 2026-11-16T08:36:09.160658+00:00 | 370248e52f8e08b40e44992d7cba68a045dc607bd016c300ce96f6a3e881251b | W:同 |
| tools/start_laser.sh | 1129 | 2026-11-16T08:56:56.189933+00:00 | 29b28e6a3b7ac672efae7c4fc25536eae07055bf1fe803ff9b7cd78a3520f073 | W:同 |
| tools/start_mapping.sh | 339 | 2026-11-16T08:52:15.068595+00:00 | d03d166c17f9863e71268f934b8503b87553d31af51ed1666710310848b42ab2 | W:同 |
| tools/test_pid_restart.cpp | 532 | 2026-11-16T10:10:37.099455+00:00 | 33aab16dfddbae34937322ce343b8466e34aa42bf4b3a6fed5953cbebcbe0f1a | W:同 |
| tools/verify_mapping.py | 4105 | 2026-11-16T08:54:35.216079+00:00 | 52a99a8e8280b5eb140ab2c7d397b00b043378c121adb7aa5d9639503e4cf32b | W:同 |
| tools/verify_motion_watchdog.py | 2695 | 2026-11-16T09:35:10.841562+00:00 | e0d37a0088ba2b0cf7bcecdfa02b01bbb1a71c11ce047782ab0b4e2cd9e11170 | W:同 |
| tools/verify_odom_reconnect.py | 3773 | 2026-11-15T15:34:12.950296+00:00 | ed58f96e06dddf3a56d8e03370fce383d35bc3e3634007d502e8b6b1a9e751d8 | W:同 |
| tools/verify_tf.py | 2827 | 2026-11-16T08:36:09.174658+00:00 | 35209a7197b21236d9aa35bbc03f2d75f6b51a47af9d278d4e5139375354a22b | W:同 |
| tools/verify_velocity_gate.py | 6432 | 2026-11-17T12:18:48.905539+00:00 | f43c44a36e086523ea48110c9c14c1296fc9865ab68be3c555c52539a04ed961 | W:同 |

### A3 S：ROS工作空间源码（32文件）

根目录：/home/kiki/fishbot_ws/src。以下SHA均按原始字节计算；时间是UTC，文件大小单位字节。

| 相对路径 | 字节 | 修改时间UTC | SHA-256 | 对照 |
|---|---|---|---|---|
| fishbot_autonomy/CMakeLists.txt | 367 | 2026-11-16T15:59:19.072556+00:00 | 4c518adbed5beedd0bb7ed931f1d151af8b51a527da8ca4975ab49ac90117b2d | W:同; U:同 |
| fishbot_autonomy/config/exploration_tree.xml | 621 | 2026-11-16T15:59:19.078556+00:00 | 61b047bdd3e0066a31fa5b003c09b67c658da73b80ad369c9a1bc09025a6ecf0 | W:同; U:同 |
| fishbot_autonomy/config/navigation.yaml | 5395 | 2026-11-17T13:22:53.796908+00:00 | bc18ec2fcdc174d989a6668a7a1f4bbb9f698385be01acb1c49578da28632255 | W:同; U:异 |
| fishbot_autonomy/fishbot_autonomy/__init__.py | 42 | 2026-11-16T15:59:19.129556+00:00 | 5b3d88f1588c37afcf74df6a0fec28175e091be6ef395895872b110dfb325249 | W:同; U:同 |
| fishbot_autonomy/fishbot_autonomy/frontier_explorer.py | 8735 | 2026-11-17T12:31:53.190425+00:00 | e00cecd1e2b99f55290c36a5468fd7f5d9b9acb71304312b3b01df8b18884ef4 | W:同; U:异 |
| fishbot_autonomy/fishbot_autonomy/frontiers.py | 4632 | 2026-11-16T15:59:19.114556+00:00 | 8682a73c59a1395507210b1fe80c2485f574060a02501faaf490a9883c29ca4e | W:同; U:同 |
| fishbot_autonomy/fishbot_autonomy/safety.py | 1394 | 2026-11-17T07:01:08.641233+00:00 | 0948374f7add934409561e39dda03690a0b8b425672e33ee615701af238a718e | W:同; U:同 |
| fishbot_autonomy/fishbot_autonomy/test_safety.py | 1750 | 2026-11-17T07:01:08.654233+00:00 | 2125880d61d933c34d67b9cbc338578daeb8a5eb6bce47ce9348da8be3858c33 | W:缺; U:异 |
| fishbot_autonomy/fishbot_autonomy/velocity_gate.py | 7661 | 2026-11-17T12:18:48.446537+00:00 | bbda7a54a276ed9a03e866e0f86963cfefe17d7222bb7362fb885d82f2269735 | W:同; U:同 |
| fishbot_autonomy/launch/exploration.launch.py | 2406 | 2026-11-16T15:59:19.132556+00:00 | 734ca03b85b5a13452df4e73b9ef73ca6325a3eb1034ed0636fc69ef43f0b7da | W:同; U:同 |
| fishbot_autonomy/package.xml | 1137 | 2026-11-16T15:59:19.136556+00:00 | 2625fdf849dc62911e0e7db0d13b7df94085a6deba052ddf9434a20c93420492 | W:同; U:同 |
| fishbot_autonomy/scripts/frontier_explorer | 78 | 2026-11-16T15:59:19.143557+00:00 | d9afc3652624f2399c9062a0c73f890251fcdf049af16e24ddee2150edc903c1 | W:同; U:同 |
| fishbot_autonomy/scripts/velocity_gate | 74 | 2026-11-16T15:59:19.145556+00:00 | c5ef4154eb5018f6dd7f5678d8fa5eb9eb50acf45aaf9e44eda8242d2a391733 | W:同; U:同 |
| fishbot_autonomy/test/test_frontier_timeout.py | 3543 | 2026-11-16T16:05:59.810970+00:00 | b20bbf53dd1b2778521625088078cc8af70c874e68661b9a348d2e83d6ec25c4 | W:同; U:同 |
| fishbot_autonomy/test/test_frontiers.py | 1454 | 2026-11-16T15:59:19.153557+00:00 | f6f3976cabbe1dd2cc70133991fb354f38f6c0c8d05e9616dda124d87e9e3f55 | W:同; U:同 |
| fishbot_autonomy/test/test_safety.py | 829 | 2026-11-16T15:59:19.160557+00:00 | 6a50d55cb8a56c0e9c02bfbe2931f8e8527c498556c1f58493f1aaeeb2fb8baa | W:异; U:同 |
| fishbot_bringup/CMakeLists.txt | 180 | 2026-11-16T08:52:14.370592+00:00 | ca4c84716fffdc0be886771c79c10aa8d6f5b7b8b173963a2c084630f938fc72 | W:同; U:同 |
| fishbot_bringup/config/mapping.rviz | 1789 | 2026-11-16T08:52:14.374592+00:00 | 0234117983af3fd2e6140463c52904141e26bbb59f633255021be602d72fc8c9 | W:异; U:异 |
| fishbot_bringup/config/slam.yaml | 1896 | 2026-11-16T10:05:49.879608+00:00 | 98f196eb18e5ab8b22d1eda5b36b089bd1935c7da84131808f89aeae3950b2ef | W:同; U:异 |
| fishbot_bringup/launch/mapping.launch.py | 2097 | 2026-11-16T08:52:14.383592+00:00 | 8a1dd0dcf06c4e573e6f9793fd67cc4d294c6cc8df468d5c7e0ffab9edf2562d | W:同; U:同 |
| fishbot_bringup/package.xml | 713 | 2026-11-16T08:52:14.386592+00:00 | 2c3e6af65912f75f603e8cf49e1de09ee915543dcc826e9713e8d1308d01ce28 | W:同; U:同 |
| fishbot_description/CMakeLists.txt | 386 | 2026-11-16T08:35:11.714301+00:00 | 165098d4548619a75eb758c2a3d694c29fbb1e7c432fc7687a18476496d0d11c | W:同; U:同 |
| fishbot_description/config/README.md | 1059 | 2026-11-16T08:35:11.721301+00:00 | 50ec7c2676ce91684b6906a65695bd1001839c411b03e46173392bed4087df57 | W:同; U:同 |
| fishbot_description/fishbot_description/odom_tf_broadcaster.py | 1723 | 2026-11-17T11:58:32.348971+00:00 | b3633383c7f0fc2dd61d6a4976a44c1896d1662a569d79a2c6afbaf0e4d149b4 | W:同; U:异 |
| fishbot_description/launch/description.launch.py | 2349 | 2026-11-16T08:35:11.736301+00:00 | 5605879e1e5c41bb7735613c4aff36cb5074d122abfe79c50b2122663ef8bb8a | W:同; U:同 |
| fishbot_description/package.xml | 713 | 2026-11-16T08:35:11.742301+00:00 | 3fe937ab9619cd386ea6c644c3bc9c1c5a21b35d70c9659a0d5e107121e1706e | W:同; U:同 |
| fishbot_description/urdf/fishbot.urdf | 2652 | 2026-11-16T08:35:11.745301+00:00 | 136bf189848a2bedb875d80a9b44fbad54a860ad06c5c8f6290b0a7a8b404f6f | W:同; U:同 |
| fishbot_description/urdf/fishbot.urdf.xacro | 3015 | 2026-11-16T08:24:57.153448+00:00 | 72c84354455ccf290cb857d2064e67d6918796b132f9acffd9737e2113d1af00 | W:缺; U:缺 |
| fishbot_interfaces/CMakeLists.txt | 986 | 2026-11-14T08:08:17.872930+00:00 | 56d0fbda97df4b0f9395d1e6a76b811b4ce8deda56e0a7602ebf058412f63bcd | W:同; U:同 |
| fishbot_interfaces/msg/MyCustomMessage.msg | 225 | 2026-11-14T08:08:17.872994+00:00 | 29ad9190ca689c612cc447fb550cef3001bb8373f570ad6d9034638f58391734 | W:同; U:同 |
| fishbot_interfaces/package.xml | 775 | 2026-11-14T08:08:17.873054+00:00 | 7b1e82280f04c36f0000802d319057c9d36d5cb5fdb524523a8244262d31a392 | W:同; U:同 |
| fishbot_interfaces/srv/FishBotConfig.srv | 51 | 2026-11-14T08:08:17.873509+00:00 | 95619a30bd8e27c20fc3cbf89845c945a78156c4ba1e77d39d3950fdf8f850f5 | W:同; U:同 |

### A4 L：雷达工作空间源码（13文件）

根目录：/home/kiki/ydlidar_ws/src。以下SHA均按原始字节计算；时间是UTC，文件大小单位字节。

| 相对路径 | 字节 | 修改时间UTC | SHA-256 | 对照 |
|---|---|---|---|---|
| ydlidar_ros2/package.xml | 677 | 2026-11-16T08:48:51.558414+00:00 | aca43468ff7831162dc0b18d210d526d150e13924b59af7a4bf7e4130cffffd8 | W:异; U:异 |
| ydlidar_ros2/README.md | 234 | 2026-11-16T08:48:51.561414+00:00 | 53199eb158b4b474fbb5495911a57cd224bc0d190c2d06f1d58749ff420a0dcc | W:同; U:同 |
| ydlidar_ros2/resource/ydlidar | 0 | 2026-11-16T08:48:51.566414+00:00 | e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855 | W:同; U:同 |
| ydlidar_ros2/setup.cfg | 83 | 2026-11-16T08:48:51.572414+00:00 | b4f583b4172c24733224c59a90ba25a12fa4fb00dea89a411ecf402387f2256d | W:同; U:同 |
| ydlidar_ros2/setup.py | 729 | 2026-11-16T08:48:51.574414+00:00 | 5af0e4146d1b0ff4b75b67eb38ce00d48a1d2b9e13aec2c1d94f064fc178d26a | W:同; U:同 |
| ydlidar_ros2/test/test_connection_lifecycle.py | 1352 | 2026-11-16T09:57:27.567412+00:00 | 38e5a90bf5c10df4e3fdfd59b3f61619f357fde718fd3486e523442a06ae9f07 | W:同; U:异 |
| ydlidar_ros2/test/test_copyright.py | 962 | 2026-11-16T08:48:51.578414+00:00 | ea71bbbc6247b5c14d176ed09f39ee274d563cc9b2ec355828ea451ceff31757 | W:同; U:同 |
| ydlidar_ros2/test/test_flake8.py | 884 | 2026-11-16T08:48:51.581414+00:00 | 37a813a0507f0ce51a2d0b57312d2cc078a0307a3ca85580ea801b0d2f9755d2 | W:同; U:同 |
| ydlidar_ros2/test/test_pep257.py | 803 | 2026-11-16T08:48:51.584414+00:00 | e8b88d49ee296987b1b40069f81019b5fa09b1aa1bfee9a1faae45bb5cf53eda | W:同; U:同 |
| ydlidar_ros2/test/test_x2k_stream.py | 1521 | 2026-11-16T08:48:51.588415+00:00 | 8b3f83e62c6e53f9f293503bc5c2b3c9aa764fa843a268e221221693e6c1e19d | W:同; U:同 |
| ydlidar_ros2/ydlidar/__init__.py | 0 | 2026-11-16T08:48:51.604415+00:00 | e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855 | W:同; U:同 |
| ydlidar_ros2/ydlidar/x2k_stream.py | 2538 | 2026-11-16T08:48:51.595415+00:00 | 0deb01df164680df4864f5276126b34098201687de9ac980b7cf59a344dd5146 | W:同; U:同 |
| ydlidar_ros2/ydlidar/ydlidar_node.py | 59627 | 2026-11-16T09:57:30.031427+00:00 | b00ee9961629d1027c0b83ecf113f0ea792799949764132cab10d4218b902334 | W:同; U:异 |

### A5 O：额外旧固件工程（21个关键文件）

根目录：/home/kiki/fishbot4wd。以下SHA均按原始字节计算；时间是UTC，文件大小单位字节。

| 相对路径 | 字节 | 修改时间UTC | SHA-256 | 对照 |
|---|---|---|---|---|
| include/fishbot_config.h | 7073 | 2026-11-13T15:09:28.187617+00:00 | 6d6a5572f274ef2ebe5698a54c32c42f03652a9ffdb937e6c12d6e33c0036bc6 | W:异; U:异 |
| include/fishbot.h | 2996 | 2026-11-13T14:58:54.099576+00:00 | 707d6593bf8e7b44804d06cd0bcd9467663e43bbc8071a4c8c03050fcfaa7a55 | W:异; U:异 |
| include/fishlog.h | 2359 | 2026-11-13T14:41:02.986984+00:00 | 2349151d29ff575ea57777df3c71958dfc31640331c6b80618e6af6f4e364c59 | W:异; U:异 |
| include/README | 1386 | 2026-11-13T14:41:02.986321+00:00 | af0e186680b645fa539e1db9ec876c13bc54478bbd967c1a916bf486f15a11c4 | W:同; U:同 |
| lib/Displays/fishbot_display.cpp | 3246 | 2026-11-13T15:25:18.522456+00:00 | 5f4504ec237847bacb141775959cb1094f9090b1dc6a7003e327b5d239348272 | W:异; U:异 |
| lib/Displays/fishbot_display.h | 1303 | 2026-11-13T14:41:02.989969+00:00 | 2f874f333442c1a292eb7b6a260142b0b9f4fcfbba2aeb15aa305353d1000b28 | W:异; U:异 |
| lib/FishbotUtils/fishbot_utils.cpp | 297 | 2026-11-13T14:41:02.991136+00:00 | be02dd760892ec1eb01726a4f26f926a103f1b983067c1bd3532afdf6987ae6c | W:同; U:同 |
| lib/FishbotUtils/fishbot_utils.h | 190 | 2026-11-13T14:41:02.991783+00:00 | ae06a7d852496591d7c4f65861fad52bb6ca0f2b6f1e2c6aac7eea97b2efdbcc | W:同; U:同 |
| lib/Kinematics/Kinematics.cpp | 5079 | 2026-11-13T15:09:28.239746+00:00 | f5aea12cd639ccc94260d973a1d6ee7329459c3992abf508172125b4a9f9ad7e | W:异; U:异 |
| lib/Kinematics/Kinematics.h | 4873 | 2026-11-13T14:41:02.991969+00:00 | de37d8595f2929539cc79ce3781e56d7882bfaccfc92e69aa0f5228cf92d88e1 | W:异; U:异 |
| lib/MicroRosRwm/micro_ros_transport_serial.cpp | 1012 | 2026-11-13T14:41:02.993259+00:00 | a02af5953b5f7c6935683ff48a43de43686acc64b0178a800a3baf3055a42825 | W:同; U:同 |
| lib/MicroRosRwm/micro_ros_transport_serial.h | 709 | 2026-11-13T14:41:02.993372+00:00 | 666ef17a00576288fc32bb62cd4f75960b4b0e599fd183cd957937de518fae6a | W:同; U:同 |
| lib/MicroRosRwm/micro_ros_transport_wifi_udp.cpp | 1647 | 2026-11-13T14:41:02.994045+00:00 | b70f82aee0eb2d96b94eefa2185bb7df266aa2eedc2b16977a3eec92fdd3aa0c | W:同; U:同 |
| lib/MicroRosRwm/micro_ros_transport_wifi_udp.h | 2054 | 2026-11-13T15:26:21.042841+00:00 | 985bef6cd1f298eeb98abf71b953d6dd475f5fb7f07913f8653d3fb132f4757f | W:异; U:异 |
| lib/PidController/PidController.cpp | 1196 | 2026-11-13T14:41:02.995969+00:00 | 9080263785ece1f72b4e47472dbcded3444004262fe7a390f041f1149d478fde | W:异; U:异 |
| lib/PidController/PidController.h | 668 | 2026-11-13T14:41:02.996539+00:00 | 6fe6a1c96ea74e12445c84c91bbd982cf13c80de63215047a967636e507ff790 | W:同; U:同 |
| lib/README | 1037 | 2026-11-13T14:41:02.996998+00:00 | 5ccf01dc5777aa95fb4489f4bcbac3ab8d0372151d2c194c8bfc464e180c807f | W:同; U:同 |
| platformio.ini | 868 | 2026-11-13T15:38:12.741233+00:00 | 372a67676ade7f28eca6e2302f954a6aa12803de000628dc75d320a68af26e38 | W:异; U:异 |
| src/fishbot_config.cpp | 11285 | 2026-11-13T14:41:02.998969+00:00 | e3c8c5fba773e7f80ed9191c8f5b3dddaaf4d25cb6e78e2dc121d862ee929da2 | W:异; U:异 |
| src/fishbot.cpp | 17091 | 2026-11-14T07:16:18.863288+00:00 | df781ad200badcc8194b961845efd72389b3066326cba8bea19a38507a3c8156 | W:异; U:异 |
| src/main.cpp | 582 | 2026-11-13T14:41:03.000636+00:00 | 760df8f0ded6a7cfa3ee25c4c74955bd4f9e521b77e39a73d54b6b0343992d59 | W:异; U:异 |

### A6 Ubuntu backup_orig（4文件）

根目录：/home/kiki/fishbot4wd_v2/backup_orig。以下SHA均按原始字节计算；时间是UTC，文件大小单位字节。

| 相对路径 | 字节 | 修改时间UTC | SHA-256 | 对照 |
|---|---|---|---|---|
| fishbot.cpp | 33165 | 2026-11-14T12:51:09.704885+00:00 | 0fef5aa7d567b1b497b678723fb20106663960012eb47015b89f2bb0885b6938 | 仅历史备份；不作为修改入口 |
| Kinematics.cpp | 7413 | 2026-11-14T12:51:09.709758+00:00 | 74c9bf030c8fc764ea6d19a18afabe8725729976d7047eaacce3096484d5ed1d | 仅历史备份；不作为修改入口 |
| main.cpp | 569 | 2026-11-14T12:51:09.700551+00:00 | f75623dce46fa119b6b5ab844acb8db25359c2a8466357107105980068c9b66e | 仅历史备份；不作为修改入口 |
| PidController.cpp | 2612 | 2026-11-14T12:51:09.706612+00:00 | 69c7e8b0ece4e8a8c278ec43c6018ca82a441993fe9cad035b917fac2ad2f11a | 仅历史备份；不作为修改入口 |

### A7 安装文件、外部脚本与已有产物

| 实际路径 | 解析后来源 | 字节 | 修改时间UTC | SHA-256 |
|---|---|---|---|---|
| /home/kiki/fishbot_ws/install/fishbot_autonomy/share/fishbot_autonomy/config/navigation.yaml | /home/kiki/fishbot_ws/src/fishbot_autonomy/config/navigation.yaml | 5395 | 2026-11-17T13:22:53.796908+00:00 | bc18ec2fcdc174d989a6668a7a1f4bbb9f698385be01acb1c49578da28632255 |
| /home/kiki/fishbot_ws/install/fishbot_autonomy/share/fishbot_autonomy/launch/exploration.launch.py | /home/kiki/fishbot_ws/src/fishbot_autonomy/launch/exploration.launch.py | 2406 | 2026-11-16T15:59:19.132556+00:00 | 734ca03b85b5a13452df4e73b9ef73ca6325a3eb1034ed0636fc69ef43f0b7da |
| /home/kiki/fishbot_ws/install/fishbot_bringup/share/fishbot_bringup/config/slam.yaml | /home/kiki/fishbot_ws/install/fishbot_bringup/share/fishbot_bringup/config/slam.yaml | 1896 | 2026-11-16T10:05:49+00:00 | 98f196eb18e5ab8b22d1eda5b36b089bd1935c7da84131808f89aeae3950b2ef |
| /home/kiki/fishbot_ws/install/fishbot_bringup/share/fishbot_bringup/config/mapping.rviz | /home/kiki/fishbot_ws/install/fishbot_bringup/share/fishbot_bringup/config/mapping.rviz | 1789 | 2026-11-16T08:52:14+00:00 | 0234117983af3fd2e6140463c52904141e26bbb59f633255021be602d72fc8c9 |
| /home/kiki/fishbot_ws/install/fishbot_description/lib/fishbot_description/odom_tf_broadcaster.py | /home/kiki/fishbot_ws/src/fishbot_description/fishbot_description/odom_tf_broadcaster.py | 1723 | 2026-11-17T11:58:32.348971+00:00 | b3633383c7f0fc2dd61d6a4976a44c1896d1662a569d79a2c6afbaf0e4d149b4 |
| /home/kiki/fishbot_ws/install/fishbot_description/share/fishbot_description/urdf/fishbot.urdf | /home/kiki/fishbot_ws/src/fishbot_description/urdf/fishbot.urdf | 2652 | 2026-11-16T08:35:11.745301+00:00 | 136bf189848a2bedb875d80a9b44fbad54a860ad06c5c8f6290b0a7a8b404f6f |
| /home/kiki/fishbot_ws/install/fishbot_autonomy/lib/python3.14/site-packages/fishbot_autonomy/velocity_gate.py | /home/kiki/fishbot_ws/src/fishbot_autonomy/fishbot_autonomy/velocity_gate.py | 7661 | 2026-11-17T12:18:48.446537+00:00 | bbda7a54a276ed9a03e866e0f86963cfefe17d7222bb7362fb885d82f2269735 |
| /home/kiki/ydlidar_ws/install/ydlidar/lib/python3.14/site-packages/ydlidar/ydlidar_node.py | /home/kiki/ydlidar_ws/install/ydlidar/lib/python3.14/site-packages/ydlidar/ydlidar_node.py | 59627 | 2026-11-16T09:57:30+00:00 | b00ee9961629d1027c0b83ecf113f0ea792799949764132cab10d4218b902334 |
| start_agent.sh | /home/kiki/start_agent.sh | 655 | 2026-11-11T06:42:35.999488+00:00 | afd61fba44997b075aaf2f068508d629763f6e526723035f2171397feb5fc86d |
| start_laser.sh | /home/kiki/start_laser.sh | 1129 | 2026-11-16T08:56:56.526713+00:00 | 29b28e6a3b7ac672efae7c4fc25536eae07055bf1fe803ff9b7cd78a3520f073 |
| /home/kiki/fishbot4wd_v2/.pio/build/fishbot_motion_control_four_driver_v2/firmware.bin | /home/kiki/fishbot4wd_v2/.pio/build/fishbot_motion_control_four_driver_v2/firmware.bin | 896784 | 2026-11-16T09:34:45.010377+00:00 | 63885729be72772ac27787eb5803efa382fa919460c003994dbe0f3d706ae4ca |
| /home/kiki/fishbot4wd_v2/.pio/build/fishbot_motion_control_four_driver_v2/firmware.elf | /home/kiki/fishbot4wd_v2/.pio/build/fishbot_motion_control_four_driver_v2/firmware.elf | 17672944 | 2026-11-16T09:34:44.494428+00:00 | 938d14dda978325c798cde0918f6c852e7ccd0550133499f40dbd137e2b9fd5e |

install为符号链接的配置需要核实resolved路径；复制型文件需按SHA核实内容。已有产物不能当板端实际固件身份。

## 附录 B：地图与位姿图文件清单

根目录/home/kiki/fishbot_maps；32文件。W的12个地图文件按文件名与此处对照均相同SHA，虽然W部分位于日期子目录。

| 相对路径 | 字节 | 修改时间UTC | SHA-256 |
|---|---|---|---|
| autonomous_first_success_20261116.pgm | 17415 | 2026-11-16T10:09:17.927623+00:00 | fa11bd8d1f87f1ae5f0091365be774b4d2bd4c5a719a0cd5f79b0018143cb446 |
| autonomous_first_success_20261116.yaml | 155 | 2026-11-16T10:09:17.927623+00:00 | 09cde3037ebc3328e64e7cf618e11632d1d1db174042305cc57c08c593379b8c |
| autonomy_trial_20261116_1751.pgm | 10869 | 2026-11-16T09:51:16.458167+00:00 | 5b08b04e7797f7493abc3f9a98d0288eba58646eadef2b09a777848a64f03a8a |
| autonomy_trial_20261116_1751.yaml | 150 | 2026-11-16T09:51:16.458167+00:00 | d091002596ca0517b023711142dc7cb1df93190c39a02c60ec6f7726525e8c17 |
| before_initial_map_fix_20261116_1806.pgm | 10869 | 2026-11-16T10:05:47.471593+00:00 | 5b08b04e7797f7493abc3f9a98d0288eba58646eadef2b09a777848a64f03a8a |
| before_initial_map_fix_20261116_1806.yaml | 158 | 2026-11-16T10:05:47.477593+00:00 | fb82adcb56e8af0783a0fb5d1bb21d44bb8a80e76f1f9965b9f3b222323a17ee |
| before_new_environment_20261116_232003.pgm | 28329 | 2026-11-16T15:20:07.418384+00:00 | f817ab563ccffa4ac9aaa746304569c817e71cd85cc2e3e23cdcd3531c21bdae |
| before_new_environment_20261116_232003.yaml | 160 | 2026-11-16T15:20:07.418384+00:00 | 4c3be1e596df4c8b7207157ae68921553f1ceaccadc9770e541a94896233b836 |
| before_reposition_20261116_230016.pgm | 12298 | 2026-11-16T15:00:17.829654+00:00 | acabf0c061cb443db3e699315e2216194251d93911a289c83e03030374829ca4 |
| before_reposition_20261116_230016.yaml | 155 | 2026-11-16T15:00:17.829654+00:00 | a4ebe4bad9c4a18df66e9a84c80a2c29cc62ed7df029b85da97d172c89c0d7dd |
| before_watchdog_20261116_1722.pgm | 34728 | 2026-11-16T09:22:00.515265+00:00 | abf27d50f1f32d54d471292de90670634c0f73751cb8363f8e7d9c0f873d6ba0 |
| before_watchdog_20261116_1722.yaml | 151 | 2026-11-16T09:22:00.518456+00:00 | 13f14be5415234e57f3db632bb739f93a2fc99b78b56c349a9265e3a1c233f7b |
| continued_explore_checkpoint_20261116_234245.pgm | 33727 | 2026-11-16T15:42:47.258130+00:00 | 782f8f0c36ab6286e475869046821b5bfe1ecaca27cc5e65b9c0f0af28e7ce3d |
| continued_explore_checkpoint_20261116_234245.yaml | 166 | 2026-11-16T15:42:47.263987+00:00 | 685e3e92b21896a2b29db88c26bd832706e78503d71e62eee0311a6db25f9477 |
| endofday_20261117_001017.data | 861231 | 2026-11-16T16:10:17.397664+00:00 | 98c9df0e1631ff4d2526fa91bbc75c1df9ed5f9b8d33aff74fd866025ef68dd6 |
| endofday_20261117_001017.pgm | 81791 | 2026-11-16T16:10:27.962027+00:00 | 525ef1f593caecc94d8b6628928e063e9134419724d1d330afa85db6e90f379e |
| endofday_20261117_001017.posegraph | 4295216 | 2026-11-16T16:10:17.375664+00:00 | 63b2c9b02f149c6b72b77d85c5d605285acd93d26f35d029fd0f5c18452a1e8b |
| endofday_20261117_001017.yaml | 146 | 2026-11-16T16:10:27.962027+00:00 | ecce806932ebd48e40b626639f34a53d39758c8bd5094de6beda93b58c4392a4 |
| exploration_attempt_20261117_2038.data | 1895807 | 2026-11-17T12:44:01.596189+00:00 | 214f8486afa217d0ffa596200225cc45d7691e7f6fac4e21de767bc08c401a2f |
| exploration_attempt_20261117_2038.pgm | 98799 | 2026-11-17T12:43:57.940739+00:00 | 6036fca753d63089ac50860ba8e1962b63c468e52a4497a939e534584ad6bb72 |
| exploration_attempt_20261117_2038.posegraph | 5344096 | 2026-11-17T12:44:01.563189+00:00 | cabc2c4fb8516a9c85a97560aa9b59a796f1b4bce565817a0249b48ebf6cb0a8 |
| exploration_attempt_20261117_2038.yaml | 155 | 2026-11-17T12:43:57.942165+00:00 | 37dc77b309fa6e98949238c9fa12e18f995aab3a4ab82a9217d789a7420b8f7a |
| medium_checkpoint_20261116_235813.pgm | 55857 | 2026-11-16T15:58:15.538494+00:00 | d8dbc8bd1f0b5f28515f94f1a4dd570b689422350aa2d9518e6da7f781852eb8 |
| medium_checkpoint_20261116_235813.yaml | 155 | 2026-11-16T15:58:15.538494+00:00 | 4b36449e90ab3fe1f69114c5ff6060bd93fedb29f49364c2a015b5cae45a686f |
| medium_tf_checkpoint_20261117_0010.pgm | 81791 | 2026-11-16T16:04:57.143078+00:00 | 525ef1f593caecc94d8b6628928e063e9134419724d1d330afa85db6e90f379e |
| medium_tf_checkpoint_20261117_0010.yaml | 156 | 2026-11-16T16:04:57.152666+00:00 | 04ceea48dcc4c8a04f93addafc0c5067dabe8dc0afecbf87e2d78008859825df |
| new_environment_explore_20261116_233332.pgm | 70927 | 2026-11-16T15:33:33.435951+00:00 | 3e130989ad0c32323182f6eb8c9bfa21da5746f4d74b883aef893dd0d16f815b |
| new_environment_explore_20261116_233332.yaml | 161 | 2026-11-16T15:33:33.436985+00:00 | 74be937b575a7b01f423521e26d24b68ef31b2e6aa514424056654b95858a65b |
| speed_change_20261117_checkpoint.pgm | 98799 | 2026-11-17T12:13:13.132223+00:00 | 46effc26d24ea8d46d12ac043f2f4d4452c4089698920af2e58942e3679989f7 |
| speed_change_20261117_checkpoint.yaml | 154 | 2026-11-17T12:13:13.132223+00:00 | c66106fe9a1cfa4abef598b1ed2eccfc6e6260a8daad9a65ac9279aaa86a9c82 |
| startup_snapshot_20261116.pgm | 34728 | 2026-11-16T08:56:13.304919+00:00 | abf27d50f1f32d54d471292de90670634c0f73751cb8363f8e7d9c0f873d6ba0 |
| startup_snapshot_20261116.yaml | 147 | 2026-11-16T08:56:13.305647+00:00 | 2efbf111c656a98e0841051a6573a6736d240a50cadfd687ca05c5dbacc1fb80 |

| YAML | image存在 | 分辨率/原点 | 完整性结论 |
|---|---|---|---|
| autonomous_first_success_20261116.yaml | 是 | resolution: 0.050; origin: [-2.187, -7.143, 0] | 引用存在；未验地图几何/SLAM反序列化 |
| autonomy_trial_20261116_1751.yaml | 是 | resolution: 0.050; origin: [-0.673, -7.135, 0] | 引用存在；未验地图几何/SLAM反序列化 |
| before_initial_map_fix_20261116_1806.yaml | 是 | resolution: 0.050; origin: [-0.673, -7.135, 0] | 引用存在；未验地图几何/SLAM反序列化 |
| before_new_environment_20261116_232003.yaml | 是 | resolution: 0.050; origin: [-2.715, -0.184, 0] | 引用存在；未验地图几何/SLAM反序列化 |
| before_reposition_20261116_230016.yaml | 是 | resolution: 0.050; origin: [-1.228, -6.974, 0] | 引用存在；未验地图几何/SLAM反序列化 |
| before_watchdog_20261116_1722.yaml | 是 | resolution: 0.050; origin: [-2.449, -7.500, 0] | 引用存在；未验地图几何/SLAM反序列化 |
| continued_explore_checkpoint_20261116_234245.yaml | 是 | resolution: 0.050; origin: [-5.087, -4.224, 0] | 引用存在；未验地图几何/SLAM反序列化 |
| endofday_20261117_001017.yaml | 是 | resolution: 0.050; origin: [-5.087, -7.878, 0] | 引用存在；未验地图几何/SLAM反序列化 |
| exploration_attempt_20261117_2038.yaml | 是 | resolution: 0.050; origin: [-7.016, -8.868, 0] | 引用存在；未验地图几何/SLAM反序列化 |
| medium_checkpoint_20261116_235813.yaml | 是 | resolution: 0.050; origin: [-5.087, -5.779, 0] | 引用存在；未验地图几何/SLAM反序列化 |
| medium_tf_checkpoint_20261117_0010.yaml | 是 | resolution: 0.050; origin: [-5.087, -7.878, 0] | 引用存在；未验地图几何/SLAM反序列化 |
| new_environment_explore_20261116_233332.yaml | 是 | resolution: 0.050; origin: [-7.558, -7.136, 0] | 引用存在；未验地图几何/SLAM反序列化 |
| speed_change_20261117_checkpoint.yaml | 是 | resolution: 0.050; origin: [-7.016, -8.868, 0] | 引用存在；未验地图几何/SLAM反序列化 |
| startup_snapshot_20261116.yaml | 是 | resolution: 0.050; origin: [-2.449, -7.500, 0] | 引用存在；未验地图几何/SLAM反序列化 |

## 附录 C：本轮端点与查询命令边界

以下保存发布端GID和QoS，便于下轮区分同名端点；GID是DDS实体标识，不是设备认证凭据。审查订阅节点从列表排除。

| 话题 | 角色 | 节点 | GID | QoS |
|---|---|---|---|---|
| /cmd_vel | 发布 | fishbot_velocity_gate | 010f41fa159bf76b0000000000001503 | RELIABLE/VOLATILE/depth=10 |
| /cmd_vel | 订阅 | fishbot_motion_control | 010f41fa0b00ab0400000a0000000404 | BEST_EFFORT/VOLATILE/depth=1 |
| /cmd_vel | 订阅 | fishbot_motion_control | 010f41fa0b00ab040200000000000404 | BEST_EFFORT/VOLATILE/depth=1 |
| /autonomy/cmd_vel_raw | 发布 | controller_server | 010f41fa119b90340000000000005c03 | RELIABLE/VOLATILE/depth=10 |
| /autonomy/cmd_vel_raw | 订阅 | fishbot_velocity_gate | 010f41fa159bf76b0000000000001704 | RELIABLE/VOLATILE/depth=1 |
| /autonomy/cmd_vel_raw | 订阅 | _ros2cli_40582 | 010f41fa869e14cb0000000000000704 | RELIABLE/VOLATILE/depth=5 |
| /odom | 发布 | fishbot_motion_control | 010f41fa0b00ab0400000a0000000103 | BEST_EFFORT/VOLATILE/depth=1 |
| /odom | 发布 | fishbot_motion_control | 010f41fa0b00ab040200000000000103 | BEST_EFFORT/VOLATILE/depth=1 |
| /odom | 订阅 | fishbot_odom_tf_broadcaster | 010f41fa037b689c0000000000001404 | BEST_EFFORT/VOLATILE/depth=5 |
| /odom | 订阅 | controller_server | 010f41fa119b90340000000000005b04 | BEST_EFFORT/VOLATILE/depth=10 |
| /odom | 订阅 | bt_navigator | 010f41fa139b4ded0000000000002004 | BEST_EFFORT/VOLATILE/depth=10 |
| /odom | 订阅 | fishbot_velocity_gate | 010f41fa159bf76b0000000000001904 | BEST_EFFORT/VOLATILE/depth=5 |
| /wheel_speeds | 发布 | fishbot_motion_control | 010f41fa0b00ab0400000a0000000303 | BEST_EFFORT/VOLATILE/depth=1 |
| /wheel_speeds | 发布 | fishbot_motion_control | 010f41fa0b00ab040200000000000303 | BEST_EFFORT/VOLATILE/depth=1 |
| /scan | 发布 | fishbot_laser_driver_node | 010f41faaa6a1f930000000000001303 | RELIABLE/VOLATILE/depth=10 |
| /scan | 订阅 | local_costmap | 010f41fa119b90340000000000006804 | BEST_EFFORT/VOLATILE/depth=50 |
| /scan | 订阅 | global_costmap | 010f41fa129b797a0000000000007004 | BEST_EFFORT/VOLATILE/depth=50 |
| /scan | 订阅 | fishbot_velocity_gate | 010f41fa159bf76b0000000000001804 | BEST_EFFORT/VOLATILE/depth=5 |
| /scan | 订阅 | slam_toolbox | 010f41fa287b6de80000000000004604 | BEST_EFFORT/VOLATILE/depth=5 |
| /imu | 发布 | fishbot_motion_control | 010f41fa0b00ab0400000a0000000203 | BEST_EFFORT/VOLATILE/depth=1 |
| /imu | 发布 | fishbot_motion_control | 010f41fa0b00ab040200000000000203 | BEST_EFFORT/VOLATILE/depth=1 |
| /joint_states | 订阅 | robot_state_publisher | 010f41fa027b6c220000000000001704 | BEST_EFFORT/VOLATILE/depth=5 |
| /tf | 发布 | robot_state_publisher | 010f41fa027b6c220000000000001503 | RELIABLE/VOLATILE/depth=100 |
| /tf | 发布 | fishbot_odom_tf_broadcaster | 010f41fa037b689c0000000000001303 | RELIABLE/VOLATILE/depth=100 |
| /tf | 发布 | slam_toolbox | 010f41fa287b6de80000000000002303 | RELIABLE/VOLATILE/depth=100 |
| /tf | 发布 | slam_toolbox | 010f41fa287b6de80000000000002703 | RELIABLE/VOLATILE/depth=100 |
| /tf | 订阅 | transform_listener_impl_5842d3236b40 | 010f41fa119b90340000000000003c04 | RELIABLE/VOLATILE/depth=100 |
| /tf | 订阅 | transform_listener_impl_561db46b96d0 | 010f41fa129b797a0000000000003c04 | RELIABLE/VOLATILE/depth=100 |
| /tf | 订阅 | bt_navigator | 010f41fa139b4ded0000000000001e04 | RELIABLE/VOLATILE/depth=100 |
| /tf | 订阅 | fishbot_velocity_gate | 010f41fa159bf76b0000000000001304 | RELIABLE/VOLATILE/depth=100 |
| /tf | 订阅 | fishbot_frontier_explorer | 010f41fa169bf7160000000000001304 | RELIABLE/VOLATILE/depth=100 |
| /tf | 订阅 | transform_listener_impl_64092f939290 | 010f41fa287b6de80000000000002104 | RELIABLE/VOLATILE/depth=100 |
| /tf_static | 发布 | robot_state_publisher | 010f41fa027b6c220000000000001603 | RELIABLE/TRANSIENT_LOCAL/depth=1 |
| /tf_static | 订阅 | transform_listener_impl_5842d3236b40 | 010f41fa119b90340000000000003d04 | RELIABLE/TRANSIENT_LOCAL/depth=100 |
| /tf_static | 订阅 | transform_listener_impl_561db46b96d0 | 010f41fa129b797a0000000000003d04 | RELIABLE/TRANSIENT_LOCAL/depth=100 |
| /tf_static | 订阅 | bt_navigator | 010f41fa139b4ded0000000000001f04 | RELIABLE/TRANSIENT_LOCAL/depth=100 |
| /tf_static | 订阅 | fishbot_velocity_gate | 010f41fa159bf76b0000000000001404 | RELIABLE/TRANSIENT_LOCAL/depth=100 |
| /tf_static | 订阅 | fishbot_frontier_explorer | 010f41fa169bf7160000000000001404 | RELIABLE/TRANSIENT_LOCAL/depth=100 |
| /tf_static | 订阅 | transform_listener_impl_64092f939290 | 010f41fa287b6de80000000000002204 | RELIABLE/TRANSIENT_LOCAL/depth=100 |
| /map | 发布 | slam_toolbox | 010f41fa287b6de80000000000003703 | RELIABLE/TRANSIENT_LOCAL/depth=1 |
| /map | 订阅 | global_costmap | 010f41fa129b797a0000000000003e04 | RELIABLE/TRANSIENT_LOCAL/depth=3 |
| /map | 订阅 | fishbot_frontier_explorer | 010f41fa169bf7160000000000002004 | RELIABLE/TRANSIENT_LOCAL/depth=1 |
| /map | 订阅 | slam_toolbox | 010f41fa287b6de80000000000002604 | RELIABLE/VOLATILE/depth=1 |
| /map | 订阅 | fishbot_map_cloud | 010f41fa61705a380000000000001504 | RELIABLE/TRANSIENT_LOCAL/depth=1 |

本轮生产节点发现列表（临时观察者已排除）：

```text
/robot_state_publisher
/fishbot_odom_tf_broadcaster
/fishbot_motion_control
/fishbot_motion_control
/controller_server
/local_costmaplocal_costmap
/transform_listener_impl_5842d3236b40
/planner_server
/global_costmapglobal_costmap
/transform_listener_impl_561db46b96d0
/bt_navigator
/bt_navigator_navigate_to_pose_rclcpp_node
/lifecycle_manager_autonomy
/fishbot_velocity_gate
/fishbot_frontier_explorer
/slam_toolbox
/transform_listener_impl_64092f939290
/fishbot_map_cloud
/_ros2cli_40582
/fishbot_laser_driver_node
/launch_ros_31446
```

执行的查询类别：文件stat/SHA、目录枚举、定向非敏感源码读取、/proc状态、git rev-parse（依赖提交）、Docker ps/inspect字段筛选/image inspect/top/logs、ss监听查询、rclpy图查询/被动订阅、GetParameters只读查询。所有远程Python经stdin执行、PYTHONDONTWRITEBYTECODE=1，不向工程或/tmp写脚本。

未执行：任何启动/停止脚本、docker start/stop/restart/rm、kill/pkill、pio/colcon构建、apt/pip安装、ROS配置/启用/导航服务、串口读取、板端重启、/cmd_vel发布。两个阶段文档以新文件创建；无额外证据文件。

## 附录 D：原始事件摘录（脱敏筛选）

去除ANSI颜色，仅保留Agent事件。日志时间为UTC；应与同时间端口取证对应，不能用当前单socket解释过去每次bind失败。

```text
[create_client]
2026-11-17T11:19:26.555590097Z [1794914366.555324] info     | Root.cpp           | create_client            | create                 | client_key: 0x681DDC63, session_id: 0x81
2026-11-17T13:14:44.524062802Z [1794921284.523778] info     | Root.cpp           | create_client            | create                 | client_key: 0x3B4612D6, session_id: 0x81
2026-11-18T13:37:40.077462998Z [1795009060.076932] info     | Root.cpp           | create_client            | create                 | client_key: 0x2D6799FC, session_id: 0x81
[establish_session]
2026-11-17T11:19:26.555613080Z [1794914366.555366] info     | SessionManager.hpp | establish_session        | session established    | client_key: 0x681DDC63, address: 192.168.1.123:47138
2026-11-17T13:14:44.524091530Z [1794921284.523804] info     | SessionManager.hpp | establish_session        | session established    | client_key: 0x3B4612D6, address: 192.168.1.123:47138
2026-11-18T13:37:40.077515641Z [1795009060.076985] info     | SessionManager.hpp | establish_session        | session established    | client_key: 0x2D6799FC, address: 192.168.1.135:47138
[create_publisher]
2026-11-17T11:19:26.578324807Z [1794914366.578266] info     | ProxyClient.cpp    | create_publisher         | publisher created      | client_key: 0x681DDC63, publisher_id: 0x000(3), participant_id: 0x000(1)
2026-11-18T13:37:40.213018916Z [1795009060.212884] info     | ProxyClient.cpp    | create_publisher         | publisher created      | client_key: 0x2D6799FC, publisher_id: 0x001(3), participant_id: 0x000(1)
2026-11-18T13:37:40.269046504Z [1795009060.268841] info     | ProxyClient.cpp    | create_publisher         | publisher created      | client_key: 0x2D6799FC, publisher_id: 0x002(3), participant_id: 0x000(1)
[create_datawriter]
2026-11-17T11:19:26.585175791Z [1794914366.585058] info     | ProxyClient.cpp    | create_datawriter        | datawriter created     | client_key: 0x681DDC63, datawriter_id: 0x000(5), publisher_id: 0x000(3)
2026-11-18T13:37:40.224093840Z [1795009060.223503] info     | ProxyClient.cpp    | create_datawriter        | datawriter created     | client_key: 0x2D6799FC, datawriter_id: 0x001(5), publisher_id: 0x001(3)
2026-11-18T13:37:40.279928219Z [1795009060.279789] info     | ProxyClient.cpp    | create_datawriter        | datawriter created     | client_key: 0x2D6799FC, datawriter_id: 0x002(5), publisher_id: 0x002(3)
[create_subscriber]
2026-11-17T11:19:26.666526169Z [1794914366.666063] info     | ProxyClient.cpp    | create_subscriber        | subscriber created     | client_key: 0x681DDC63, subscriber_id: 0x000(4), participant_id: 0x000(1)
2026-11-17T13:14:45.160112049Z [1794921285.159653] info     | ProxyClient.cpp    | create_subscriber        | subscriber created     | client_key: 0x3B4612D6, subscriber_id: 0x000(4), participant_id: 0x000(1)
2026-11-18T13:37:40.294869883Z [1795009060.294686] info     | ProxyClient.cpp    | create_subscriber        | subscriber created     | client_key: 0x2D6799FC, subscriber_id: 0x000(4), participant_id: 0x000(1)
[create_datareader]
2026-11-17T11:19:26.687698884Z [1794914366.687565] info     | ProxyClient.cpp    | create_datareader        | datareader created     | client_key: 0x681DDC63, datareader_id: 0x000(6), subscriber_id: 0x000(4)
2026-11-17T13:14:45.184386948Z [1794921285.182404] info     | ProxyClient.cpp    | create_datareader        | datareader created     | client_key: 0x3B4612D6, datareader_id: 0x000(6), subscriber_id: 0x000(4)
2026-11-18T13:37:40.303153107Z [1795009060.302727] info     | ProxyClient.cpp    | create_datareader        | datareader created     | client_key: 0x2D6799FC, datareader_id: 0x000(6), subscriber_id: 0x000(4)
[bind_error]
2026-11-17T09:14:22.702735935Z [1794906862.702227] error    | UDPv4AgentLinux.cpp | init                     | bind error             | port: 8888, errno: 98
2026-11-18T09:09:07.142495624Z [1794992947.141202] error    | UDPv4AgentLinux.cpp | init                     | bind error             | port: 8888, errno: 98
2026-11-18T09:09:07.642736562Z [1794992947.642520] error    | UDPv4AgentLinux.cpp | init                     | bind error             | port: 8888, errno: 98
[server_stopped]
2026-11-17T09:14:23.203332452Z [1794906863.202813] info     | UDPv4AgentLinux.cpp | fini                     | server stopped         | port: 8888
2026-11-18T09:09:07.642707189Z [1794992947.642466] info     | UDPv4AgentLinux.cpp | fini                     | server stopped         | port: 8888
2026-11-18T09:09:08.143309313Z [1794992948.143080] info     | UDPv4AgentLinux.cpp | fini                     | server stopped         | port: 8888
[running]
2026-11-17T11:18:43.526802392Z [1794914323.526641] info     | UDPv4AgentLinux.cpp | init                     | running...             | port: 8888
2026-11-18T09:09:07.141100429Z [1794992947.139423] info     | UDPv4AgentLinux.cpp | init                     | running...             | port: 8888
2026-11-18T09:09:08.143335034Z [1794992948.143128] info     | UDPv4AgentLinux.cpp | init                     | running...             | port: 8888
[create_participant]
2026-11-17T13:09:24.619377174Z [1794920964.616414] info     | ProxyClient.cpp    | create_participant       | participant created    | client_key: 0x600712FB, participant_id: 0x000(1)
2026-11-17T13:14:45.015190918Z [1794921285.014558] info     | ProxyClient.cpp    | create_participant       | participant created    | client_key: 0x3B4612D6, participant_id: 0x000(1)
2026-11-18T13:37:40.098313505Z [1795009060.097599] info     | ProxyClient.cpp    | create_participant       | participant created    | client_key: 0x2D6799FC, participant_id: 0x000(1)
```

