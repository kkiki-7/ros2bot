# TCP 诊断

## 启动前

- `ss -lntp`：没有 `8889` 监听者。
- `/scan` 不存在。
- 没有 `ydlidar_node` 进程。

## 启动后

启动命令（仅雷达驱动）：

```bash
nohup bash /home/kiki/fishbot4wd_v2/tools/start_laser.sh \
  >/tmp/real_hardware_debug_2_laser_supervisor.log 2>&1 &
```

驱动实际参数：

```text
/usr/bin/python3 /home/kiki/ydlidar_ws/install/ydlidar/lib/ydlidar/ydlidar_node
  --ros-args -p protocol:=net -p socket_port:=8889 -p laser_type:=2
```

实时连接：

```text
LISTEN 0 1 0.0.0.0:8889
ESTAB  0 0 192.168.1.126:8889 192.168.1.123:55844
```

驱动日志：

```text
检测到TCP连接，使用TCP协议: ('192.168.1.123', 55844)
transport=tcp bytes/3s=20897 packets/3s=265 last_data_age=0.005s
/scan话题平均发布速率: 11.06 Hz
```

## 判断

TCP 连接、连续数据、协议解析均为 PASS。没有端口占用冲突，也没有连接后立即断开。历史日志中的旧断线属于历史事件；本轮启动后的连接持续有效。
