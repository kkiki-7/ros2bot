# 硬件与资料清单

## 已由工程文件确认

| 对象 | 证据 | 结论 |
|---|---|---|
| MCU 构建目标 | `boards/fishbot_motion_control_four_driver_v2.json:23-24` | `esp32s3`；没有实际芯片 revision 或模块丝印记录 |
| 板定义 | `boards/fishbot_motion_control_four_driver_v2.json:41-47` | 以 ESP32-S3-DevKitC-1-N8 风格、4 MB、无 PSRAM 的 PlatformIO 描述作为构建板型；不能证明定制运控板的实际电路等同于 DevKit |
| 电机输出 | `src/fishbot.cpp:407`、`src/checked_control_io.cpp:46-72` | 4 个电机各有两根 MCU 输出线，经 legacy MCPWM 初始化；源码未声明独立 enable/standby 引脚 |
| 编码器输入 | `src/fishbot.cpp:408`、`src/checked_control_io.cpp:4-26` | 4 个 PCNT unit、每 unit 两个相位输入；A/B 方向软件配置可见 |
| 按键 | `src/fishbot.cpp:109,340-377,400-403` | GPIO0 的 OneButton 仅切换显示/通信模式/运动模型并重启；不是急停或授权输入 |
| 电池采样 | `src/fishbot.cpp:434-437` | GPIO14 ADC 读电压显示；未发现动力支路切断或低压断电链路 |
| 控制输出行为 | `src/checked_control_io.cpp:67-72`、`src/fishbot.cpp:641-652` | 软件逐轮写零并检查返回值；注释明确不是硬件原子写，也不等于电气断电 |

## 未找到的关键资料

- H 桥/电机驱动器芯片型号、板卡原理图、PCB netlist 或连接器针脚表。
- 电机动力电压、逻辑电压、共地关系、保险丝/电源开关和供电分支图。
- 驱动器 `EN/STBY/SLEEP/FAULT/BRAKE` 引脚及高低电平真值表。
- 急停按钮、继电器/接触器、常闭回路和复位流程的实物/接线记录。
- 上电复位时 GPIO 的外部上下拉、H 桥默认状态、PWM 输出禁用时的电气状态。
- ESP32-S3 精确 part number、revision/eFuse 读数和所用模组/芯片批次。
- 电机编码器型号、每转脉冲、A/B 相定义、减速比、最大轮速/边沿率。

## 资料回传格式

用户后续可回传清晰的驱动板正反面照片、丝印、原理图/数据手册、连接器针脚表、电源拓扑图和编码器铭牌。照片只能确认可见丝印和接线，不能替代驱动器数据手册中的禁动真值表。
