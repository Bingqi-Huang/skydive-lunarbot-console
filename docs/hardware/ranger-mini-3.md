# Ranger Mini 3.0 移动底盘集成参考

> 来源：《RANGER MINI 3.0 使用手册》V1.1.0（更新 2026-12-10）、`agilexrobotics/ranger_ros2`（`README.md`、`ranger_params.hpp`、`ranger_messenger.cpp`、`ranger_msgs`）、`agilexrobotics/ugv_sdk`。

---

## 1. 硬件规格与电气要点

| 项目 | 参数 |
| --- | --- |
| 外形尺寸（长×宽×高） | `720 × 500 × 345 mm` |
| 轴距 / 轮距 | **`494 mm`**（`0.494 m`） / **`370 mm`**（`0.370 m`） |
| 整备重量 / 额定负载 | 75 kg / **120 kg** |
| 电池 | 磷酸铁锂 `48V 24Ah`（正常电压 `45–54 V`） |
| 动力 / 转向电机 | 350W×4（减速比 1:4.428） / 100W×4（减速比 1:51，双编） |
| 最高速度 | `7.2 km/h`（**`2.0 m/s`**；转向角 >20° 时 CAN 限速 `0.7 m/s`） |
| 最小转弯半径 | 自旋 `0 mm`；阿克曼手册标注 `810 mm`（注意 `ranger_ros2` 源码常数为 `0.47644 m`） |
| 续航 / 充电 / 防护 | 7 h（35 km）/ 1.5 h（20A 充电器）/ IP54 |
| 对外扩展供电 | 尾部 4Pin 航插：**`42–54.6 V`，最大 15 A / 720 W**（引脚：1=VCC, 2=GND, 3=`CAN_H`, 4=`CAN_L`） |
| 车体坐标系 | 原点位于车体中心；**`+X` 朝前，`+Y` 朝左，`+Z` 朝上** |
| 通信接口 | CAN2.0B，**`500 kbps`**，Motorola (MSB) |
| 电机编号（1–8） | 1=右前轮, 2=右后轮, 3=左后轮, 4=左前轮；5=右前转向, 6=右后转向, 7=左后转向, 8=左前转向 |

### 低电量保护与急停
- **SOC < 15%**：前灯闪烁报警，应立即充电。
- **SOC < 10%**：底盘主动切断外部扩展供电与驱动供电，无法接受指令控制。
- **急停开关（Q2）释放后**：遥控模式下需手动按 **KEY1** 清错；CAN 指令模式下需发 **`0x441`（`byte0=0x00`）** 清除急停故障。
- **抱闸版特性**：失电自动抱闸，上电解除；上电后仅在驻车模式（`X` 型锁止）自动开启抱闸。
- **开机前置**：启动前确保四轮朝正前方；默认不开启遥控器时上电进入**待机模式**（需先切 CAN 指令模式才响应运动指令）。

---

## 2. 遥控器（FS-i6s）拨杆说明

| 开关 | 档位与功能 |
| --- | --- |
| **SWB** | 控制模式：**上 = 指令控制（CAN）**；中/下 = 遥控控制（**遥控器拥有最高优先级**） |
| **SWA** | 灯光控制（下 = 关灯，需 SWB 处于遥控模式） |
| **SWC** | 下 = **驻车模式**（四轮呈 X 型锁止） |
| **SWD** | 运动模式：**上** = 前后阿克曼（SL 速度, SR 转角） / 自旋（SL 不动, SR 左右自旋）；**下** = 斜移（SL 速度, SR 转角，最大 90° 即横移） |
| 驱动模式切换 | 先 `SWB=中 → SWC=下`（驻车），再：`SWB=下 + SWC=上` 为**电压驱动**（硬、越障强、噪声大）；`SWB=中 + SWC=上` 为**电流驱动**（默认，软、静音） |
| **KEY1** | 任意情况下按 KEY1 = **强制清除底盘所有错误**（仅确认安全时使用！） |

---

## 3. CAN 接口协议（CAN2.0B / 500 kbps / Motorola MSB）

| CAN ID | 方向 / 周期 / 超时 | 名称 | 载荷定义 |
| --- | --- | --- | --- |
| **`0x421`** | 下发 / 无 / 无 | 控制模式设定 | DLC=1；`B0`: `0x00` 待机（上电默认）/ **`0x01` CAN 指令模式** |
| `0x423` | 下发 / 无 / 无 | 电流/电压驱动 | DLC=1；`B0`: `0x00` 电流（默认）/ `0x01` 电压（**须在 X 型驻车下切换**） |
| **`0x441`** | 下发 / 无 / 无 | 故障清除 | DLC=1；`B0`: `0x00` 清全部非严重故障（含急停释放后清除）；`0x01~0x08` 电机 1~8 通讯故障；`0x09` 欠压；`0x0A` 遥控失联；`0x0B~0x0E` 转向校准；`0x0F` 过流；`0x10` 过温 |
| **`0x141`** | 下发 / 无 / 无 | 运动模型切换 | DLC=1；`B0`: `0x00` 双阿克曼（默认）/ `0x01` 斜移 / `0x02` 自旋 / `0x03` 驻车 |
| **`0x111`** | 下发 / 20 ms / **500 ms** | 运动控制指令 | DLC=8；`B0..1`: `int16` 线速度 (`mm/s`, ±2000，转角>20° 时 ±700)；`B2..3`: `int16` 自旋角速度 (`0.001 rad/s`, ±3259，逆时针为正)；`B4..5`: 保留；`B6..7`: `int16` 内转角 (`0.001 rad`，阿克曼 ±698 / 斜移 ±1571，左转为正) |
| `0x121` | 下发 / 20 ms / 500 ms | 灯光控制 | `B0`: 使能；`B1`: `0`常关 / `1`常开 |
| **`0x211`** | 上报 / 20 ms | 系统状态 | `B0`: 车体状态（`0`正常 `2`异常）；`B1`: 控制模式（`0`待机 `1`CAN `3`遥控）；`B2..3`: `uint16` 电压 (`0.1 V`)；`B4..7`: 32 位故障码（`B7 bit7`=急停，`B7 bit2`=遥控失联，`B7 bit0`=欠压，`B7 bit1`=过压，`B7 bit3..6`=1~4号电机通讯，`B6 bit2..5`=5~8号通讯，`B6 bit6`=过温，`B6 bit7`=过流，`B6 bit0`=驱动错，`B5 bit0..3`=转向零位校准，`B5 bit4`=校准超时） |
| **`0x221`** | 上报 / 20 ms | 运动反馈 | `B0..1`: `int16` 线速度 (`0.001 m/s`)；`B2..3`: `int16` 自旋角速度 (`0.001 rad/s`)；`B6..7`: `int16` 内转角 (`0.001 rad`) |
| `0x291` | 上报 / 20 ms | 运动模型反馈 | DLC=3；`B0`: `0`双阿克曼 `1`斜移 `2`自旋 `3`驻车；`B1`: `0`完成 / **`1`切换中（不响应速度指令）**；`B2`: `0`电流 / `1`电压 |
| `0x271` | 上报 / 20 ms | 四轮转角反馈 | 5~8 号转向角，各 `int16` (`0.001 rad`) |
| `0x281` | 上报 / 20 ms | 四轮转速反馈 | 1~4 号轮速，各 `int16` (`mm/s`) |
| `0x311` / `0x312` | 上报 / 20 ms | 前 / 后轮里程 | 左、右各 `int32` (`mm`) |
| `0x251~0x258` | 上报 / 20 ms | 电机高速反馈 | 转速(`RPM`) / 电流(`0.1 A`) / 位置(`pulse`) |
| `0x261~0x268` | 上报 / 100 ms | 电机低速反馈 | 电压(`0.1 V`) / 驱动温度(`1℃`) / 电机温度（无效） / 状态字节（`b0`欠压 `b2`过流 `b3`过温 `b4`传感器错 `b5`驱动错 `b6`使能） |
| `0x241` | 上报 / 20 ms | 遥控器状态 | 拨杆/摇杆/旋钮 `[-100, 100]` |
| `0x231` | 上报 / 20 ms | 灯光反馈 | 使能/模式/循环计数 |
| `0x361` / `0x362` | 上报 / 500 ms | BMS 电池数据 | `0x361`: `SOC`、`SOH`、`voltage(0.1V)`、`current(0.1A)`、`temp(0.1℃)`；`0x362`: 过压/欠压/高低温/充放电过流告警位 |
| `0x212` | 上报 / 2000 ms | 设备类型识别 | 识别底盘 `0x07 RANGER` 及内/外网节点（V1.1.0 新增） |

---

## 4. ROS 2 驱动（`ranger_ros2`）与源码行为要点

仓库：<https://github.com/agilexrobotics/ranger_ros2>（需配套 `https://github.com/agilexrobotics/ugv_sdk`）。

### 4.1 激活 CAN 与启动节点

```bash
# 每次断电重上电后激活底盘 CAN（注意是 500000！）
sudo modprobe gs_usb
sudo ip link set can0 up type can bitrate 500000
# 或用仓库脚本：sudo bash ~/agilex_ws/src/ranger_ros2/ranger_bringup/scripts/bringup_can2usb.bash

# 启动 Ranger Mini 3.0 底盘节点
ros2 launch ranger_bringup ranger_mini_v3.launch.py
```

参数（默认）：`can_device`/`port_name: can0`、`robot_model: ranger_mini_v3`、`update_rate: 50`、`base_frame: base_link`、`odom_frame: odom`、`odom_topic_name: odom`、`publish_odom_tf: true`（源码默认值 `false`，launch 中可能覆盖，实车请确认 TF 树无冲突）。

### 4.2 话题与消息定义

| 方向 | 话题 | 类型 | 关键字段 |
| --- | --- | --- | --- |
| 订阅 | **`/cmd_vel`** | `geometry_msgs/Twist` | `linear.x`, `linear.y`, `angular.z` |
| 发布 | `/odom` | `nav_msgs/Odometry` | 位姿 + 速度（按当前 `motion_mode` 积分） |
| 发布 | `/system_state` | `ranger_msgs/SystemState` | `vehicle_state`（0正常/1急停/2异常）、`control_mode`（0 RC / 1 CAN）、`error_code`、`battery_voltage`、`motion_mode` |
| 发布 | `/motion_state` | `ranger_msgs/MotionState` | `motion_mode`（0双阿克曼/1斜移/2自旋/3侧滑）、`mode_changing` (`bool`) |
| 发布 | `/actuator_state` | `ranger_msgs/ActuatorStateArray` | 8 电机（`id 0..3` 驱动轮速，`id 4..7` 转向角） |
| 发布 | `/battery_state` | `sensor_msgs/BatteryState` | `voltage`, `temperature`, `current`, `percentage`（SOC） |
| 服务 | **无** | — | 官方 `ranger_ros2` README 中 Services 为空；驻车/清错/驱动模式切换需走 CAN 或扩展驱动 |

### 4.3 `TwistCmdCallback` 源码级避坑要点（对接 `ros_nav_adapter.py` 必读）

从 `ranger_base/src/ranger_messenger.cpp` 实读确认的真实逻辑：

1. **全向控制不是任意 `(vx, vy, wz)` 叠加！**
   - 当 **`msg.linear.y != 0`** 时：强制切换到 `MOTION_MODE_PARALLEL`（四轮平行斜移），速度大小 `hypot(vx, vy)`，方向 `atan(vy/vx)`，**此时 `angular.z` 会被完全忽略！**
   - 当 **`msg.linear.y == 0`** 时：计算 `radius = |vx / wz|`；若 `radius < min_turn_radius (0.47644 m)`（含纯自旋 `vx=0, wz≠0`），切到 `MOTION_MODE_SPINNING`（原地自旋，仅用 `wz`）；否则切到 `MOTION_MODE_DUAL_ACKERMAN`（前后双阿克曼）。
   - **设计建议**：在 `ros_nav_adapter.py` 下发 `/cmd_vel` 时，建议像控制台 `BaseMoveCommand` 一样避免同时发送 `vy≠0` 和 `wz≠0`（纯平移、纯斜移、纯自旋或阿克曼弧线分开处理），并在 `TelemetryFrame.base.steering_mode` 如实回传 `"omni"` / `"spin"` / `"ackermann"`。
2. **模式切换盲区**：切模式时轮子需机械转向，期间 `motion_state.mode_changing == true`，底盘**不响应速度指令**。步进模式（`mode="step"`）最好等 `mode_changing` 变为 `false` 后再计时积分。
3. **驻车保护 Bug**：源码中 `if (parking_mode_ && robot_type_ == RangerSubType::kRangerMiniV2)` 仅判断了 V2，未覆盖 V3。
4. **`RangerMiniV3Params` 常量**：
   `track=0.37 m`, `wheelbase=0.494 m`, `max_linear_speed=2.0 m/s`, `max_angular_speed=3.259 rad/s`, `max_steer_angle_central=0.4782 rad`, `max_steer_angle_ackermann=0.6981 rad`, `max_steer_angle_parallel=1.570 rad`, `min_turn_radius=0.47644 m`。
5. **500 ms 超时保护**：CAN `0x111` 超过 500 ms 未更新底盘自动停机；本控制台 `SafetyGuard` 的 350 ms 看门狗更严格，正好匹配。
6. **电池电量单位核对**：`ranger_messenger.cpp` 直接将 `bms_basic_state.battery_soc`（0–100 或 0–1 取决于 `ugv_sdk` 版本）赋给 `BatteryState.percentage`，实车实测为 `0–100`（如 `100.0`），`RosNavAdapter` 已自动兼容两种量程。
7. **本车 `lunarbot-mini` 主工控机直连部署（`deploy/nav/`）**：
   - 底盘 USB-CAN（唯一序列号 `002300245631511920313857`）接主工控机 Intel 主板 USB 口 `3-4:1.0`（避开易卡死的 ASMedia 扩展控制器 `Bus 5`），由 `lunarbot-base-can.service`（`deploy/nav/setup_base_can.sh`）开机按序列号优先自动映射为 `can0`（`500 kbps`）。
   - `~/agilex_ws` 中 `ranger_messenger.cpp` 注释掉了轮式 `/odom` 发布与 TF 广播，改由 `lunarbot-base-lidar.service`（`deploy/nav/base_lidar.launch.py`）统一拉起 `ranger_base_node` + `rslidar_sdk_node`（`/rslidar_points`）+ 360° `pointcloud_to_laserscan`（`/scan`）+ `rf2o_laser_odometry`（`/odom` + `odom -> base_link` TF）。
   - `lunarbot-slam.service`（默认开机启用，使用 `deploy/nav/lds_2d_lunarbot.lua`，`max_range = 12.0 m`）负责无头 Cartographer 2D 实时建图；需要自主导航时先用 `deploy/nav/save_map.sh <name>` 存图，再 `sudo systemctl start lunarbot-nav2.service`（与 `lunarbot-slam.service` 互斥，自动切换为 Nav2）。
