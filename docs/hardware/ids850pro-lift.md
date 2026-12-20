# IDS850PRO 双独立升降柱集成与开机自动回零指南

本文档汇总月球车（`lunarbot-mini`）上 **左右分体式双 IDS850PRO 升降柱** 的硬件连接、主工控机（`lunarbot-mini-pc`，`192.168.1.148`）实测 ROS 2 接口、`robot_portal` 适配层配置，以及可被任意机载项目复用的 **开机自启 + Scheme B 自动回零守护服务**。

---

## 1. 硬件与串口绑定参数（主工控机实测）

| 项目 | 参数 / 路径 | 说明 |
| --- | --- | --- |
| 宿主机 | 主工控机（`lunarbot-mini-pc`，`192.168.1.148`） | Ubuntu 22.04 + 系统 ROS 2 Humble（非 Conda） |
| 通信总线 | FTDI USB-to-RS232 ×2，波特率 `57600 bps` | 权限规则 `/etc/udev/rules.d/ttyUSB_permission.rules`（`MODE:="0777"`） |
| 左升降柱 | `/dev/serial/by-id/usb-FTDI_USB_Serial_Converter_FTF08GYB-if00-port0` | `motor_id = 1`，标定文件 `~/ids850pro_ws/left_calibration_auto.json` |
| 右升降柱 | `/dev/serial/by-id/usb-FTDI_USB_Serial_Converter_FTF053RV-if00-port0` | `motor_id = 2`，标定文件 `~/ids850pro_ws/right_calibration_auto.json` |
| 有效行程 | `0–690 mm`（`0.00–0.69 m`） | 控制台预设：`travel=0.05 m`、`table=0.30 m`、`high=0.60 m` |
| ROS 2 隔离环境 | `ROS_DOMAIN_ID=222`，`ROS_LOCALHOST_ONLY=1` | 本地环回通信，驱动内置 2.0 s 串口断线自动重连 |

---

## 2. 机载 ROS 2 驱动与话题 / 服务契约

手动启动命令（主工控机系统环境）：

```bash
export ROS_DOMAIN_ID=222
export ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source ~/agilex_ws/install/setup.bash
source ~/ids850pro_ws/install/local_setup.bash
ros2 launch ids850pro_rs232 dual_lift.launch.py
```

启动后创建两个独立节点（`require_rezero_on_start: true`）：
- 左柱命名空间：`/lift/left/ids850pro`
- 右柱命名空间：`/lift/right/ids850pro`

以下以 `ns` 表示 `/lift/left/ids850pro` 或 `/lift/right/ids850pro`：

### 话题（Topics）

| 话题 | 消息类型 | QoS / 关键字段说明 |
| --- | --- | --- |
| `<ns>/online` | `std_msgs/msg/Bool` | 串口链路是否在线 |
| `<ns>/LiftMotorStatePub` | `lifting_msg_pkg/msg/LiftMotorMsg`（回退 `bt_task_msgs/msg/LiftMotorMsg`） | `motor_id`、`init_state`（回零完成后为 `True`）、`back_height`（int32 mm）、`target_height`（int64 mm）、`run_state`、`reach_target_pos`、`stop_flag`、`up_limit`/`down_limit`、`up_limit_height`/`down_limit_height`、`overflow_i`、`overflow_v`、`encode_err`、`pos_bias_over`、`under_vol`、`over_load`、`back_vol`、`back_current`、`motor_speed`、`back_speed`、`fps_error` |
| `<ns>/homing_result` | `std_msgs/msg/String` | `TRANSIENT_LOCAL`（depth=1），状态字符串如 `"rezero running"`、`"rezero completed: ..."`、`"rezero failed: ..."`、`"rezero cancelled: ..."` |

### 服务（Services）

| 服务 | 服务类型 | 请求与返回说明 |
| --- | --- | --- |
| `<ns>/rezero` | `std_srvs/srv/Trigger` | 驱动升降柱下行至机械下限位，并使用标定文件将编码器置零 |
| `<ns>/stop` | `std_srvs/srv/Trigger` | 软件立即停止（同时取消进行中的回零动作） |
| `<ns>/LiftingMotorService`（别名 `move_to`） | `lifting_msg_pkg/srv/LiftMotorSrv`（回退 `bt_task_msgs/srv/LiftMotorSrv`） | 请求：`val: int64`（`[0, 690]` 整数 mm），`mode: int64`（**必须为 `0`**）；响应 `state: int64` 见下表 |

#### `LiftingMotorService` 返回码映射

| `state` | 含义 |
| --- | --- |
| `1` | 指令已接受 |
| `-1` | 模式无效（`mode != 0`）或运动已禁用 |
| `-2` | 目标高度超出行程范围（`0–690 mm`） |
| `-3` | 升降柱未初始化（未回零），需先调用 `rezero` |
| `-4` | 升降柱正忙（正在运动或回零中） |
| `-9` | 串口通信或驱动器故障 |

---

## 3. 开机自启与 Scheme B 自动回零服务（跨项目复用）

为了使主工控机（`192.168.1.148`）上的**任意 ROS 2 项目**（Skydive 控制台、ALOHA、LeRobot、自研脚本）在开机或升降柱断电重启后即可直接调用 `/lift/{left,right}/ids850pro/*`，本仓库提供了一套独立于控制台进程的 systemd 服务：

- `deploy/lift/lunarbot-lift.service`：开机自动启动 `ros2 launch ids850pro_rs232 dual_lift.launch.py`（`Restart=always`，`RestartSec=2`）。
- `deploy/lift/lift_auto_rezero.py`：纯 Python 3.10+ 标准库 + 懒加载 `rclpy` 的 Scheme B 自动回零守护脚本。
  - **开机自动回零**：监听双柱 `online` 与 `LiftMotorStatePub`，仅在确认收到状态且 `online=True && init_state=False`（且未在运动/未报错）时自动触发 `<ns>/rezero`。
  - **中途掉电重连自恢复**：若运行中串口掉线（`online=False`）后重新上电恢复在线且 `init_state=False`，自动重置连续失败计数并重新执行回零。
  - **保护机制**：失败后冷却 `15 s` 重试，连续失败达上限（默认 3 次）后暂停以免反复冲击硬件；重启守护进程时若柱体本身已回零（`init_state=True`），不会重复触发回零。
- `deploy/lift/lunarbot-lift-rezero.service`：绑定 `Requires=lunarbot-lift.service`，以系统 `/usr/bin/python3` 常驻运行 `lift_auto_rezero.py --daemon`。

### 安装与部署

> **安全提示**：启用并启动 Scheme B 自动回零服务后，只要升降柱处于 `init_state=False` 就会**自动向下运行至机械下限位**。执行 `--start-now` 或手动 `systemctl start` 前，务必确认双臂已收起且升降柱行程下方无障碍物。

```bash
# 1. 先演练确认部署命令（不会改动主工控机）
ROBOT_SSH=lunarbot-mini-pc bash scripts/install_lift_service.sh --dry-run

# 2. 部署并设置开机自启（默认不立即启动，待现场确认安全后手动启动）
ROBOT_SSH=lunarbot-mini-pc bash scripts/install_lift_service.sh

# 3. 现场确认升降柱下方安全后，在主工控机手动启动或安装时加 --start-now
ssh lunarbot-mini-pc 'sudo systemctl start lunarbot-lift.service lunarbot-lift-rezero.service'
```

### 其他项目如何复用

安装完成后，文件常驻在主工控机 `/home/agilex/lunarbot_lift_service/`，任何 ROS 2 项目（设置 `ROS_DOMAIN_ID=222`、`ROS_LOCALHOST_ONLY=1`）都可以：

1. **直接查询就绪状态**：
   ```bash
   /usr/bin/python3 /home/agilex/lunarbot_lift_service/lift_auto_rezero.py --status
   /usr/bin/python3 /home/agilex/lunarbot_lift_service/lift_auto_rezero.py --status --json
   ```
2. **在任务脚本启动前阻塞等待双柱回零完成**（若已回零立即返回 0，超时返回 1）：
   ```bash
   /usr/bin/python3 /home/agilex/lunarbot_lift_service/lift_auto_rezero.py --once --timeout 120
   ```
3. **直接调用标准 ROS 2 接口** 控制 `/lift/{left,right}/ids850pro/LiftingMotorService`、`rezero` 与 `stop`。

---

## 4. `robot_portal` 控制台集成与安全联动

- 适配层：`robot_portal/backends/lift_adapter.py`（`Ids850ProLiftAdapter`）
  - 支持 `lift.driver` 取值：`ids850pro_ros2`（默认）、`ros_topic`（兼容单话题）、`noop`（无硬件联调）；可通过环境变量 `LUNARBOT_LIFT_DRIVER` 覆盖。
  - `rclpy.init()` 做 `if not rclpy.ok()` 防护，独立节点 `skydive_lift_adapter` 与独立 `SingleThreadedExecutor` 线程运行，可与 `RosNavAdapter` 共存，也可在 `nav_driver: "navis"` 时独立工作。
  - 所有 ROS 2 服务调用均在 `RealRobotBackend._lock` 外及 FastAPI 线程池中执行，不阻塞 20 Hz 控制循环。
- 急停与看门狗联动：
  - 触发急停（`engage_estop`）或通信看门狗超时时，`RealRobotBackend` 自动调用 `lift_hw.stop_all()` 停止双柱运动并取消进行中的回零。
  - 控制台界面（操作页）提供左右高度独立读数、就绪/回零/故障状态徽标、轴选择（双柱 / 左 / 右）、步进升降、预设位（最低 / 桌面 / 高位）、回零与急停停柱按钮。
