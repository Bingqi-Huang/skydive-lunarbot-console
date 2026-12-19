# PiPER-X 机械臂与夹爪集成参考

> 来源：《PIPER X 用户手册(CN)》V1.1.0（更新 2026-12-11）、`agilexrobotics/agx_arm_urdf`、`agilexrobotics/pyAgxArm`（`constants.py` / `piper_api.md` / `agx_gripper_api.md`）、`agilexrobotics/agx_arm_ros`（README）。
> 完整 CAN 帧定义见 [piperx-can-protocol.md](piperx-can-protocol.md)。

---

## 1. 硬件规格与电气要点

### 1.1 机械臂本体（PiPER-X）

| 项目 | 指标 |
| --- | --- |
| 自由度 | 6 |
| 额定有效负载 | **1.5 kg** |
| 本体重量 | 4.5 kg |
| 重复定位精度 | ±0.1 mm |
| 工作半径 | **669.59 mm** |
| 标准供电电压 | **DC 24V**（**严禁超过 26V**，外部稳压电源电流 ≥ 10 A） |
| 功耗 | 综合 ≤ 40 W，最大 ≤ 120 W |
| 通信接口 | CAN2.0B 标准帧，**1000 kbps**，Motorola (MSB) |
| 底座安装孔 | `70 mm × 70 mm`，4× M5 |
| 工作环境 | `-20℃ ~ 50℃`，湿度 25%–85% 非冷凝，IP22 |
| 奇异位置 | ① J1 与 J5 共轴；② J1 与 J6 共轴 |
| 零点姿势 | J1 对准底座刻度；J2、J3 自然下放抵住限位；J4 上扬抵住限位；面向机械臂 J5 顺时针抵住限位；J6 当前位置为零点 |

> **上电顺序与防零点漂移**：每次上电前先将机械臂置于零位附近（确保 J1 刻度对齐），按 `J2连接口 → CAN线 → 末端XT30 → 电源航插（红点朝下） → AC适配器上电（等待绿灯闪烁） → 插USB` 顺序操作。

### 1.2 电气指示与 CAN 终端电阻

- **底座状态指示灯**：绿灯闪烁 = 正常；绿灯常亮 = 初始化中；红灯闪烁 = 异常或进入升级模式（优先排查）。
- **末关节示教按钮灯**：灭 = 停止/结束；绿灯常亮 = 拖动示教记录中（最长 3 分钟，会覆盖前一段）；绿灯闪烁（500 ms）= 轨迹复现中。
  - 示教后切回上位机/CAN 控制前，务必确认指示灯已熄灭，先切到**待机模式**再切到 **CAN 模式**。
- **CAN 匹配电阻拨片**：单臂保持默认（1 ON / 向下，2 OFF / 向上，约 60 Ω）；多于两条从臂时，仅保留一条从臂 1 ON、2 OFF，其余 1/2 全 OFF。
- **末端 XT30 (2+2) 接口**：24V / 2A MAX，**仅限接松灵自有末端设备**，严禁接入其他 CAN 设备。
- **CAN 线色**：航空线 **黄 = `CAN_H`**，**蓝 = `CAN_L`**。

### 1.3 两指夹爪与示教器参数（选配）

| 参数 | 两指大夹爪 | 示教器 |
| --- | --- | --- |
| 本体重量 | 500 g | 550 g |
| 精度 | ±0.5 mm | ±0.5 mm |
| 开合行程 | **`0–100 mm`**（`0.10 m`） | `0–100 mm` |
| 夹持力 | 额定 40 N / 最大 50 N（SDK 控力范围通常为 `0.5–3.0 N`，见下方说明） | — |
| 供电 / 功耗 | DC 24V，综合 ≤ 30 W / 最大 ≤ 50 W | DC 24V，综合 ≤ 30 W / 最大 ≤ 50 W |
| 安装方式 | 法兰防呆 + M3×14 沉头螺栓 + J6 XT30 | 同左 |

> **与 `configs/robot.example.yaml` 的差异**：已将 `arms.gripper_max_width_m` 从 `0.08` 修正为 **`0.10`**（与 `shared/protocol/commands.py` 一致）。

---

## 2. MDH 参数与 URDF 一致性校验

`piper_x` 的 Modified DH（Craig 约定：`Rot_x(α) · Trans_x(a) · Rot_z(θ + θ_offset) · Trans_z(d)`）参数在《PIPER X 用户手册(CN)》与 `pyAgxArm` (`ROBOT_MDH_PRESET["piper_x"]`) 中**完全一致**，且已在本会话中与 `agx_arm_urdf/piper_x/urdf/piper_x_description.urdf` 做过数值正向运动学核对（位置误差 **`0.26 mm`**，源自 `d6 = 0.03526 m` vs URDF `-0.035 m`；旋转误差 `1.2e-7`）。

> **状态**：官方 PiPER-X MDH、限位（J6 保守 `±165°`）和 `100 mm` 夹爪参数已写入 `robot_portal/kinematics/piperx_ik.py` 与 `configs/robot.example.yaml`。
> **关键构型差异**：PiPER-X 为 **`Yaw(J1) - Pitch(J2) - Pitch(J3) - Pitch(J4) - Yaw(J5) - Roll(J6)`**，不同于标准 PiPER 的 `Yaw - Pitch - Pitch - Roll - Pitch - Roll`。因此 `J5 = 0` 时左右臂镜像对称；`J5 ≠ 0` 会令末端偏航旋转（同号会同向偏转）。

### 2.1 官方 PiPER-X MDH 表（单位：m / rad）

| Link | `d (m)` | `a (m)` | `alpha (rad)` | `theta_offset (rad)` |
| --- | ---: | ---: | ---: | ---: |
| L1 | `0.123` | `0.0` | `0.0` | `π` (`3.141592653589793`) |
| L2 | `0.0` | `0.0` | `+π/2` (`1.5707963267948966`) | `7.78°` (`0.13578661580515886`) |
| L3 | `0.0` | `0.28503` | `0.0` | `162.61°` (`2.8380798966679794`) |
| L4 | `0.0` | `0.27364` | `0.0` | `4.62°` (`0.08063421144213803`) |
| L5 | `0.0` | `0.07466` | `-π/2` (`-1.5707963267948966`) | `+π/2` (`1.5707963267948966`) |
| L6 | `0.03526` | `0.0` | `+π/2` (`1.5707963267948966`) | `0.0` |

### 2.2 关节限位、速度与力矩系数对照

| 关节 | 手册限位 | `pyAgxArm` / URDF 限位（deg） | `pyAgxArm` 限位（rad） | 手册最大速度 | `piperx_ik.py` 现占位（标准 PiPER） |
| --- | --- | --- | --- | --- | --- |
| J1 | `±154°` | `[-150.0, 150.0]` | `[-2.617994, 2.617994]` | `180°/s` | `±2.6179`（150°） |
| J2 | `0°~195°` | `[0.0, 180.0]` | `[0.0, 3.141593]` | `195°/s` | `[0.0, 3.14]` |
| J3 | `-175°~0°` | `[-170.0, 0.0]` | `[-2.967060, 0.0]` | `180°/s` | `[-2.967, 0.0]` |
| J4 | **`±90°`** | **`[-89.0, 89.0]`** | **`[-1.553344, 1.553344]`** | `225°/s` | `±1.745`（100° ❌） |
| J5 | **`±90°`** | **`[-89.0, 89.0]`** | **`[-1.553344, 1.553344]`** | `225°/s` | `±1.22`（70° ❌） |
| J6 | **`±165°`** | **`[-170.0, 170.0]`** | **`[-2.967060, 2.967060]`** | `225°/s` | `±2.0944`（120° ❌） |

> **限位取值建议**：J1–J5 使用 `pyAgxArm`/URDF 更保守的限位即可；J6 在手册中写 `±165°`、URDF/SDK 中写 `±170°`，建议上机先用 CAN `0x472`/`0x473`（或 `robot.get_joint_angle_vel_limits()`）读回固件真实限位后再定案，默认保守取 `±165°`（`±2.8798 rad`）。

`pyAgxArm` 电机力矩换算系数（`torque = current * k * b * c`）：
- `k = (1.18125, 1.65375, 1.18125, 0.9576, 0.9576, 0.9576)`
- `b = (4.0, 2.5, 4.0, 1.2, 0.8, 1.0)`
- `c = (1.0, 1.0, 1.0, 1.0723, 1.016565, 0.813252)`

### 2.3 法兰到夹爪 TCP 偏移（源自 `piper_x_with_gripper_description.xacro`）

| 变换 | `xyz (m)` | `rpy (rad)` |
| --- | --- | --- |
| `link6` → `flange_link` | `[0, 0, 0]` | `[0, 0, 0]` |
| `flange_link` → `gripper_base` | `[0, 0, 0.0045]` | `[0, 0, +1.5707963]` |
| `gripper_base` → `gripper_link1/2` 指根/指面参考 | `[0, 0, 0.138]` | `[+1.5707963, 0, 0 / -π]` |

- 法兰到夹爪指尖基准约 **`z = 0.0045 + 0.138 = 0.1425 m`**（如更换指垫或使用自定义 TCP，上机实测标定后填入 `set_tcp_offset([0, 0, tcp_z, 0, 0, 0])` 与 `assets/calibration/piperx_site.yaml`）。
- 官方 URDF 包地址：<https://github.com/agilexrobotics/agx_arm_urdf>（子目录 `piper_x/urdf/` 含 `piper_x_description.urdf` 与 `piper_x_with_gripper_description.xacro`）。

### 2.4 可直接替换 `piperx_ik.py` 占位常量的片段

```python
PIPERX_MDH = {
    "a": np.array([0.0, 0.0, 0.28503, 0.27364, 0.07466, 0.0], dtype=float),
    "alpha": np.array([0.0, math.pi / 2, 0.0, 0.0, -math.pi / 2, math.pi / 2], dtype=float),
    "theta_offset": np.array(
        [
            math.pi,
            math.radians(7.78),
            math.radians(162.61),
            math.radians(4.62),
            math.pi / 2,
            0.0,
        ],
        dtype=float,
    ),
    "d": np.array([0.123, 0.0, 0.0, 0.0, 0.0, 0.03526], dtype=float),
}

# Match pyAgxArm / URDF limits, with conservative J6 (±165° from manual; verify via 0x473 on hardware)
PIPERX_JOINT_LIMITS = np.array(
    [
        [-2.617994, 2.617994],   # J1: ±150°
        [0.0, 3.141593],         # J2: 0° ~ 180°
        [-2.967060, 0.0],        # J3: -170° ~ 0°
        [-1.553344, 1.553344],   # J4: ±89°
        [-1.553344, 1.553344],   # J5: ±89°
        [-2.879793, 2.879793],   # J6: ±165° (URDF/SDK allows ±170°)
    ],
    dtype=float,
)
```

---

## 3. 接入方式 A（推荐）：`pyAgxArm` Python SDK

仓库：<https://github.com/agilexrobotics/pyAgxArm>（支持 Ubuntu 18.04–24.04、Python 3.6–3.14、Linux `socketcan`）。

### 3.1 安装与实例化

```bash
pip3 install python-can
pip3 install "git+https://github.com/agilexrobotics/pyAgxArm.git"
```

```python
import time
from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel, PiperFW

# 固件版本映射:
#   PiperFW.DEFAULT -> ≤ S-V1.8-2
#   PiperFW.V183    -> S-V1.8-3 ~ S-V1.8-7
#   PiperFW.V188    -> = S-V1.8-8
#   PiperFW.V189    -> ≥ S-V1.8-9
cfg = create_agx_arm_config(
    robot=ArmModel.PIPER_X,
    firmeware_version=PiperFW.DEFAULT,  # 注: 参数名官方拼写为 firmeware_version
    interface="socketcan",
    channel="can_left",                 # 右臂用 can_right
)
arm = AgxArmFactory.create_arm(cfg)
gripper = arm.init_effector(arm.OPTIONS.EFFECTOR.AGX_GRIPPER)
arm.connect()
arm.set_tcp_offset([0.0, 0.0, 0.1425, 0.0, 0.0, 0.0])  # 按实测校准

while not arm.enable():
    time.sleep(0.01)
arm.set_speed_percent(50)
```

> **注意拼写**：`create_agx_arm_config` 的参数名在官方源码里确实拼作 **`firmeware_version`**（多一个 `e`）。
> 上机后先用 `arm.get_firmware()` 读取实际固件版本，若 ≥ `S-V1.8-8` 可选对应 `PiperFW.V188` / `PiperFW.V189`（`get_ik_joint_angles()` 需要 V188+；`S-V1.8-5` 以下从 MIT/示教切回位置模式必须先 `reset()`）。

### 3.2 核心 API 速查

| 分类 | 方法签名 | 说明 / 单位 |
| --- | --- | --- |
| 连接/状态 | `connect()` / `disconnect()` / `is_ok()` / `get_fps()` | 通信状态与帧率 |
| 综合状态 | `get_arm_status()` | 返回 `.msg.{ctrl_mode, arm_status, mode_feedback, teach_status, motion_status, trajectory_num, err_code, err_status}`；`motion_status==0` 为到位 |
| 关节角 | `get_joint_angles()` | `.msg`: `[j1..j6]`（**rad**） |
| 位姿 | `get_flange_pose()` / `get_tcp_pose()` | `.msg`: `[x, y, z, roll, pitch, yaw]`（**m / rad**，ZYX RPY） |
| TCP 转换 | `set_tcp_offset(pose)` / `get_flange2tcp_pose(fp)` / `get_tcp2flange_pose(tp)` | 仅保存在 SDK 实例内，不下发给控制器 |
| 离线运动学 | `fk(joint_angles)` | 内置 MDH 正解，返回法兰位姿 `[x,y,z,r,p,y]` |
| 控制器 IK 反馈 | `get_ik_joint_angles()` | 仅 `PiperFW.V188+` 且调用 `move_p()` 后有效 |
| 电机/驱动 | `get_motor_states()` / `get_driver_states()` / `get_joints_enable_status_list()` | 电流/力矩/电压/温度/故障 |
| 参数设置 | `set_speed_percent(0..100)` / `set_installation_pos("horizontal"\|"left"\|"right")` / `set_payload(...)` | 位置速度模式生效（MIT/`move_js` 下无效） |
| 使能/急停 | `enable(255)` / **`disable(255)`** / **`electronic_emergency_stop()`** / **`reset()`** | **⚠️ `disable()` 与 `reset()` 无抱闸会立即坠落！急停优先用 `electronic_emergency_stop()`（阻尼缓降）** |
| 运动控制 | `move_j(joints_rad)` | 位置速度关节空间运动（有底层平滑） |
| 运动控制 | `move_js(joints_rad)` | **MIT 透传关节控制（无平滑无规划，高频跟随专用，需自做限速/插值）** |
| 运动控制 | `move_p(pose)` / `move_l(pose)` / `move_c(s, m, e)` | 笛卡尔点位/直线/圆弧（`move_l` 不可高频连续发送） |
| 单关节 MIT | `move_mit(...)` | 高风险力控接口，控制台一般不使用 |
| 限位/清错 | `get_joint_angle_vel_limits()` / `clear_joint_error(...)` / `set_crash_protection_rating(...)` | 启动自检与诊断 |
| 夹爪控制 | `gripper.move_gripper_m(value=0.05, force=1.0)` | 宽度 **m**（`0.0~0.10`），力 **N**（`0.5~3.0`） |
| 夹爪状态 | `gripper.get_gripper_status()` / `gripper.get_gripper_ctrl_states()` / `gripper.disable_gripper()` | 读取行程、扭矩、使能/回零/故障标志 |

### 3.3 对接 `PiperXHardwareAdapter` 的实现建议

1. 初始化左右两实例（`can_left` / `can_right`），分别调用 `init_effector(AGX_GRIPPER)` 与 `connect()`。
2. 每次收到 `ArmDeltaCommand`（增量 Δxyz / Δrpy）：
   - 先用 `SafetyGuard.guard_arm_target()` 检查 `z_floor_m`、工作空间软限位与双臂最小间距（默认 8 cm）。
   - 用 `PiperXKinematics.ik_bounded()`（使用第 2.4 节官方 MDH 与限位）求目标关节角 `q_target`。
   - 50 Hz 流式下发：建议初期先验证 `move_j()`（平滑稳妥）；确认频率和抖动达标后再按需切 `move_js()`（务必加单步最大 Δq 限幅和线性插值）。
   - 执行结束对比 `get_tcp_pose()` 与下发目标，用 `SafetyGuard.check_pose_divergence()`（默认 6 cm）检出静默丢帧后重新同步设定点。
3. 夹爪 `ArmGripperCommand` 直接调用 `gripper.move_gripper_m(width_m, force=1.0)`；`open` → `0.10`（或配置值），`close` → `0.0`。
4. 急停 `engage_estop()` 调用 `arm.electronic_emergency_stop()`（阻尼缓降）；恢复时调用 `reset()` 后**不要**盲目自动拉起，需提醒操作者扶住或确认安全后再 `enable()`。

---

## 4. 接入方式 B（备选）：`agx_arm_ros`（ROS 2 Humble / Jazzy）

仓库：<https://github.com/agilexrobotics/agx_arm_ros>（依赖 `pyAgxArm` + `agx_arm_urdf` 子模块）。

### 4.1 启动命令与关键参数

```bash
ros2 launch agx_arm_ctrl start_single_agx_arm.launch.py \
  can_port:=can_left arm_type:=piper_x effector_type:=agx_gripper \
  namespace:=left tcp_offset:='[0.0, 0.0, 0.1425, 0.0, 0.0, 0.0]' \
  auto_enable:=true speed_percent:=50
```

关键参数：`can_port`、`arm_type`（`piper_x`）、`effector_type`（`agx_gripper`）、`namespace`、`auto_enable`、`fast_mode`（`true` 时 `/control/joint_states` 底层走 `move_js`）、`speed_percent`（1–100）、`fw_version`（如 `v189`；主从同接一个 CAN 时必显式指定）、`pub_rate`（默认 200 Hz）、`tcp_offset`、`gripper_default_effort`（默认 `1.0 N`）、`control_enabled`。

### 4.2 话题与服务一览

| 方向 | 话题 / 服务 | 类型 | 说明 |
| --- | --- | --- | --- |
| 反馈 | `/feedback/joint_states` | `sensor_msgs/JointState` | `joint1`~`joint6`（rad/rad·s⁻¹/Nm）+ `gripper`（`[0, 0.1] m`） |
| 反馈 | `/feedback/tcp_pose` | `geometry_msgs/PoseStamped` | TCP 位姿 |
| 反馈 | `/feedback/arm_status` | `diagnostic_msgs/DiagnosticArray` | 30 Hz，字段含 `ctrl_mode`、`arm_status`、`mode_feedback`、`teach_status`、`motion_status`、`err_status`、`joint_angle_limit`、`communication_status_joint` |
| 反馈 | `/feedback/motor_status` | `diagnostic_msgs/DiagnosticArray` | 30 Hz（2s 过期变 `STALE`），逐关节电压/温度/电流/使能/故障标志 |
| 反馈 | `/feedback/gripper_status` | `diagnostic_msgs/DiagnosticArray` | `driver_enable_status`、`homing_status` 及 6 故障位 |
| 控制 | `/control/joint_states` | `sensor_msgs/JointState` | 同时控臂关节 + `gripper`（宽度 `[0, 0.1] m`，`effort` 控力 `[0.5, 3.0] N`，越界会拒执） |
| 控制 | `/control/move_j` | `sensor_msgs/JointState` | 位置速度关节运动 |
| 控制 | `/control/move_js` | `sensor_msgs/JointState` | MIT 透传关节运动 |
| 控制 | `/control/move_p` / `/control/move_l` | `geometry_msgs/PoseStamped` | 点位 / 直线运动 |
| 控制 | `/control/move_c` | `geometry_msgs/PoseArray` | 圆弧运动（起/中/终三点） |
| 控制 | `/control/move_mit` | `agx_arm_msgs/MoveMITMsg` | 单/多关节 MIT |
| 服务 | `/enable_agx_arm` | `std_srvs/SetBool` | 使能/失能（退出节点不自动失能，停机前建议调 `false`） |
| 服务 | `/control_enable` | `std_srvs/SetBool` | 门控 `/control/*` |
| 服务 | `/move_home` / `/emergency_stop` / `/exit_teach_mode` | `std_srvs/Empty` | 回零 / 急停 / 退出示教（<1.8.5 固件才需要，回零后有坠落风险） |

> **枚举说明**：`arm_status`: `0` 正常 / `1` 急停 / `2` 无解 / `3` 奇异点 / `4` 超限 / `5` 关节通信异常 / `7` 碰撞 / `9` 关节异常 / `14` 主控 NTC 过温 / `15` 释放电阻 NTC 过温。`mode_feedback`: `0` MOVE_P / `1` MOVE_J / `2` MOVE_L / `3` MOVE_C / `4` MOVE_MIT / `5` MOVE_CPV（`pyAgxArm` V188+ 中 `0x06` 也为 MOVE_MIT）。

---

## 5. 上位机与官方附件

- 官方 Windows 上位机 `ArmRobotUA` 下载说明：<https://agilexsupport.yuque.com/staff-hso6mo/alxgtf/zqqdzeszald0i0dz>（仅在固件升级、调碰撞等级 0–8、重设零点、孤立排障时使用）。
- 官方模型文件（`PIPER-X简化模型.tar`）：<https://agilexsupport.yuque.com/staff-hso6mo/alxgtf/nv0dsc0nnfgy8272>
- MoveIt2 / Gazebo / Isaac Sim：<https://github.com/agilexrobotics/agx_arm_sim>
