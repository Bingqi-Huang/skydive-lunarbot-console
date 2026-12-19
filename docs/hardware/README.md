# 硬件与外部接口参考索引（对接 `skydive-lunarbot-console`）

本目录汇总了月球车项目（松灵 **Ranger Mini 3.0** + **PiPER-X 双臂** + **Navis 导航系统** + **Cobot Magic 2.0 套件**）的官方语雀文档、CAN 通信协议、GitHub 源码接口与本地 [技术资料](../../../技术资料) 关键信息，供第二阶段补全真机适配层时直接查阅。

> **范围说明**：按当前开发计划，本目录**不包含升降柱独立控制文档**（升降柱相关代码后续单独提供；底层 IDS850PRO 调试资料保留在仓库外 `技术资料/`）。

## 文档导航

| 文件 | 内容 | 主要对接模块 |
| --- | --- | --- |
| [piperx-arm.md](piperx-arm.md) | PiPER-X 机械臂与 100mm 夹爪参数、官方 MDH / URDF 限位、`pyAgxArm` Python SDK、`agx_arm_ros` ROS2 接口、TCP 偏移与故障排查 | `robot_portal/kinematics/piperx_ik.py`、`robot_portal/backends/piperx_adapter.py` |
| [piperx-can-protocol.md](piperx-can-protocol.md) | PiPER 系列对外 CAN 协议（`2025010` / V1.5-2+，1000 kbps，Motorola MSB）完整帧表与控制时序 | `piperx_adapter.py` 底层调试 / `candump` 排查 |
| [ranger-mini-3.md](ranger-mini-3.md) | Ranger Mini 3.0 底盘参数、遥控器与急停清错、CAN 协议（500 kbps）、`ranger_ros2` 话题与 `TwistCmdCallback` 源码行为 | `robot_portal/backends/ros_nav_adapter.py`、`robot_portal/safety.py` |
| [navis-api.md](navis-api.md) | Navis 导航系统网络配置、HTTP API（`/apiUrl/*`）与 WebSocket API（`:9090`）全量接口、与本控制台字段映射及建图避坑 | `robot_portal/backends/ros_nav_adapter.py`、`shared/protocol/` |
| [cobot-magic-and-can-ops.md](cobot-magic-and-can-ops.md) | Cobot Magic 2.0 开机/接线规范、CAN 绑定脚本、WiFi 主从双臂遥操与人在环接管原理、数据工具链与整机故障速查 | 上机联调、真机 Bring-up 与遥操切换 |

---

## 整机硬件与网络速查（汇总自本地资料 + 官方手册）

| 子系统 | 型号 / 规格 | 关键参数 / 地址 | 备注 |
| --- | --- | --- | --- |
| 移动底盘 | AgileX Ranger Mini 3.0 | CAN2.0B **`500 kbps`**，`720×500×345 mm`，轴距 `0.494 m`，轮距 `0.370 m` | 48V 24Ah，四轮四转，支持双阿克曼 / 斜移 / 自旋 / 驻车 |
| 双机械臂 | AgileX PiPER-X ×2 + 100mm 两指夹爪 | CAN2.0B **`1000 kbps`**，左 `can_left` / 右 `can_right`，供电 **DC 24V（≤26V, ≥10A）** | 工作半径 `669.59 mm`，负载 `1.5 kg`，夹爪行程 `0–100 mm` |
| 相机 | Intel RealSense D435I ×3（3D 模型另含 Orbbec） | 前 `263422073395` / 左 `261722071977` / 右 `263422076564` | 实车需用 `rs-enumerate-devices -s` 确认 |
| 雷达 / IMU | 速腾 Helios（3D 模型）+ CH110 IMU | Navis 默认雷达 IP `192.168.1.200`（待确认是否改过网段） | 注意部分 Cobot Magic 文档示例为 Livox + `hipnuc_imu` |
| 工控机 / 系统 | 机载 Ubuntu（ROS 2 Humble / 或 Navis ROS 1 环境） | 账号 `agilex` / 密码 `agx`；路由器 `192.168.1.1`（`admin`/`admin`） | WiFi `aloha-2493` / `12345678` |
| **IP 待确认项** | Navis 默认 `192.168.1.102` vs 遥操说明 `192.168.1.30` / 主端 `192.168.0.246` | Navis Web 登录：`agilex` / `agilex12345`；HTTP `:80/apiUrl` 或 `:8880`，WS `:9090` | **上机第一步用 `ip a` 实测确认** |

---

## Coding 衔接：现有占位代码 vs 官方真实参数差异清单

对照当前仓库代码，进入 Phase 2 真机联调时必须修正或决策以下 5 项：

1. **`robot_portal/kinematics/piperx_ik.py`（必改）**
   - 当前 `PIPERX_MDH_PLACEHOLDER` 与 `PIPERX_JOINT_LIMITS_PLACEHOLDER` 实际是**标准版 PiPER** 的几何参数，**不是 PiPER-X**。
   - 官方 PiPER-X 的 MDH、`J1~J6` 限位（`pyAgxArm` 与 `agx_arm_urdf` 一致，且与手册 `J6` 有 `±170° vs ±165°` 差异）见 [piperx-arm.md](piperx-arm.md#2-mdh-参数与-urdf-一致性校验)。

2. **`configs/robot.example.yaml`（建议同步修改）**
   - `arms.gripper_max_width_m` 当前为 `0.08`，PiPER-X 配的 100mm 两指大夹爪应为 **`0.10`**（`shared/protocol/commands.py` 的 `ArmGripperCommand.width_m` 上限已经是 `0.10`）。
   - `base.max_vx_mps: 0.50` / `max_vy_mps: 0.35` / `max_wz_rps: 0.80` 均在 Ranger Mini 3.0 物理上限（`2.0 m/s`、`3.259 rad/s`；注意转向 >20° 时底盘 CAN 限速 `0.7 m/s`）以内，作为实验室安全默认值合理。
   - `arms.left/right.z_floor_m` 与 `workspace_min/max` 必须按实车安装高度（以及后续接入的升降柱高度）重新标定。
   - `network.portal_host` 在真实部署前需填入实测工控机静态 IP。

3. **`robot_portal/backends/piperx_adapter.py`（两条接入路径）**
   - **优先推荐 `pyAgxArm` 直连 SocketCAN**（`can_left` / `can_right`，`ArmModel.PIPER_X`，`init_effector(AGX_GRIPPER)`）：延迟最低、不依赖 ROS 版本、直接支持 `set_tcp_offset` / `fk()` / `get_arm_status()` / `move_j()` / `move_js()` / `electronic_emergency_stop()`。
   - **备选 `agx_arm_ros`（ROS 2 Humble/Jazzy）**：通过 `/control/move_j`、`/control/move_js`、`/control/joint_states`、`/feedback/joint_states`、`/feedback/arm_status`（`DiagnosticArray`）接入。
   - **关键安全差异**：`move_j` 有底层平滑；`move_js`（MIT 透传 `0xAD`）**无平滑无规划**，若采用 `joint_stream` 50 Hz 流式控制，必须在 `piperx_adapter.py` 侧做速度限幅与插值。此外**调用 `disable()` 或 `reset()` 会使机械臂立即坠落**，软急停应使用 `electronic_emergency_stop()`（阻尼缓降）。
   - **TCP 偏移**：根据 `piper_x_with_gripper_description.xacro`，`flange_link` → `gripper_base`（`z=0.0045, yaw=+π/2`）→ 指尖（`z=0.138`），总偏移约 **`z = 0.1425 m`**（请实测校准）。
   - **与主臂遥操互斥**：控制台接管从臂前，**必须关闭双端 WiFi 遥操服务**（或拔掉主臂电源），否则主臂与 `robot_portal` 会同时抢占 CAN 控制帧导致甩臂震荡。

4. **`robot_portal/backends/ros_nav_adapter.py`（先确认机载跑哪套导航栈）**
   - **路线 A — Navis 导航系统桥接**：如果机载运行松灵商业 Navis（存在 `:9090` WS 与 `/apiUrl` HTTP），直接用 [navis-api.md](navis-api.md) 里的接口，无需侵入 ROS 依赖！特别注意：
     - `/cmd_vel` **只在导航开启时生效**；探索/非导航态遥控必须发 `/run_management/virtual_joy`。
     - Navis 任务点角度字段 `theta` 是**度（deg）**，而本控制台 `NavGoalCommand.yaw` / `Pose2D.yaw` 是**弧度（rad）**，必须换算。
     - `/scan` 默认在 `compression: "cbor"` 下返回字节流，需按 CBOR 解码。
     - Navis WebSocket 要求定时发送 `ping` 心跳（文档多处写 3s/5s 超时，demo 每 1–2s 发一次）。
   - **路线 B — 开源 ROS 2 导航栈（`ranger_ros2` + Cartographer / Nav2）**：如果机载是标准 ROS 2 Humble（见 `readme-2493(aloha).md` 与 `cobot_magic-2.0 导航用户手册`），直接订阅 `/odom`、`/map`、`/scan`、`/system_state`、`/motion_state`、`/battery_state`，发布 `/cmd_vel`、`/goal_pose`。
     - **重要坑**：在 `ranger_ros2` 中，`TwistCmdCallback` 看到 `linear.y != 0` 会切到 `MOTION_MODE_PARALLEL`（**忽略 `angular.z`**）；切模式期间 `mode_changing == true` 底盘不响应速度指令；且 `ranger_ros2` **目前没有 ROS service**（模式/驻车/清错只能走 CAN 或修改驱动）。详见 [ranger-mini-3.md](ranger-mini-3.md#4-ros-2-驱动ranger_ros2与源码行为要点)。

5. **关于 `assets/urdf/` 与 `assets/calibration/`**
   - 已有本地 CAD 模型位于仓库外 `技术资料/月球车技术资料/月球车-3D模型/`（SolidWorks / STEP），官方 PiPER-X URDF 仓库为 `agilexrobotics/agx_arm_urdf`。
   - 官方文档给出的默认端口/序列号/MDH 不能替代实测外参，上机后仍需完成相机内参、手眼外参、`z_floor_m` 与 `begin/stow` 关节角标定。

---

## 上机勘查清单（SSH 后先执行）

连接工控机后，建议第一时间跑完以下命令，确定 Phase 2 选型：

```bash
# 1. 网络与系统版本
ip a
lsb_release -a
echo "$ROS_DISTRO"

# 2. 检查实际运行的导航与工作空间（判定 Navis 还是开源 ROS2）
ls -la ~/
ss -tlnp | grep -E "80|8880|9090" || true
ros2 node list 2>/dev/null || rostopic list 2>/dev/null || true
ros2 topic list 2>/dev/null || true

# 3. 检查 CAN 接口与波特率（arm=1000000, chassis=500000）
ip -details link show | grep -A 3 "can"

# 4. 检查相机
rs-enumerate-devices -s

# 5. 检查是否仍在跑主从 WiFi 遥操服务
systemctl --user status piper-left-follower piper-right-follower 2>/dev/null || true
```

---

## 原始资料来源汇总

### 语雀官方文档（抓取日期：2026-12-19）
- Cobot Magic 2.0 用户手册（基础版本）：<https://agilexsupport.yuque.com/staff-hso6mo/toh64r/ttbt6utvkpdwvddv>
- Cobot Magic 2.0 用户手册（含故障排查）：<https://agilexsupport.yuque.com/staff-hso6mo/toh64r/fux3tr7y2cdrltgo>
- Cobot Magic 2.0 导航用户手册：<https://agilexsupport.yuque.com/staff-hso6mo/toh64r/cs9lb1thv81zrvuk>
- NAVIS 导航系统软件操作指南：<https://agilexsupport.yuque.com/staff-hso6mo/uvrydi/dbczvd62ge1m478m>
- NAVIS 模块 API（`user-api-0.2.6`，内容更新至 V0.2.8）：<https://agilexsupport.yuque.com/staff-hso6mo/uvrydi/user-api-0.2.6_user-api_user_api>
- NAVIS 网络参数配置指导手册：<https://agilexsupport.yuque.com/staff-hso6mo/uvrydi/swo6ul4h3lpoixp4>
- PiPER-X 用户手册（CN）：<https://agilexsupport.yuque.com/staff-hso6mo/alxgtf/zf0ded864bbne2h1>
- PiPER 系列对外 CAN 通信协议（含 `2025010` 同表旧链接）：<https://agilexsupport.yuque.com/staff-hso6mo/alxgtf/to2lube4enqx5zhi> / <https://agilexsupport.yuque.com/staff-hso6mo/alxgtf/qii9wce225nvworv>
- PiPER-X 模型文件（`PIPER-X简化模型.tar`）：<https://agilexsupport.yuque.com/staff-hso6mo/alxgtf/nv0dsc0nnfgy8272>
- CAN 相关脚本和指令说明：<https://agilexsupport.yuque.com/staff-hso6mo/alxgtf/scmoiimyzpt94sv8>
- 主从遥操原理与人在环动态接管思路：<https://agilexsupport.yuque.com/staff-hso6mo/alxgtf/vq476s29h82fbdrf>
- Ranger Mini 3.0 使用资料（含 RM3 模型附件）：<https://agilexsupport.yuque.com/staff-hso6mo/ttpor0/mqfbcehczwpz58fn>
- Ranger Mini 3.0 用户手册（V1.1.0，2026-12）：<https://agilexsupport.yuque.com/staff-hso6mo/rg519a/fqfo0alugiglumyw>

### 官方 GitHub 仓库
- `pyAgxArm`（推荐机械臂 Python SDK）：<https://github.com/agilexrobotics/pyAgxArm>
- `agx_arm_ros`（机械臂 ROS 2 Humble/Jazzy 驱动）：<https://github.com/agilexrobotics/agx_arm_ros>
- `agx_arm_urdf`（含 `piper_x` URDF / xacro / meshes）：<https://github.com/agilexrobotics/agx_arm_urdf>
- `agx_arm_sim`（MoveIt2 / Gazebo / Isaac Sim）：<https://github.com/agilexrobotics/agx_arm_sim>
- `ranger_ros2`（Ranger Mini V1/V2/V3 ROS 2 驱动）：<https://github.com/agilexrobotics/ranger_ros2>
- `ranger_ros`（ROS 1 驱动）：<https://github.com/agilexrobotics/ranger_ros>
- `ugv_sdk`（底盘 C++ SDK）：<https://github.com/agilexrobotics/ugv_sdk>
- `Navis`（HTTP / WebSocket API Demo 与 `user_api.html`）：<https://github.com/agilexrobotics/Navis>
- `data_tools` / `aloha-agilex`：<https://github.com/agilexrobotics/data_tools> / <https://github.com/agilexrobotics/aloha-agilex>
- `PyAgxArm_demo`（含动态接管 `move_js` / 主从切换示例）：<https://github.com/agilexrobotics/PyAgxArm_demo>
