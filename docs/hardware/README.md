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

## Coding 衔接：参数对齐状态与待上机确认项

基于最新合并的 `RealRobotBackend` / `PiperXHardwareAdapter` / `RosNavAdapter` / `PiperXKinematics`，以下硬件参数与 SDK 接口**已写入代码**（其余待实车上机确认）：

1. **`robot_portal/kinematics/piperx_ik.py`（✅ 已更新为官方 PiPER-X 参数）**
   - 已用官方 PiPER-X MDH、`J1~J6` 限位（J6 保守 `±165°`）替换原标准版 PiPER 占位常量，并保留 `PIPERX_DEFAULT_TCP_OFFSET_M = 0.1425` 常量（默认 `fk()` 仍返回法兰系以对齐 `get_flange_pose()`）。
   - 已发现并修正运动学链差异：PiPER-X 为 **`Yaw(J1)-Pitch(J2)-Pitch(J3)-Pitch(J4)-Yaw(J5)-Roll(J6)`**（区别于标准 PiPER 的 `J4` roll / `J5` pitch），`home` / `stow` 预设已将 `J5` 归零以保持左右臂镜像对称，详见 [piperx-arm.md](piperx-arm.md#2-mdh-参数与-urdf-一致性校验)。

2. **`configs/robot.example.yaml`（✅ 已更新默认参数）**
   - `arms.gripper_max_width_m` 已改为 **`0.10`**（PiPER-X 大夹爪 100 mm），新增 `pyagxarm_firmware`、`can_interface_type`、`gripper_force_n`。
   - 注释中的 `mdh` / `joint_limits` 示例已同步为官方 PiPER-X 数值，`ros.pointcloud_topic` 提示核对 Helios `/rslidar_points` vs `/velodyne_points`。
   - **待实测**：`network.portal_host`（真实 IP）、`arms.left/right.z_floor_m` 与 `workspace_min/max`（需按实车安装高度标定）。

3. **`robot_portal/backends/piperx_adapter.py`（✅ 已修复 `pyAgxArm` 关键 API）**
   - 已修复：`firmeware_version` / `interface="socketcan"` 透传、`init_effector(AGX_GRIPPER)` 初始化、`effector.get_gripper_status().msg.value` 读取、`effector.move_gripper_m(value=..., force=...)` 控制、急停优先走阻尼 **`electronic_emergency_stop()`**（避免误跌落至 `disable()`），恢复时仅在急停状态后执行 `reset()` 再重试 `enable()`。
   - 仍可按需扩展：若后续切到 `move_js`（MIT 透传 `0xAD`）高频流式控制，需自做单步 Δq 限幅与插值。
   - **与主臂遥操互斥**：控制台接管从臂前，**必须关闭双端 WiFi 遥操服务**（或拔掉主臂电源），否则主臂与 `robot_portal` 会同时抢占 CAN 控制帧导致甩臂震荡。

4. **`robot_portal/backends/ros_nav_adapter.py`（⏳ 待上机确认机载导航栈路线）**
   - 当前实现为**路线 B — 开源 ROS 2 / ROS 1 标准话题桥接**（`/cmd_vel`、`/odom`、`/map`、`/scan` 或 `PointCloud2`、`/goal_pose`、`/plan`、`/battery_state`）。
     - **重要坑**：在 `ranger_ros2` 中，`TwistCmdCallback` 看到 `linear.y != 0` 会切到 `MOTION_MODE_PARALLEL`（**忽略 `angular.z`**）；切模式期间 `mode_changing == true` 底盘不响应速度指令；且 `ranger_ros2` **目前没有 ROS service**（模式/驻车/清错只能走 CAN 或修改驱动）。详见 [ranger-mini-3.md](ranger-mini-3.md#4-ros-2-驱动ranger_ros2与源码行为要点)。
   - **路线 A — Navis 导航系统桥接**：如果机载运行松灵商业 Navis（存在 `:9090` WS 与 `/apiUrl` HTTP），可新增 Navis 适配层调用 [navis-api.md](navis-api.md) 接口：
     - `/cmd_vel` **只在导航开启时生效**；探索/非导航态遥控必须发 `/run_management/virtual_joy`。
     - Navis 任务点角度字段 `theta` 是**度（deg）**，而本控制台 `NavGoalCommand.yaw` / `Pose2D.yaw` 是**弧度（rad）**，必须换算。
     - `/scan` 默认在 `compression: "cbor"` 下返回字节流，需按 CBOR 解码。
     - Navis WebSocket 要求定时发送 `ping` 心跳（文档多处写 3s/5s 超时，demo 每 1–2s 发一次）。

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
