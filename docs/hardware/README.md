# 硬件与外部接口参考索引（对接 `skydive-lunarbot-console`）

本目录汇总了月球车项目（松灵 **Ranger Mini 3.0** + **PiPER-X 双臂** + **Navis 导航系统** + **Cobot Magic 2.0 套件**）的官方语雀文档、CAN 通信协议、GitHub 源码接口与本地 [技术资料](../../../技术资料) 关键信息，供第二阶段补全真机适配层时直接查阅。

> **范围说明**：本目录汇总月球车全套硬件接口（移动底盘、双机械臂、Navis 导航、双 IDS850PRO 升降柱及 CAN/Wi-Fi 遥操规范）；底层厂家资料保留在仓库外 `技术资料/`。

## 文档导航

| 文件 | 内容 | 主要对接模块 |
| --- | --- | --- |
| [real-bringup.md](real-bringup.md) | `lunarbot-mini` 实车网络拓扑、8+1 项开机自启服务、离线部署、已调优底盘/雷达/零掉臂参数与排障手册 | 全栈部署、日常开机与控制台运维 |
| [piperx-arm.md](piperx-arm.md) | PiPER-X 机械臂与 100mm 夹爪参数、官方 MDH / URDF 限位、`pyAgxArm` Python SDK、`agx_arm_ros` ROS2 接口、TCP 偏移与故障排查 | `robot_portal/kinematics/piperx_ik.py`、`robot_portal/backends/piperx_adapter.py` |
| [piperx-can-protocol.md](piperx-can-protocol.md) | PiPER 系列对外 CAN 协议（`2025010` / V1.5-2+，1000 kbps，Motorola MSB）完整帧表与控制时序 | `piperx_adapter.py` 底层调试 / `candump` 排查 |
| [ranger-mini-3.md](ranger-mini-3.md) | Ranger Mini 3.0 底盘参数、遥控器与急停清错、CAN 协议（500 kbps）、`ranger_ros2` 话题与 `TwistCmdCallback` 源码行为 | `robot_portal/backends/ros_nav_adapter.py`、`robot_portal/safety.py` |
| [navis-api.md](navis-api.md) | Navis 导航系统网络配置、HTTP API（`/apiUrl/*`）与 WebSocket API（`:9090`）全量接口、与本控制台字段映射及建图避坑 | `robot_portal/backends/navis_adapter.py`、`shared/protocol/` |
| [ids850pro-lift.md](ids850pro-lift.md) | 左右独立 IDS850PRO 升降柱硬件串口、ROS 2 话题/服务契约、`Ids850ProLiftAdapter` 与可复用开机自启 / Scheme B 自动回零服务 | `robot_portal/backends/lift_adapter.py`、`deploy/lift/` |
| [cobot-magic-and-can-ops.md](cobot-magic-and-can-ops.md) | Cobot Magic 2.0 开机/接线规范、CAN 绑定脚本、WiFi 主从双臂遥操与人在环接管原理、数据工具链与整机故障速查 | 上机联调、真机 Bring-up 与遥操切换 |

---

## 整机硬件与网络速查（汇总自本地资料 + 官方手册）

| 子系统 | 型号 / 规格 | 关键参数 / 地址 | 备注 |
| --- | --- | --- | --- |
| 移动底盘 | AgileX Ranger Mini 3.0 | CAN2.0B **`500 kbps`**，`720×500×345 mm`，轴距 `0.494 m`，轮距 `0.370 m` | 48V 24Ah，四轮四转，支持双阿克曼 / 斜移 / 自旋 / 驻车 |
| 双机械臂 | AgileX PiPER-X ×2 + 100mm 两指夹爪 | CAN2.0B **`1000 kbps`**，左 `can_left` / 右 `can_right`，供电 **DC 24V（≤26V, ≥10A）** | 工作半径 `669.59 mm`，负载 `1.5 kg`，夹爪行程 `0–100 mm` |
| 双升降柱 | IDS850PRO 左右独立 ×2 | USB-RS232 `57600 bps`，行程 `0–690 mm`，`/lift/{left,right}/ids850pro` | 已集成 `Ids850ProLiftAdapter` 与 systemd Scheme B 自动回零服务，详见 [ids850pro-lift.md](ids850pro-lift.md) |
| 相机 | Intel RealSense D435I ×3（3D 模型另含 Orbbec） | 前 `263422073395` / 左 `261722071977` / 右 `263422076564` | ✅ 已在 `lunarbot-mini` 主工控机实测完全匹配 |
| 雷达 / IMU | 速腾 Helios（`RSHELIOS_16P`，`6699`/`7788`）+ CH110 IMU | 激光雷达（`192.168.1.200`），`des_ip_addr` 指向 Navis 导航主机（`192.168.1.102`） | 由 Navis 导航主机接收点云建图导航；`NavisAdapter` 同步开启车体外轮廓自滤除（可按需切回主工控机 `nav_driver: "ros"`） |
| 主工控机（`lunarbot-mini-pc`） | Ubuntu 22.04.5 LTS（ROS 2 Humble，双臂/相机/升降柱/`robot_portal`） | 静态 IP `192.168.1.148/24`，账号 `agilex`（**SSH 已改 Key-only，禁密码**） | `ROS_DOMAIN_ID=222`、`ROS_LOCALHOST_ONLY=1`；`robot_portal` 通过 `NavisAdapter` 桥接 Navis 导航主机，同时直控双臂、双升降柱与 3 路 D435i |
| Navis 导航主机 | Ubuntu 18.04（商业 Navis 导航，ROS 1 环境） | `192.168.1.102`（当前主线 `nav_driver: "navis"`） | 接管 Ranger Mini 3.0 底盘 USB-CAN 与速腾激光雷达；HTTP `/apiUrl` + WS `:9090` |
| 网络路由器 | 实验室主路由 + 车载子路由（均为 Xiaomi BE6500） | 实验室主路由（`192.168.1.1`，SSID `LunarBot`）；车载路由器（`192.168.1.236` / 原 `.129`） | 主臂遥操电脑已静态绑定至 `192.168.1.149`（MAC `34:fd:70:73:79:68`，SSH 已配公钥，别名 `lunarbot-leader`） |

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

3. **`robot_portal/backends/piperx_adapter.py`（✅ 已在实车验证并通过零掉臂加固）**
   - 已实现：`firmeware_version` / `interface="socketcan"` 透传、100 Hz CAN 微插值、固件加速度与负载预配置、`init_effector(AGX_GRIPPER)` 与闭环力控夹爪、重连时等待 6 轴驱动状态帧保留原有使能、无抱闸零掉臂原地锁止（`estop_hold_position: true` + `hold_all()`）、20 Hz 力矩/堵转/受阻原地锁止保护，以及完整一键清错恢复（`clear_joint_error(255) → reset() → 切回 CAN → enable(255) → move_j(q_now)`）。
   - **与主臂遥操无缝协同**：已在 `robot_portal` 内置 `WifiTeleopBridge` 与 CAN 写权让渡（`ArmTeleopCommand`），可在 Web Console 顶栏或操作页一键切换「Web 控制台 ↔ 主臂遥操」；切入遥操时控制台仅暂停双臂 CAN 写入（保留只读三维孪生、3 路相机、底盘、双升降柱与导航），切回或急停时自动停遥操并零掉臂原地锁止。

4. **`robot_portal/backends/ros_nav_adapter.py`（✅ 已在主工控机 ROS 2 Humble 全栈验证）**
   - 已选定并验证 **路线 B — 主工控机开源 ROS 2 全栈**（`deploy/nav/`：`ranger_ros2` `can0` + `rslidar_sdk` + `pointcloud_to_laserscan` + `rf2o_laser_odometry` + Cartographer 2D SLAM + 按需 Nav2 导航）。
   - 已解决关键实车坑：S 曲线 4WIS 零速转向预对齐与停稳缓冲、阿克曼 `W+Q / W+E` 最小半径（`0.85 m`）防跳自旋、反向主动平滑刹车、激光雷达车体外轮廓自滤除、静止里程计死区防数字孪生轮子抖动、遥控退回待机自动重发 `0x421` 切回 CAN 模式，以及内核 `can0` `rx_packets` 停流监测。
   - 保留 **路线 A — Navis 导航系统桥接**（`navis_adapter.py`）作为可选后端（`backend.nav_driver: "navis"`）。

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
