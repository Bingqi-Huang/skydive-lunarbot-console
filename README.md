# Skydive-LunarBot Console

为松灵 Ranger Mini 四轮独立转向底盘、升降柱与 PiperX 双臂组成的移动操作机器人打造的 Web 控制台。人类操作者和 ChatGPT Skydive 都可以只靠浏览器里的相机画面和按钮，完成底盘全向探索、语义建图、双臂微分遥操和地图导航。

A web console for an AgileX Ranger Mini + lift + dual PiperX mobile manipulator, designed so that both human operators and ChatGPT Skydive can explore, map, manipulate and navigate through a browser alone. The Mac side runs with zero ROS; `robot_portal` on the onboard PC implements identical high-rate holonomic & differential kinematics control in both Mock simulation (`MockRobotBackend`) and real ROS/CAN hardware (`RealRobotBackend`).

![自由探索](docs/images/explore.png)

## 设计思路

控制台针对人类直觉操作与 Skydive（Computer Use 看图交互）共同设计，核心原则是连续响应、低延迟与零歧义：

- **纯连续四轮全向底盘控制（4WIS）**：去掉离散单步，只保留按住持续发送、松手即停的连续速度矢量控制；支持长按单个按钮或多键组合（如 `W+A+Q`）合成 `(vx, vy, wz)` 三自由度全向运动，机载端按 Ranger Mini 3.0 真实轮位实时解算四轮独立转向角与滚动角（`wheel_steering_rad` / `wheel_spin_rad`）同步驱动 3D 模型。
- **双臂基座系六自由度微分运动学 + 整机自碰撞拦截**：左右臂均基于各自机械臂 `Base` 坐标系进行连续微分速度控制（末端线速度 `X/Y/Z` 与角速度 `Roll/Pitch/Yaw`），按住按钮或启用分臂键盘接管即可按 20 Hz 持续求解 `step_differential_ik`；机载 `robot_portal` 权威执行 **IK 收敛性校验**（未收敛、超差或限位/奇异卡死一律拒绝并保持上一帧安全关节角）与 **基于 MuJoCo CPU 碰撞引擎的整机 3D 自碰撞检测**（拦截双臂互撞及与底盘、外壳、升降柱、激光雷达、胸口立柱/相机和地面的碰撞）。
- **真实 3D 数字孪生与无 GPU 跨平台仿真**：前端内置基于 Three.js + 真实 CAD `lunarbot.glb` 的交互式三维数字孪生（Mock 与真机模式均可拖拽旋转查看四轮转向、双臂与夹爪运动并高亮自碰撞部件）；`MockRobotBackend` 使用 MuJoCo 渲染 12m×10m 实验室中的三路真实 3D 相机 RGB 与米制深度（支持 macOS 原生 CGL 与 Linux 无 GPU 软件渲染 `llvmpipe`/OSMesa 及纯 CPU 投影兜底，**零独立 GPU 依赖**）。

整个系统分为两端。Mac 端零 ROS，只运行 `mac_console` 业务后端、浏览器控制台、语义地图与语音工具总线占位；机器人机载 Ubuntu 运行轻量 `robot_portal`，通过千兆网线向 Mac 提供 HTTP 与 WebSocket 服务，并将硬件驱动、SLAM/导航、激光避碰和逆解计算全部留在机载端。

## 系统架构

```mermaid
flowchart LR
    subgraph MAC["Mac（零 ROS）"]
        OP["人类操作者 / ChatGPT Skydive"] --> UI["Web Console<br/>React + TypeScript"]
        UI <--> API["mac_console<br/>FastAPI 单端口"]
    end
    subgraph LINK["千兆网线直连"]
        C1["控制与遥测 WebSocket（20Hz 高频流）"]
        C2["三路 MJPEG 视频 + 按需深度"]
        C3["地图 / 深度查询 REST"]
    end
    subgraph ROBOT["机载 Ubuntu（Mock / Real 共用同套安全与运动学）"]
        PORTAL["robot_portal<br/>看门狗 · 雷达避碰 · PiperX 微分运动学"]
        PORTAL <--> NAV["松灵官方导航（ROS 2 / ROS 1）"]
        PORTAL <--> HW["Ranger Mini · 升降 · PiperX 双臂（CAN / ROS）"]
        PORTAL <--> SENS["三路 RGB-D 相机 · LaserScan / PointCloud2"]
    end
    API <--> C1 <--> PORTAL
    API <--> C2 <--> PORTAL
    API <--> C3 <--> PORTAL
```

通信按数据类型拆成三条互不阻塞的通道。控制指令与遥测走独立的低延迟 WebSocket（20 Hz 连续矢量流直接透传，不污染动作历史）；三路相机各自走独立的 HTTP MJPEG 流，机载端只保留最新帧不积压延迟；深度图默认关闭，前端勾选时才推流并支持像素级米制深度查询；栅格地图与存档走普通 REST。

## 界面

控制台包含四个页面。

- **自由探索**：展示前视场景相机、实时地图与八方向障碍距离雷达；支持点击/按住方向盘或 `WASDQE` 键盘组合连续控制四轮全向移动；提供单一统一的语义地图标注入口，支持按前方方向、当前位姿或点击相机画面像素（自动结合深度与 SLAM 位姿反投影到地图坐标）写入语义地标。
- **双臂操作**：展示中央场景相机与左右腕部相机（三路均可独立切换深度视图），左右两侧为对称的双臂基座系微分控制面板（六自由度持续按住按键 + 分臂 `键盘` 接管开关 + 3 档速度 + 实时 TCP 位姿/速度回显），下方并排布置夹爪控制、常用预设与升降柱控制条。
- **地图导航**：在平面地图上直接点击即可下发导航目标，或从语义地标列表一键前往，并支持地图与语义地标的打包保存与加载。
- **语音交互**：为本地 ASR、大模型与 TTS 预留工具总线，目前可用文本命令测试全部机器人工具调用链路。

![双臂操作](docs/images/manipulation.png)

![地图导航](docs/images/navigation.png)

## 快速开始（Mac 本地 Mock 验证）

不需要连接真机即可在 Mac 上运行完整的 4 页控制台、20 Hz 全向底盘、双臂微分运动学、射线雷达与合成 RGB-D 相机。需预先安装 [uv](https://docs.astral.sh/uv/) 与 Node.js 20+。

```bash
uv sync
cd web && npm install && npm run build && cd ..
bash scripts/dev_mock.sh
```

启动后浏览器访问 `http://127.0.0.1:8000` 即可使用（机载 Mock Portal 运行在 `8100`，Mac 控制台运行在 `8000`）。

## 目录结构

```text
shared/protocol/      双端共享的 Pydantic v2 通信协议（遥测、全向/微分指令、语义、路由常量）
robot_portal/         机载边缘网关（Mock 与真机共同入口）
  main.py             FastAPI 服务：控制 WebSocket、MJPEG、按需深度、地图与急停（支持 mock / real）
  safety.py           看门狗、8 方向雷达速度投影限幅、z_floor、双臂防碰与位姿发散重同步
  kinematics/         PiperX 6-DoF MDH 严格正逆解、4WIS 四轮运动学与基于 MuJoCo CPU 的整机 3D 自碰撞检测
  backends/
    base.py           统一后端契约 RobotBackend
    mujoco_env.py     macOS (CGL) / Linux (CPU Mesa llvmpipe / OSMesa / EGL) 无 GPU 渲染环境配置
    mujoco_sim.py     线程安全的 MuJoCo 3D 实验室相机渲染器（含零 OpenGL 纯 CPU 投影兜底）
    mock_backend.py   12m×10m 室内实验室 3D MuJoCo 仿真后端（真实四轮转向 + 整机自碰撞/IK 拒绝）
    real_backend.py   真机后端：与 Mock 完全同构的安全检查、整机自碰撞拦截与双臂微分闭环
    ros_nav_adapter.py ROS 2 (rclpy) / ROS 1 (rospy) 适配（TF、Odom、Map、Scan/PointCloud2、RGB-D、Nav）
    piperx_adapter.py 双臂 SocketCAN (pyAgxArm / piper_sdk / piper_ros) 与升降柱适配
mac_console/          Mac 端零 ROS 编排后端：动作状态锁、快速指令透传、语义地图、视频代理与语音总线
web/                  四页面控制台（React + TypeScript + Vite，构建至 mac_console/web_dist）
configs/              网络、ROS 话题、CAN 口、安全限位与运动学配置模板
assets/               整机 URDF 与相机标定文件存放目录
scripts/              dev_mock.sh / run_real_portal.sh / deploy_portal.sh
tests/                协议、安全、微分/有界逆解、真机转换与后端适配、语义投影、端到端接口测试
```

## 安全机制

机载端的 `SafetyGuard` 在 Mock 与真机模式下均独立于 Mac 运行：
- 超过 `350 ms` 未收到控制指令或心跳，看门狗自动零速停稳底盘、清除双臂速度并取消导航。
- 当任一激光方向距离近于 `0.45 m` 时，仅滤除朝向障碍物方向的速度投影分量，保留侧移、后退与旋转脱困能力。
- 机械臂末端严格受桌面底限 `z_floor_m` 与工作空间约束，左右夹爪间距小于 `8 cm` 时禁止继续靠近；实时位姿与设定点偏差超限时自动重同步，防止硬件静默丢帧后突然甩臂。

## 切换与部署真机

`RealRobotBackend`、`RosNavAdapter` 与 `PiperXHardwareAdapter` 已完整实现，接入物理机器人只需完成配置核对：

1. **填写配置文件**：在机器人或 Mac 上复制 `configs/robot.example.yaml` 为 `configs/robot.yaml`（git 已忽略），确认以下关键项：
   - `backend.mode: "real"` 与 `backend.ros_distro`（如 `humble` / `noetic`）
   - `network.portal_host`（机载 Ubuntu 静态网口 IP，如 `192.168.10.2`）
   - `ros.*` 各传感器、地图、`/cmd_vel` 与导航目标话题名称（支持 2D `LaserScan` 与 3D `PointCloud2` 高度切片过滤）
   - `arms.driver`（`pyagxarm` / `piper_sdk` / `piper_ros`）、左右臂 SocketCAN 接口 `can_left` / `can_right`，以及三路 RGB-D 相机话题
2. **标定与运动学参数**：将真实 PiperX URDF/MDH 参数写入 `arms.mdh`（或放至 `assets/urdf/`），并用实测桌面高度校准左右臂 `z_floor_m`。
3. **同步并启动**：
   ```bash
   ROBOT_SSH=user@192.168.10.2 bash scripts/deploy_portal.sh
   ssh user@192.168.10.2 'cd ~/skydive_lunarbot_portal && bash scripts/run_real_portal.sh'
   ```
   随后在 Mac 上启动 `uv run python -m mac_console.main`，打开 `http://127.0.0.1:8000` 即可与真机联调（零 ROS 安装）。

## 测试

```bash
uv run pytest -v
cd web && npm run build
```

23 项自动化测试覆盖通信协议、看门狗与雷达分量限幅、4WIS 四轮转向与轮速积分、PiperX 严格 IK 拒绝与微分奇异/限位保护、基于 MuJoCo CPU 的整机 3D 自碰撞拦截（Mock 与真机后端同测）、MuJoCo 3D RGB/深度与 `lunarbot.glb` 静态服务（含纯 CPU Mesa 与零 OpenGL 兜底模式）、ROS 传感器转换、语义反投影以及 FastAPI 端到端接口。

## 参考

控制台的交互与架构参考了 Skydive 机器人社区项目：[Awesome-skydive-robotics](https://github.com/LambdaHumanoid/Awesome-skydive-robotics)、[RoboTenon](https://github.com/Intelligent-Interaction/RoboTenon)、[Show-Harness](https://github.com/showlab/Show-Harness) 与 [PyRUA-Skydive](https://github.com/DAGroup-PKU/PyRUA-Lean/tree/Skydive)。
