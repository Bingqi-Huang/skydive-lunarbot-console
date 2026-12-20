# Skydive-LunarBot Console

为松灵 Ranger Mini 四轮独立转向底盘、升降柱与 PiperX 双臂组成的移动操作机器人打造的 Web 控制台。人类操作者和 ChatGPT Skydive 都可以只靠浏览器里的相机画面和按钮，完成底盘全向探索、语义建图、双臂微分遥操和地图导航。

A web console for an AgileX Ranger Mini + lift + dual PiperX mobile manipulator, designed so that both human operators and ChatGPT Skydive can explore, map, manipulate and navigate through a browser alone. The Mac side runs with zero ROS; `robot_portal` on the onboard PC implements identical high-rate holonomic & differential kinematics control in both Mock simulation (`MockRobotBackend`) and real ROS/CAN hardware (`RealRobotBackend`).

![自由探索](docs/images/explore.png)

## 设计思路

控制台针对人类直觉操作与 Skydive（Computer Use 看图交互）共同设计，核心原则是连续响应、柔顺运动、零掉臂安全与低延迟：

- **四轮独立转向（4WIS）全向连续底盘控制**：支持按住方向盘或 `WASDQE` 多键组合连续输出 `(vx, vy, wz)`，内置 `0.7× / 1.0× / 1.5×` 三档速度；提供二阶加加速度受限 S 曲线柔顺加减速、`W+Q / W+E / S+Q / S+E` 阿克曼转向最小半径保护、平移/自旋零速转向预对齐与停稳缓冲，以及反向键 `1.55×` 平滑主动刹车。
- **双臂基座系 / 指尖系六自由度微分控制与防掉臂保护**：左右 PiPER-X 机械臂支持双 2D 触控盘 + 分臂键盘接管 + 基座外旋/内旋 `±20°` 与 `90° / 135°` 快捷角 + 桌面俯视预抓与平滑折叠/展开；采用 100 Hz CAN 微插值与五次最小加加速度轨迹，并针对无机械抱闸机械臂实现**软件永不断电掉臂**（急停/看门狗/碰障均原地锁止保持力矩）与控制台一键「清错恢复」。
- **整机三维数字孪生与实时建图导航**：集成 Three.js 整机三维模型（四轮转向、双升降柱与双臂实时联动），机载主工控机基于 ROS 2 Humble 独立运行 Ranger Mini 3.0 底盘、速腾 Helios 16P 激光雷达、Cartographer 2D 实时建图与按需 Nav2 导航，全部机载服务均已配置开机自启。
- **Mock 与真机同构共享**：`MockRobotBackend` 与 `RealRobotBackend` 实现同一套 `RobotBackend` 抽象协议，共用相同的 `SafetyGuard`、`WholeRobotCollisionChecker` 与 `PiperXKinematics` 运动学解算器。

整个系统分为两端。Mac 端零 ROS，只运行 `mac_console` 业务后端、浏览器控制台、语义地图与语音工具总线占位；机器人主工控机（Ubuntu 22.04 + ROS 2 Humble）运行 `robot_portal` 及全套底层驱动与导航服务，通过千兆局域网（有线直连或实验室 Mesh）向 Mac 提供 HTTP 与 WebSocket 服务。

## 系统架构

```mermaid
flowchart LR
    subgraph MAC["Mac（零 ROS）"]
        OP["人类操作者 / ChatGPT Skydive"] --> UI["Web Console<br/>React + TypeScript + Three.js"]
        UI <--> API["mac_console<br/>FastAPI 单端口 + MJPEG 自动重连代理"]
    end
    subgraph LINK["千兆局域网（车载路由器有线 / Mesh）"]
        C1["控制与遥测 WebSocket（20Hz 双向低延迟）"]
        C2["三路 MJPEG 视频 + 按需 Turbo 深度"]
        C3["实时建图 / 地图管理 / 深度查询 REST"]
    end
    subgraph ROBOT["主工控机（Ubuntu 22.04 · ROS 2 Humble · 8 项开机自启服务）"]
        PORTAL["robot_portal<br/>S曲线底盘 · 力矩/自碰原地锁止 · PiperX 微分逆解"]
        PORTAL <--> NAV["ranger_ros2 (can0) · rslidar_sdk · Cartographer / Nav2"]
        PORTAL <--> HW["双 PiPER-X (can_left/can_right) · 双 IDS850PRO 升降柱"]
        PORTAL <--> SENS["3× RealSense D435i 对齐 RGB-D（15fps）"]
    end
    API <--> C1 <--> PORTAL
    API <--> C2 <--> PORTAL
    API <--> C3 <--> PORTAL
```

通信按数据类型拆成三条互不阻塞的通道：控制指令、急停与遥测统一走低延迟 WebSocket；三路相机各自走独立 HTTP MJPEG 流（带 4 秒读超时自动重连与前端防缓存重试，切页或机载服务重启后自动恢复不卡帧）；深度图默认关闭，勾选时才推流并支持像素级米制深度查询；实时占据栅格地图、保存/重置与存档列表走 REST。

## 界面

控制台包含四个页面：

- **自由探索**：上排并列展示前视「场景相机」与「整机三维模型」，下排四栏紧凑展示「左腕相机 | 右腕相机 | 实时地图（支持在线保存/重置） | 八方向周边距离雷达」；右侧提供 `0.7× / 1.0× / 1.5×` 全向连续控制盘（支持 `WASDQE` 多键组合）、紧凑升降柱面板与语义地标标注入口。
- **双臂操作**：展示场景相机、双臂三维模型与左右腕部相机（三路均可独立切换 Turbo 深度图与点选测距）；两侧为对称的双臂控制面板（参考坐标系切换、3 档拖拽速度、2D 触控盘 + Z 轴/姿态控制、基座 `±20°` 外旋/内旋与 `90° / 135°` 快捷角、桌面俯视预抓、夹爪力控开合，以及标题栏常驻「清错恢复」与掉使能一键「清错并恢复使能」）；下方集成双 IDS850PRO 升降柱与双臂快捷预设条（最低 `0 cm` / 桌面 `40 cm` / 高位 `60 cm` / 回零）。
- **地图导航**：支持从主工控机或 Navis 导航主机加载已保存地图、点击地图下发导航目标或从语义地标列表一键前往，并自动切换 Cartographer / Nav2 运行状态。
- **语音交互**：为本地 ASR、大模型与 TTS 预留工具总线，目前可用文本命令测试全部机器人工具调用链路。

![双臂操作](docs/images/manipulation.png)

![地图导航](docs/images/navigation.png)

## 快速开始（Mac 本地 Mock 验证）

不需要连接真机即可在 Mac 上运行完整的 4 页控制台、20 Hz 全向底盘、双臂微分运动学、三维数字孪生与合成 RGB-D 相机。需预先安装 [uv](https://docs.astral.sh/uv/) 与 Node.js 20+。

```bash
uv sync
cd web && npm install && npm run build && cd ..
bash scripts/dev_mock.sh
```

启动后浏览器访问 `http://127.0.0.1:8000` 即可使用（Mock Portal 运行在 `8100`，Mac 控制台运行在 `8000`）。

## 目录结构

```text
shared/protocol/      双端共享的 Pydantic v2 通信协议（遥测、全向/微分指令、语义、路由常量）
robot_portal/         机载边缘网关（Mock 与真机共同入口）
  main.py             FastAPI 服务：控制 WebSocket、MJPEG（禁缓存）、按需深度、地图与急停
  safety.py           看门狗、8 方向雷达凸锥投影限幅、z_floor、双臂防碰与位姿发散重同步
  kinematics/         PiperX 6-DoF MDH 正逆解、CAD 整机自碰撞检测、五次最小加加速度轨迹规划
  backends/
    base.py           统一后端契约 RobotBackend
    mock_backend.py   12m×10m 室内实验室高频仿真后端
    real_backend.py   真机后端：S 曲线 4WIS 底盘、反向主动刹车、双臂力矩/滞后原地锁止保护
    ros_nav_adapter.py ROS 2 (rclpy) 导航/建图/雷达车体自滤除/CAN RX 停流检测与遥控后自动切回 CAN
    piperx_adapter.py 双臂 pyAgxArm/SocketCAN 100Hz 微插值、零掉臂原地锁止与清错恢复
    lift_adapter.py   双 IDS850PRO 独立升降柱 ROS 2 适配（速度态运动检测）
    camera_adapter.py 3 路 RealSense D435i 对齐 RGB-D 与 Turbo 伪彩深度渲染
mac_console/          Mac 端零 ROS 编排后端：WS 指令透传、自动重连 MJPEG 代理、语义地图与语音总线
web/                  四页面控制台（React + TypeScript + Three.js + Vite，构建至 mac_console/web_dist）
configs/              真机配置（lunarbot-mini.real.yaml）与示例模板（robot.example.yaml）
deploy/               主工控机 systemd 服务与脚本（arms_can / nav / cameras / lift / portal）
assets/               CAD 对齐 URDF、MJCF、GLB 与标定文件
scripts/              dev_mock.sh / run_mac_real_console.sh / deploy_portal.sh / install_all_services.sh / preflight_real_robot.py
docs/hardware/        实车部署指南（real-bringup.md）与全套硬件/协议参考手册
tests/                协议、安全、运动学/自碰撞、S 曲线底盘、真机适配、部署工件与端到端测试
```

## 安全机制

机载端安全防护完全独立于 Mac 运行：

- **无抱闸机械臂零掉臂保护**：`arms.estop_hold_position: true` 开启后，无论触发控制台急停、空格键急停、看门狗超时还是服务重启，双臂均立即停轨迹并以当前实测角发 `move_j(q_now)` 原地保持力矩锁止，绝不主动掉电下落（仅物理断电或拍下硬件急停才会物理失能）。
- **腕部-臂座自碰撞 + 实时力矩/受阻原地锁止**：`WholeRobotCollisionChecker` 以 `+1.0 cm` 正裕量严格拦住腕部/夹爪撞击同臂基座与大臂，同时对机身升降塔保留防震动冗余；20 Hz 控制循环同步监测 6 轴电机力矩、驱动器碰撞/堵转/过流标志及运动滞后，顶到障碍物时在触发硬件掉电前原地带电锁止。
- **控制台一键清错恢复**：任何单臂因外力或硬件状态掉入待机/急停时，操作页均直接弹出「清错并恢复使能」并在标题栏常驻「清错恢复」，自动执行清错 → 复位 → 切回 CAN 模式 → 使能 6 轴 → 原地锁住当前位姿。
- **激光雷达车体外轮廓自滤除与近距拦截**：在 `base_link` 系下自动滤除落在车体与机械臂外轮廓（`x ∈ [-0.42, 0.55] m`、`y ∈ [-0.40, 0.40] m`）内的自身回波；车体外真实障碍物近于 `0.10 m` 时仅截断朝向障碍方向的速度投影分量，急停与障碍截停均绕过 S 曲线即刻生效。
- **看门狗与底盘 CAN 自恢复**：控制链路超时（`1200 ms`）自动停稳底盘并原地锁止双臂；底盘 `can0` 按 USB 序列号绑定并禁用 USB 休眠，监测内核 `rx_packets` 停流告警，遥控器退出回到待机时自动重发 `0x421` 切回 CAN 模式。

## 真机部署与开机自启

`lunarbot-mini` 实车已完成全栈部署并验证通过（主工控机开机自动拉起 8 项 systemd 服务，Mac 端只需运行控制台脚本即可全功能接管）。完整网络拓扑、离线依赖安装、开机自启配置、只读预检及排障手册请直接查看：

- **[`lunarbot-mini` 真机部署与运维指南](docs/hardware/real-bringup.md)**
- **[硬件与外部接口参考索引](docs/hardware/README.md)**

日常上电使用流程：

```bash
# 1. 给机器人上电，等待约 20–30 秒主工控机 8 项服务自动就绪
# 2. （可选）在 Mac 执行只读预检，确认 5/5 PASS
uv run python scripts/preflight_real_robot.py --portal-url http://192.168.1.148:8100

# 3. 启动 Mac 端控制台并打开 http://127.0.0.1:8000
bash scripts/run_mac_real_console.sh
```

## 测试

```bash
uv run pytest -v
cd web && npm run build
```

自动化测试覆盖通信协议、看门狗与雷达凸锥限幅、S 曲线与 4WIS 预对齐底盘、双臂防碰与零掉臂保护、PiPER-X 微分/有界逆解、ROS 占据栅格/雷达车体自滤除/深度转换、双 IDS850PRO 升降柱适配、部署工件校验以及 FastAPI 端到端接口。

## 参考

控制台的交互与架构参考了 Skydive 机器人社区项目：[Awesome-skydive-robotics](https://github.com/LambdaHumanoid/Awesome-skydive-robotics)、[RoboTenon](https://github.com/Intelligent-Interaction/RoboTenon)、[Show-Harness](https://github.com/showlab/Show-Harness) 与 [PyRUA-Skydive](https://github.com/DAGroup-PKU/PyRUA-Lean/tree/Skydive)。
