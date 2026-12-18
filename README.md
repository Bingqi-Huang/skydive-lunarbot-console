# Skydive-LunarBot Console

为松灵 Ranger Mini 四轮独立转向底盘、升降柱与 PiperX 双臂组成的移动操作机器人打造的 Web 控制台。人类操作者和 ChatGPT Skydive 都可以只靠浏览器里的相机画面和按钮，完成底盘探索、语义建图、双臂抓取和地图导航。

A web console for an AgileX Ranger Mini + lift + dual PiperX mobile manipulator, designed so that both human operators and ChatGPT Skydive can explore, map, manipulate and navigate through a browser alone. The Mac side runs with zero ROS; a lightweight FastAPI portal on the robot bridges hardware and ROS over plain HTTP and WebSocket.

![自由探索](docs/images/explore.png)

## 设计思路

Skydive 通过“看屏幕、点按钮”来操作电脑，因此控制台的首要目标是让画面一眼可读、按钮语义直观、每一步动作结果确定。机械臂采用笛卡尔末端增量控制（Delta XYZ 加偏航与俯仰），步长分为 50、20、5 毫米三档，可在机身坐标系与夹爪坐标系之间切换；每次动作执行期间界面显示“执行中”，完成后回到“就绪”并回显本步实测位移，避免 Skydive 在机械臂尚未停稳时连续点击。按键按动作类型着色：平面移动为暖灰，竖直方向（机械臂上下、升降柱）为浅黄，旋转为浅橙，降低误操作的可能。

整个系统分为两端。Mac 端不安装 ROS，只运行业务后端、浏览器控制台、语义地图和未来的本地语音与大模型；机器人机载 Ubuntu 上运行一个轻量的 `robot_portal`，对内衔接松灵官方导航栈与 PiperX、升降驱动，对外通过千兆网线提供 HTTP 与 WebSocket 接口。底层硬件驱动、SLAM 定位导航、机械臂逆解和硬安全防线全部留在机器人上，保证实时性不受网络抖动影响。

## 系统架构

```mermaid
flowchart LR
    subgraph MAC["Mac（零 ROS）"]
        OP["人类操作者 / ChatGPT Skydive"] --> UI["Web Console<br/>React + TypeScript"]
        UI <--> API["mac_console<br/>FastAPI 单端口"]
    end
    subgraph LINK["千兆网线直连"]
        C1["控制与遥测 WebSocket"]
        C2["三路 MJPEG 视频 + 按需深度"]
        C3["地图 / 深度查询 REST"]
    end
    subgraph ROBOT["机载 Ubuntu"]
        PORTAL["robot_portal<br/>看门狗 · 雷达避碰 · PiperX 逆解"]
        PORTAL <--> NAV["松灵官方导航（ROS）"]
        PORTAL <--> HW["Ranger Mini · 升降 · PiperX 双臂"]
        PORTAL <--> SENS["三路 RGB-D 相机 · 激光雷达"]
    end
    API <--> C1 <--> PORTAL
    API <--> C2 <--> PORTAL
    API <--> C3 <--> PORTAL
```

通信按数据类型拆成三条互不阻塞的通道。控制指令与高频遥测（底盘位姿、八方向雷达距离、双臂与升降状态、导航进度）走独立的低延迟 WebSocket；三路相机各自走独立的 HTTP MJPEG 流，机载端只保留最新一帧，不会积压延迟；深度图默认不推送，前端开启时才拉取，并提供按像素查询米制深度的接口；栅格地图与地图存档走普通 REST。常态带宽约 15 到 35 Mbps，远低于千兆网线上限，卡顿的根源（队头阻塞与 JSON 编码大图）在协议层面就被规避了。

## 界面

控制台包含四个页面。“自由探索”页展示场景相机、实时地图与八方向障碍距离，支持 WASDQE 键盘或按钮驱动四轮独立转向底盘（单步或连续两种模式），并可将前方物体、当前位置或画面中点选的物体写入语义地图，点选时会结合深度与当前 SLAM 位姿把像素反投影到地图坐标。“双臂操作”页展示中央场景相机与左右腕部相机（均可切换深度），左右两侧为对称的机械臂面板，底部为升降柱控制。“地图导航”页在平面地图上直接点击即可下发导航目标，也可以从语义地标列表一键前往，并支持地图与语义地标的打包存档。“语音交互”页为本地语音识别、大模型与语音合成预留，目前可用文字模拟指令验证工具调用链路。顶部栏常驻动作状态与急停按钮，空格键可随时触发急停。

![双臂操作](docs/images/manipulation.png)

![地图导航](docs/images/navigation.png)

## 快速开始

在没有接入真机之前，可以在 Mac 上用内置的 Mock 后端跑通全部功能。Mock 后端模拟了一个 12 米乘 10 米的室内实验室，包括实时射线雷达、A* 路径规划、三路合成 RGB 与深度画面、双臂与升降运动。需要预先安装 [uv](https://docs.astral.sh/uv/) 与 Node.js 20 以上版本。

```bash
uv sync
cd web && npm install && npm run build && cd ..
bash scripts/dev_mock.sh
```

启动后浏览器打开 http://127.0.0.1:8000 即可使用。机载 Mock 网关运行在 8100 端口，Mac 控制台运行在 8000 端口，两者通过 WebSocket 心跳自动连接。前端开发时可在 `web/` 目录运行 `npm run dev`，Vite 会把接口代理到 8000 端口。

## 目录结构

```text
shared/protocol/      双端共享的 Pydantic v2 通信协议（遥测、指令、语义、路由常量）
robot_portal/         机载边缘网关
  main.py             FastAPI 服务：控制 WebSocket、MJPEG、深度查询、地图、急停
  safety.py           看门狗、雷达避碰、z_floor、双臂间距、位姿发散检测
  kinematics/         PiperX 阻尼最小二乘逆解与有界姿态松弛
  backends/           硬件抽象：mock_backend 及真机适配占位
mac_console/          Mac 端编排后端：动作状态锁、语义地图、视频代理、语音工具总线
web/                  四页面控制台（React + TypeScript + Vite，构建产物输出到 mac_console/web_dist）
configs/              网络、限速、安全包络与机械臂参数模板
assets/               整机 URDF 与相机标定文件存放位置
scripts/              dev_mock.sh 一键启动，deploy_portal.sh 同步到机载端
tests/                协议、安全、逆解、语义投影与端到端接口测试
```

## 安全机制

机载端的 `SafetyGuard` 独立于 Mac 端运行。超过 350 毫秒未收到心跳时自动停止底盘并取消导航；某个方向障碍物近于 0.45 米时，只拦截朝向该方向的速度分量，仍允许后退或侧移脱困；机械臂目标位置受桌面高度下限 `z_floor` 和工作空间包络约束，左右夹爪间距小于 8 厘米时拒绝继续靠近；执行后若实测位姿与指令偏差过大则重新同步设定点，防止固件静默丢指令后突然甩臂。PiperX 逆解借鉴了 [Show-Harness](https://github.com/showlab/Show-Harness) 在松灵机械臂上的实测经验：先尝试严格六自由度求解，腕部俯仰饱和时在设定角度内放松姿态，并通过关节流下发以避免笛卡尔点位指令的顿挫。

## 接入真机

当前仓库处于第一阶段，Mock 闭环已完整跑通。接入真机需要三步：将整机 URDF 与 PiperX 的 MDH 参数放入 `assets/urdf/`，替换 `robot_portal/kinematics/piperx_ik.py` 中的占位参数；将相机内外参放入 `assets/calibration/`；在机载 Ubuntu 上确认 ROS 版本与话题后，补全 `robot_portal/backends/ros_nav_adapter.py`（底盘、SLAM、导航、雷达、相机）与 `piperx_adapter.py`（双臂与升降）。Mac 端前后端与通信协议无需改动。部署时将 `configs/robot.example.yaml` 复制为 `configs/robot.yaml` 并填入机载端静态 IP，再用 `ROBOT_SSH=user@192.168.10.2 bash scripts/deploy_portal.sh` 同步代码。

## 测试

```bash
uv run pytest -v
cd web && npm run build
```

测试覆盖通信协议序列化、看门狗与雷达拦截、机械臂限位与双臂防撞、逆解收敛、语义标注坐标投影与地图存档，以及 Mock 模式下从底盘、双臂、升降、语义标注、导航到急停的端到端接口流程。

## 参考

控制台的交互设计参考了近期 Skydive 机器人社区的多个项目，包括 [Awesome-skydive-robotics](https://github.com/LambdaHumanoid/Awesome-skydive-robotics) 收录的真机案例、[RoboTenon](https://github.com/Intelligent-Interaction/RoboTenon) 的整机按压式控制台、[Show-Harness](https://github.com/showlab/Show-Harness) 的 GUMI 离散动作界面，以及 [PyRUA-Skydive](https://github.com/DAGroup-PKU/PyRUA-Lean/tree/Skydive) 基于深度的点击三维反投影思路。
