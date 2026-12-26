# `lunarbot-mini` 真机部署、开机自启与运维指南

本文档记录 `Skydive-LunarBot` 在实车 `lunarbot-mini` 上实测验证通过的完整网络拓扑、主工控机全栈 ROS 2 服务、离线部署、已调优安全参数与排障流程。

---

## 1. 硬件与网络拓扑（实测验证）

| 设备 / 子系统 | 地址 / 硬件标识 | 关键参数与职责 |
| --- | --- | --- |
| 实验室主路由（`192.168.1.1`） | 小米 BE6500，SSID `LunarBot` | 实验室局域网主网关与 DHCP 服务 |
| 车载路由器（`192.168.1.129`） | 小米 BE6500（Mesh 子节点） | 机载交换机与无线回程；离开实验室断 Mesh 后仍支持有线局域网直连 |
| 主工控机（`192.168.1.148`） | Ubuntu 22.04.5 LTS x86_64，静态 IP `192.168.1.148/24`，用户 `agilex`（SSH Key-only） | 承载底盘、激光雷达、Cartographer/Nav2、双臂、双升降柱、3 路相机与 `robot_portal`（`:8100`）；ROS 2 Humble，`ROS_DOMAIN_ID=222`，`ROS_LOCALHOST_ONLY=1`，FastDDS 纯 UDP 配置 `/etc/ros/fastdds_udp_only.xml` |
| Ranger Mini 3.0 底盘 | `can0`（`500 kbps`），USB-CAN 序列号 `002300245631511920313857` | **必须插在主板 Intel USB 控制器（`3-4:1.0` / Bus 3）**，严禁插在 ASMedia ASM3042（Bus 5，存在 `-EPROTO` 停流故障）；已配置 `99-lunarbot-can-usb.rules` 禁休眠 |
| 速腾 Helios 16P 激光雷达（`192.168.1.200`） | 目标 IP 指向 Navis 导航主机（`192.168.1.102`），UDP `6699 / 7788` | 由 Navis 导航主机接收点云并用于建图与导航；切回主工控机开源栈时改指 `192.168.1.148` |
| Navis 导航主机（`192.168.1.102`） | 当前主线底盘/建图/导航后端（`backend.nav_driver: "navis"`） | 接管 Ranger Mini 3.0 底盘 USB-CAN 与速腾激光雷达；主工控机 `robot_portal` 通过 `NavisAdapter`（HTTP `/apiUrl` + WS `:9090`）桥接控制与遥测 |
| 双 PiPER-X 机械臂 | `can_left`（`3-3.2:1.0`）、`can_right`（`3-3.1.4:1.0`） | SocketCAN `1000 kbps`，`pyAgxArm 1.0.0` + 100 Hz 微插值；折叠位 `[0.0, 0.0, 0.0, 0.64, 0.0, 0.0]`；夹爪默认力阈值 `1.2 N` |
| 双 IDS850PRO 升降柱 | `/lift/left/ids850pro`（`FTF08GYB`）、`/lift/right/ids850pro`（`FTF053RV`） | 行程 `0.00–0.69 m`，预设：`travel=0.00 m`、**`table=0.40 m`**、`high=0.60 m` |
| 3 路 RealSense D435i 相机 | `scene`（`263422073395`）、`left_wrist`（`261722071977`）、`right_wrist`（`263422076564`） | 全部 `15 fps` 稳定串行拉起（`scene 1280×720`，双腕 `848×480`），全 3 路开启对齐深度 `aligned_depth_to_color` |
| Mac 操控端 | 浏览器 `http://127.0.0.1:8000` | 运行零 ROS 的 `mac_console`，通过千兆网线直连车载路由器（建议给有线网卡配独立静态 IP `192.168.1.99/24` 且留空默认网关，离网不失联且不影响 Wi-Fi 上网） |

核心真机配置文件位于 [configs/lunarbot-mini.real.yaml](../../configs/lunarbot-mini.real.yaml)。

---

## 2. 机载 8+1 项开机自启服务

`scripts/install_all_services.sh` 会统一在主工控机（`192.168.1.148`）安装以下 systemd 服务、udev 防休眠规则、`loginctl enable-linger agilex`（防止退出 SSH 后 `RemoveIPC` 清理 ROS 共享资源）与 `/etc/sudoers.d/lunarbot-nav-ctl` 免密导航控制权限：

| 服务名 | 开机自启 | 职责 |
| --- | --- | --- |
| `lunarbot-arms-can.service` | `enabled` | 停互斥 Wi-Fi 遥操服务并拉起 `can_left` / `can_right`（`1000 kbps`） |
| `lunarbot-base-can.service` | `enabled` | 按 USB 序列号绑定底盘 `can0`（`500 kbps`），防接口漂移 |
| `lunarbot-base-lidar.service` | `enabled` | 启动 `ranger_base_node`、`rslidar_sdk`、`pointcloud_to_laserscan` 与 `rf2o_laser_odometry` |
| `lunarbot-slam.service` | `enabled` | 启动 Cartographer 2D 实时建图（支持控制台在线保存 / 重置） |
| `lunarbot-nav2.service` | `disabled`（按需） | 控制台选择已保存地图并切入导航模式时自动拉起，与 SLAM 互斥 |
| `lunarbot-cameras.service` | `enabled` | 串行拉起 3 路 RealSense D435i 对齐深度节点 |
| `lunarbot-lift.service` | `enabled` | 启动左右独立 IDS850PRO ROS 2 驱动 |
| `lunarbot-lift-rezero.service` | `enabled` | 开机 Scheme B 自动回零守护 |
| `lunarbot-portal.service` | `enabled` | 启动真机 `robot_portal`（`:8100`），提供 WS/HTTP/MJPEG 接口 |

---

## 3. 代码同步与离线部署

主工控机（`192.168.1.148`）无需直连外网，日常迭代只需在 Mac 上同步代码并重启门户：

```bash
# 日常代码/配置同步至主工控机（192.168.1.148）
ROBOT_SSH=agilex@192.168.1.148 bash scripts/deploy_portal.sh
ssh agilex@192.168.1.148 'sudo systemctl restart lunarbot-portal.service'
```

首次装机或依赖升级时准备离线 `.venv-portal` 与全套 systemd 服务：

```bash
# 1. 在联网 Mac 下载离线 wheel（不含 mujoco）
bash scripts/prepare_onboard_wheels.sh --download-only

# 2. 同步至主工控机并离线装入 .venv-portal
bash scripts/prepare_onboard_wheels.sh --sync --skip-download

# 3. 安装全部机载 systemd 服务（默认 --no-start，确认安全后再启动或重启生效）
ROBOT_SSH=agilex@192.168.1.148 bash scripts/install_all_services.sh --no-start
```

---

## 4. 日常开机与只读预检

机器人整机上电后等待约 20–30 秒，主工控机（`192.168.1.148`）上的 8 项开机自启服务会自动全部就绪，无需登录主工控机做任何手动操作。

在 Mac 上执行只读预检与启动控制台：

```bash
# 1. 严格只读 5 项预检（不发任何运动指令）
uv run python scripts/preflight_real_robot.py --portal-url http://192.168.1.148:8100

# 2. 启动 Mac 端控制台（浏览器访问 http://127.0.0.1:8000）
bash scripts/run_mac_real_console.sh
```

5 项预检涵括：门户健康、`ros` 导航与底盘在线、3 路 RealSense 图像与深度有效、双升降柱在线且已回零、双 PiPER-X 关节合理且无自碰撞。

---

## 5. 实车已调优控制与安全参数速查

以下参数已在 `lunarbot-mini` 实车跑通并固化在 [configs/lunarbot-mini.real.yaml](../../configs/lunarbot-mini.real.yaml)：

### 5.1 全向底盘（4WIS S 曲线与主动刹车）

- **三档速度**：`0.7×`（`0.35 / 0.245 / 0.56`）、`1.0×`（`0.50 / 0.35 / 0.80`）、`1.5×`（`0.75 / 0.525 / 1.20`）
- **二阶 S 曲线与反向主动刹车**：
  - 直行：加速 `0.40 m/s²`（jerk `1.15`）、松手减速 `0.65 m/s²`（jerk `2.20`）
  - 平移：加速 `0.30 m/s²`（jerk `0.90`）、松手减速 `0.48 m/s²`（jerk `1.70`）
  - 原地旋转：加速 `0.50 rad/s²`（jerk `1.45`）、松手减速 `0.85 rad/s²`（jerk `2.80`）
  - 反向键主动平滑刹车倍率 `reverse_brake_multiplier: 1.55`（运动中按反向键比松手刹得更利落且零过冲）
- **四轮转向协调**：
  - 进入平移 / 原地旋转前先发底层 CAN 编码为 `0 mm/s` 的微指令预对齐转向轮（旋转 `0.35 s`、平移 `0.45 s`），停稳后保持当前轮角 `0.25 s` 再回正
  - `W+Q / W+E / S+Q / S+E` 强制按阿克曼转向执行，实时约束转弯半径 `≥ 0.85 m`（高于 `ranger_base` 内部 `0.8103 m` 阈值，不会误跳原地自旋）
- **遥控器协同**：遥控器切回待机（`control_mode=0`）且零故障时，`RosNavAdapter` 自动重发 `0x421 [0x01]` 切回 CAN 模式；同步监测 `can0` 内核 `rx_packets` 停流异常

### 5.2 激光雷达车体外轮廓自滤除

- `lidar_offset_xy_m: [0.31, 0.0]`，过滤 `base_link` 系车体外轮廓 `x ∈ [-0.42, 0.55] m`、`y ∈ [-0.40, 0.40] m` 内的自身车身与机械臂回波，彻底消除机械臂处于低位或桌面位时的雷达误报
- 车体外部障碍硬拦截距离 `lidar_stop_distance_m: 0.10`，告警距离 `0.50 m`

### 5.3 双 PiPER-X 机械臂零掉臂与一键恢复

- **软件永不断电掉臂**：`estop_hold_position: true` 开启后，控制台急停、空格键急停、看门狗超时与服务重启均只停轨迹并原地保持力矩（`move_j(q_now)`），绝不调用导致自由坠落的 `electronic_emergency_stop()` / `disable()`（注：PiPER-X 无机械抱闸，仅物理断电或拍下硬件急停时才会物理失能）
- **自碰撞保护**：臂座胶囊体覆盖真实 J1/J2 塔座（`z ∈ [0.020, 0.085]`、`r = 0.042 m`），同臂自碰撞正裕量 `self_collision_margin_m: +0.010`（拦截腕部撞击臂座且不影响折叠态）；机身升降塔保持宽松防震动误报（`body_collision_margin_m: -0.025`）
- **实时力矩与受阻原地锁止**：`max_joint_torque_nm: [10, 14, 10, 5, 4, 3]`、`torque_trip_duration_s: 0.15`、`stall_tracking_error_rad: 0.22`，顶到物体时原地锁止并保持力矩
- **控制台一键恢复**：操作页左右臂标题栏常驻「清错恢复」，掉使能时自动显示「清错并恢复使能」红条，自动执行 `clear_joint_error(255) → reset() → 切回 CAN → enable(255) → 原地锁住当前位姿`；基座外旋/内旋步进为 `±20°`

---

## 6. 常见排障与切换主从遥操

- **任一机械臂掉使能 / 硬件状态异常**：先手动扶稳至安全折叠位，在控制台操作页直接点「清错恢复」或「清错并恢复使能」即可，无需 SSH。
- **双升降柱提示未回零**：物理断电或硬件急停后升降柱会重置回零标志，在控制台点一下「回零」即可恢复。
- **相机画面偶发抖动**：本机 `mac_console` 代理已内置 4 秒超时自动重连且前端自带防缓存重试；若更新过前端静态资源，在浏览器按 `Cmd+R` 刷新即可。
- **切回双臂 Wi-Fi 主从遥操**：须先在主工控机（`192.168.1.148`）停止 `lunarbot-portal.service` 避免 CAN 总线争抢。启用主臂遥操电脑前需先将其连入 `LunarBot` Wi-Fi 获取 `192.168.1.x` 新 IP，并同步更新主工控机（`192.168.1.148`）上的 `~/piper_wifi_bridge/piper_arm_trial.py` 第 116 行 `leader_address` 与主臂遥操电脑上的 `~/Desktop/piper-leader-start.sh` 目标地址（`192.168.1.148`）。
