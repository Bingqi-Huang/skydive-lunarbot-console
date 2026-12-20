# Cobot Magic 2.0 整机运维、CAN 脚本与遥操参考

> 来源：语雀《cobot_magic-2.0 用户手册-基础版本》、《Cobot_Magic-2.0 用户手册》、《cobot_magic-2.0 导航用户手册》、《CAN相关脚本和指令说明》、《主从遥操原理与人在环动态接管思路》及本地 [月球车使用资料](../../../技术资料/月球车技术资料/月球车使用资料)。
> **注意**：升降柱独立控制不在本文档范围内（后续单独提供代码）。

---

## 1. 上电与物理接线红线

1. **先复位再上电**：每次通电前将机械臂置于零位附近（J1 上下刻度对齐、J2/J3 自然垂下、夹爪/示教器闭合）。不在正确位置上电可能导致零点偏移。
2. **上电顺序**：户外电源总开关 → AC 开关（工控机 + 机械臂上电，等待底座 4 处指示灯**绿灯闪烁**）→ 底盘电源开关（屏幕与路由器由底盘供电）。
3. **禁止换插口**：工控机上**左臂 / 右臂 / 底盘 USB 转 CAN 口**以及**雷达网口**均做了固定绑定，换插口会导致 CAN 映射或网络异常。
4. **USB-CAN 接线方向**：航空线 **黄 = `CAN_H`**，**蓝 = `CAN_L`**（剥皮 5–10 mm 压紧）；USB 转 CAN 由电脑 USB 供电，拔插后必须重新激活。
5. **硬盘温控**：用 `sensors` 查看 NVMe `Composite` 温度，需 **`≤ 70℃`**，过高会导致掉帧、卡顿或死机。

---

## 2. CAN 端口查找、激活与抓包

| 设备 | 波特率 | 备注 |
| --- | --- | --- |
| PiPER-X 左/右臂 | **`1000000`**（1 Mbps） | 常用映射名 `can_left` / `can_right`（遥操时也见 `can_master` / `can_slave`） |
| Ranger Mini 3.0 底盘 | **`500000`**（500 kbps） | 通常为 `can0` |

常用脚本与命令（在 `~/piper_ros` 或对应驱动 `scripts/` 下）：

```bash
# 1. 查找所有 USB-CAN 模块及对应 USB 物理地址（序号按插入先后）
bash find_all_can_port.sh

# 2. 按 USB 地址重命名并设置波特率激活
sudo gedit can_config.sh   # 核对 CAN 数量、USB 地址、映射名、波特率
bash can_config.sh

# 3. 手动临时激活单路 CAN（底盘 500k / 机械臂 1000k）
sudo modprobe gs_usb
sudo ip link set can0 up type can bitrate 500000
sudo ip link set can_left up type can bitrate 1000000

# 4. 抓包确认在线
candump can_left
candump can_left | grep 2A1   # 抓机械臂状态帧
```

---

## 3. 本车 WiFi 主从双臂遥操流程（与本控制台互斥！）

> **关键约束**：启动 `skydive-lunarbot-console` 的真机模式（或运行回放/策略推理）前，**必须先双端关闭 WiFi 遥操服务（或拔掉主臂电源）**，防止主臂与控制台同时往从臂发控制帧造成剧烈震荡。

### 3.1 参数与服务信息（`lunarbot-mini` 已于 2026-12-19 核对更新）
- 主工控机（从端 `lunarbot-mini-pc`）：**`192.168.1.148`**（DHCP + 主路由 MAC `bc:fc:e7:dd:62:b5` 绑定，原 `192.168.1.30` / 文档旧 `192.168.1.102`）
  - 已更新 `~/piper_wifi_bridge/piper_arm_trial.py` 第 358 行 `udp.bind(("192.168.1.148", udp_port))`（原文件备份为 `piper_arm_trial.py.bak_20261219`）
  - 已更新主工控机桌面副本 `~/Desktop/PiPER主端遥操脚本/piper-leader-start.sh` 第 41 行 `--target 192.168.1.148`（原文件备份为 `.bak_20261219`）与两份 `PiPER-从端-使用说明.txt`
- 主臂遥操电脑（主端）：原硬编码 **`192.168.0.246`**（与 `192.168.1.x` 不在同网段），**待接入 `LunarBot` 确认新 IP 后**：
  1. 同步更新主工控机 `~/piper_wifi_bridge/piper_arm_trial.py` 第 116 行 `leader_address`
  2. 将主臂遥操电脑上的 `~/Desktop/piper-leader-start.sh` 同步改为 `--target 192.168.1.148`
- 左路：`can_left`（USB `3-3.2:1.0`）/ UDP `50050`；右路：`can_right`（USB `3-3.1.4:1.0`）/ UDP `50051`；CAN 速率 `1000000`
- 状态文件：**保持从端 `~/piper_wifi_bridge/joint-reference-left.json` 和 `joint-reference-right.json` 原样，勿删勿改**

### 3.2 启停顺序与接管机制
- **启动（先主后从）**：双击主端「PiPER 主端 · 启动双臂遥操」→ 再双击从端启动图标 → 缓慢小幅移动双主臂触发接管。
  - 初始偏差 ≥ `10°` 时以 `5%` 速度追赶；六轴误差均 `< 3°` 后才请求 **`0xAD` 高跟随**（高跟随时速度百分比无效）；夹爪随动。
  - 日志中 `READY` 仅表示收到从臂反馈，需看到两路 **`HIGH_FOLLOW`** 才算正式接管。
- **停止（先从后主）**：双击从端停止图标 → 再双击主端停止图标。
  - **停止脚本不会使机械臂失能！** 急停必须使用**现场实体急停**。
  - 心跳中断 **`0.6 s`** 后已接管的从端自动停止下发。
- **终端备用命令**（主端把 `follower` 替换为 `leader`）：
  ```bash
  ~/Desktop/piper-follower-start.sh
  ~/Desktop/piper-follower-stop.sh
  systemctl --user is-active piper-left-follower piper-right-follower
  journalctl --user -u piper-left-follower -u piper-right-follower -f -o cat
  ```

---

## 4. 主从遥操底层原理与人在环动态接管思路

（源自官方《主从遥操原理与人在环动态接管思路》，未来若在控制台侧支持“人工接管/纠偏”可参考）

1. **主臂 vs 从臂**：
   - **主臂**（`0x470 B0=0xFA`）：带重力补偿，不接受控制、不发周期反馈，只发出 CAN 控制帧 `0x151~0x159`（只有示教器能发出夹爪帧 `0x159`）。
   - **从臂**（`0x470 B0=0xFC`）：接收控制帧执行运动，持续对外发反馈帧 `0x2A1~0x2A8`。
2. **动态接管（软件中转，不硬短接）**：
   - **自动控制/推理期**：把主臂也设为从臂模式，向双臂发送相同的 `move_js` 同步姿态。
   - **人工介入期**：暂停电脑输出 → 主臂切回主臂模式 → 转发主臂 `USB0` 全部 CAN 控制帧到从臂 `USB1`。
   - **恢复自动期**：主臂切回从臂模式 → 确认收到 `USB1` 反馈后恢复双臂同步输出。
   - 注意关闭电脑 USB 节电模式、保持低 CPU 中断负载；参考 Demo：<https://github.com/agilexrobotics/PyAgxArm_demo>（`piper_ctrl_move_js.py`、`piper_mode_set_leader.py`、`piper_mode_set_follower.py`）。
3. **单臂隔离排查原则**：改参数/升固件时，改主臂须**拔掉从臂航插**（并临时切为从臂模式，改完切回）；改从臂须**拔掉主臂航插**。

---

## 5. Cobot Magic 2.0 开源 ROS 2 导航参考

> **注意**：官方 Cobot Magic 2.0 导航手册使用的是 **Tracer 2.0 + Livox**；本车实装为 **Ranger Mini 3.0 + Helios**（见 `月球车-3D模型`），以下命令仅作工作空间结构对照，**请以上机实测包名为准**：

```bash
# 退出 conda（确保提示符无 (base) 等括号）
conda deactivate
# 建图示例（实车包名可能为 ranger_bringup / rslidar_sdk 等）
ros2 launch tracer_bringup open_livox.launch.py
ros2 launch tracer_bringup cartographer.launch.py
# 保存地图
cd ~/agilex_ws/src/tracer_ros2/tracer_bringup/map
ros2 run nav2_map_server map_saver_cli -f map
# 启动导航（换图名后需重新 colcon build --packages-select <pkg>）
ros2 launch tracer_bringup nav2_diff.launch.py
# IMU
ros2 launch hipnuc_imu imu_spec_msg.launch.py   # /IMU_data
```

---

## 6. 数采与模仿学习流程备查（本机原有 `data_tools`）

| 阶段 | 命令要点 |
| --- | --- |
| 相机检查/启动 | `rs-enumerate-devices -s`；`cd ~/camera_ros/scripts && bash start_realsense_camera.sh`（或 `start_orbbec_camera.sh`） |
| 机械臂启动 | `cd ~/piper_ros && bash start_multi_piper.sh`（回放/推理前拔主臂电源） |
| 采集 | `conda deactivate && ros2 launch data_tools run_data_capture.launch.py datasetDir:=/home/agilex/data episodeIndex:=0`（回车结束；**两臂都必须动**，否则均值/方差统计可能异常） |
| 同步 / 转 HDF5 | `conda activate data && cd ~/data_ros/src/data_tools/scripts && python data_sync.py --datasetDir /home/agilex/data && python data_to_hdf5.py --datasetDir /home/agilex/data`（内嵌图加 `--useIndex ""`） |
| 转 LeRobot | `conda activate lerobot && python hdf5_to_lerobot.py --datasetDir /home/agilex/data --targetDir /home/agilex/data_lerobot` |
| 重播 HDF5 | `python data_publish.py --datasetDir /home/agilex/data/episode0/episode0.hdf5`（须断主臂电源 + 关 WiFi 遥操） |
| 训练/推理 | ALOHA：`aloha_train.py` / `aloha_inference-ros2.py`；LeRobot：`train.py` / `lerobot_inference-ros2.py` |

---

## 7. 整机常见故障速查

| 现象 | 排查要点 |
| --- | --- |
| 机械臂底座闪红灯 | 内部通信异常：Win 上位机仅见 15 节点+J1 → J1–J2 线束断；无 J5/J6 信息 → J4–J5 外/内线接触不良；仅 15 节点 → 查 J4–J5 线序反转并尝试重刷固件 |
| 主从遥操不同步 | 查红灯 → 查 4 转 2 端子（推荐直拧测试）→ 查 Win 上位机关节限位是否变成 `0°/17.9°`（点编辑→初始化） |
| 夹爪无响应 | 拔插航插防误触示教模式未退；查 `echo /master/joint_left(right)` 与 `/puppet/joint_left(right)` 末位，定位示教器线或夹爪线断裂 |
| J1 回零不对齐 | 上电前未对齐 J1 刻度所致；用 Win 上位机重设 J1 零点 |
| 控制/推理时臂剧烈抖动 | 目标流不平滑或发布频率过低（臂停等下一帧），需做线性插值并提高控制频率；或未拔主臂导致双源争抢控制权 |
| RealSense 掉帧 | 查 `ros2 topic hz /camera_l(r,f)/aligned_depth_to_color/image_raw`，晃动掉帧即紧固螺丝或换线 |
| 底盘遥控报 `0x98` / `0x80` | 确认急停已旋开并重启底盘（急停释放后需按 KEY1 或发 `0x441`） |
| 底盘无法对外供电 | 关电拆顶板测保险丝通断，或检查 BMS 是否 SOC < 10% |
| 常见 QA 文档合集 | <https://agilexsupport.yuque.com/staff-hso6mo/ihw47g> |
