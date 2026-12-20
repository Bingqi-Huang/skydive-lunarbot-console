# Navis 导航系统 API 全量参考（HTTP + WebSocket）

> 来源：语雀《Agilex 导航模块 API》（`user-api-0.2.6`，正文发布记录更新至 **V0.2.8 / 2026-09-04**）、《NAVIS 导航系统软件操作指南》、《Navis 网络参数配置指导手册》、`agilexrobotics/Navis`（`README.md` / `agilex_demo.py`）。
> **范围说明**：已按计划省略升降杆（`lifter`）相关控制/状态接口，仅保留底盘、建图、导航、传感器与机械臂任务接口。

---

## 1. 系统架构与网络配置

| 组件 / 参数 | 默认值 / 说明 |
| --- | --- |
| 三层组件 | `Navis Board`（Web 前端与管理）、`Navis Bridge`（HTTP/WS 网关）、`Navis Brain`（ROS SLAM 与导航核心） |
| 实验室主路由 / 车载路由器 | 均为 Xiaomi BE6500（`RN02`）：主路由 `192.168.1.1`（`44:f7:70:ba:42:bc`，Wi-Fi `LunarBot`）；车载路由 **`192.168.1.129`**（`50:92:6a:c3:70:8c`，✅ 重启后已生效） |
| Navis 导航主机 IP | 出厂默认 `192.168.1.102`；**`lunarbot-mini` 现为 `192.168.1.102`**（原 `.33`，MAC `68:ed:a4:5b:37:79`，Ubuntu 18.04，当前 `Navis Brain` 未启动，已切回主工控机开源 ROS 2 方案） |
| 速腾激光雷达 IP | **`192.168.1.200`**（MAC `08:48:57:1e:46:ef`，`msop=6699` / `difop=7788`）；✅ `des_ip_addr` 已指向 **主工控机 `192.168.1.148`** |
| Navis Web 登录 | 账号 **`agilex`**，密码 **`agilex12345`**（旧出厂 WiFi `Navis-xxx` / `aloha-2493`，现统一 `LunarBot`） |
| **HTTP Base URL** | **`http://<NAVIS_IP>/apiUrl`** 或 **`http://<NAVIS_IP>:8880`**（`lunarbot-mini` 为 `192.168.1.33`） |
| **WebSocket URL** | **`ws://<NAVIS_IP>:9090`**（rosbridge 风格 JSON 协议） |
| 线缆连接 | 主工控机（`192.168.1.148`）、Navis 导航主机（`192.168.1.33`）、激光雷达（`192.168.1.200`）网口均接车载路由器 LAN |

---

## 2. 通用认证与心跳机制

### 2.1 HTTP 通用规则
- 除登录接口 `/user/passport/login` 外，所有 HTTP 请求均需在 Header 携带：
  `Authorization: <login 返回的 data 字符串>`（有效期 **24 小时**）。
- `POST` 默认 `Content-Type: application/json`（上传 zip 等标明 `form-data`）。
- 标准响应结构（**优先判断 `code == 0`**）：
  ```json
  { "success": true, "code": 0, "msg": "成功", "data": "..." }
  ```

### 2.2 WebSocket 通用规则（`:9090`）
- 支持 4 种操作：`ping`、`subscribe` / `unsubscribe`、`publish`、`call_service`（`type` 字段仅使用 `roslib.js` 时必填，Python 可省略）。
- **心跳保活（必做！）**：文档说明超过 **3 秒**（另处写 5 秒）未发 `ping` 会被服务端断开；官方 Demo 间隔 **1–2 秒**发送：
  ```json
  { "op": "ping", "id": "<uuid>", "timeStamp": 1681465384099 }
  ```
  服务端返回 `{ "op": "pong", "timeStamp": ..., "serverTime": ... }`。
  > **注意**：`id` 为客户端唯一标识；重连若复用旧 `id`，可能会继续收到上次订阅的话题推送。

---

## 3. HTTP API 清单（Base: `http://<IP>/apiUrl`）

### 3.1 认证与版本
| Method | 路径 | 说明 / 关键参数 |
| --- | --- | --- |
| `POST` | `/user/passport/login` | Body: `{"username": "...", "password": "<base64/加密值>"}`；返回 24h token（`data`） |
| `GET` | `/version_info` | 返回 `Navis Board`、`Navis Brain`、`Navis Bridge` 版本 |
| `GET` | `/dev_version` | 返回计算单元/底盘/雷达/IMU/相机软硬件版本 |

### 3.2 建图与地图管理
| Method | 路径 | 说明 / 关键参数 |
| --- | --- | --- |
| `POST` | `/slam_operate` | 启动/停止/取消录包、建图、导航：`{"opType": "start\|stop\|cancel\|pause\|continue", "idType": "<见下表>", "fileName": "xxx", "mapOperate": false}`<br>`idType`: `record_data` / `map_3d` / `map_2d` / `record_and_map` / `navigation`（标准点导航）/ `follow_line`（循线+点导航）/ `set_pcd` / `set_map` / `change_map` / `way_creator` / `record_point` / `record_path` / `close_all` |
| `GET` | `/map_list?page=1&limit=-1&sortType=&reverse=` | `limit=-1` 返回全部地图及 `id`、`mapName`、`mapTime`、`tasks` |
| `GET` | `/map_info?mapName=<name>` | 返回 `mapInfo: {gridWidth, gridHeight, originX, originY, resolution}` + `tasks` |
| `GET` | `/downloadpng?mapName=<name>` | 下载地图 PNG 图片 |
| `POST` | `/rename_map` | Body: `{"mapName": "", "newMapName": ""}` |
| `DELETE` | `/delete_map?mapName=<name>` | 删除地图（不可恢复） |
| `GET` | `/download_map_zip?id=<id>` | 导出 `<id>.zip`（含 `.png`、`.pcd`、`.yaml`）。**重导入前须把 zip 重命名为内部地图名** |
| `POST` | `/upload_map_zip` | `multipart/form-data` 上传 `{file: zip}` |
| `POST` | `/download_map_list` | Body: `[id1, id2]` 批量导出地图合集 zip |

### 3.3 坐标转换、定位与任务
| Method | 路径 | 说明 / 关键参数 |
| --- | --- | --- |
| `GET` | **`/get_map/positon`**`?mapName=&pngX=&pngY=` | **（注意官方拼写少 `i`: `positon`）** 图片像素 → 地图坐标 `{map_pose_x, map_pose_y}` |
| `GET` | **`/get_world/positon`**`?mapName=&poseX=&poseY=` | 地图坐标 → 图片像素 `{png_pose_x, png_pose_y}` |
| `POST` | `/initialpose` | 仅导航态有效；Body: `{"x": float, "y": float, "z": 0}`（地图坐标） |
| `POST` | **`/realtime_task`** | 仅导航态有效；执行临时任务：`{"loopTime": 1, "mode": "point\|path", "points": [{"position": {"x", "y", "theta"}, "isNew": false, "cpx": 0, "cpy": 0}]}`（**`loopTime=0` 为无限循环；`theta` 单位为度！**） |
| `POST` | `/run_list_task` | 执行已保存任务：`{"mapName": "", "taskName": "", "loopTime": 1}` |
| `GET` | `/get_tasks?mapName=&taskName=` | 查询任务详情（含 `evadible` 避障 `1`避障/`2`停障/`3`等待7s后避障、`speed` `0.1~1.5 m/s`、`rotateSpeed` `0.1~1.5 rad/s`、`points`） |
| `POST` | `/set_task` | 创建/更新任务，结构同 `/get_tasks`（点 `id` 需以 `"task-"` 开头 + UUID） |
| `DELETE` | `/delete_task?mapName=&taskName=` | 删除任务 |

> **本地坐标转换公式**（官方 `user_api` 正文有一处把 `pose_y` 误写成 `pose_x`，下方按 `agilex_demo.py` 核对修正）：
> - PNG 像素 `(png_x, png_y)` → 地图坐标 `(pose_x, pose_y)`：
>   - `pose_x = png_x * resolution + originX`
>   - `pose_y = (gridHeight - png_y) * resolution + originY`
> - 地图坐标 `(pose_x, pose_y)` → PNG 像素 `(png_x, png_y)`：
>   - `png_x = (pose_x - originX) / resolution`
>   - `png_y = gridHeight - (pose_y - originY) / resolution`
>
> 与本仓库 `shared/protocol/semantic.py` 的 `OccupancyMapMeta`（ROS 左下角原点标准）完全一致！

### 3.4 相机流 / 定时任务 / 外加设备（备查）
- 相机（海康 RTSP 选配）：`GET /get_camera_list`、`POST /add_camera`、`POST /set_camera`、`DELETE /delete_camera?cameraId=`。
- 定时任务：`GET /cron/tasklist?limit=10&page=1`、`POST /set/cron/state`、`POST /resume_node`。
- 外加设备动作：`GET /plus/device?type=arm`、`POST /plus/device`、`GET /get_action_list`、`/device/action`。

---

## 4. WebSocket API 清单（`ws://<IP>:9090`）

### 4.1 订阅话题（`op: "subscribe"`）

| 话题 | 频率 | 说明与关键字段 |
| --- | --- | --- |
| **`/slam_status`** | 1 Hz | `nav` / `mapping_3d` / `mapping_2d` / `record` 各自的 `{state: bool, name, task}` |
| **`/interface_management/robot_status`** | 周期 | `linear_velocity`、`angular_velocity`、`fault_code`、`base_state`(0正常)、`control_mode`(0待机/1 CAN/3遥控) |
| **`/interface_management/BMS_status`** | 周期 | `SOC`、`SOH`、`batteryVoltage`、`batteryCurrent`、`batteryTemperature` |
| `/charge_data` | 1 Hz | `charge_status`(0未充/1充电中)、时长、次数 |
| `/mileage_data` | 3 Hz | `total_mileage`、`single_mileage` (m) |
| `/system_time_data` | 周期 | 上电/任务/总工作时间、任务执行次数 |
| `/sensor_status` | 3 Hz | `lidar_status` / `imu_status` / `camera_status` / `RTK_status` (`"ON"`/`"OFF"`) |
| `/gnss_status` / `/nmea_sentence` | 周期 | RTK-GPS 经纬度/高度/卫星数/`gps_qual` 及原始 GPGGA（V0.2.8 新增） |
| `/imu/data` | 200 Hz | `sensor_msgs/Imu`（四元数/角速度/线加速度） |
| `/points_raw` | 10 Hz | `PointCloud2` 3D 点云（加 `"compression": "cbor"` 返回字节流，否则 JSON/base64） |
| **`/scan`** | 10 Hz | **仅导航态有效**；`LaserScan`（支持 `"compression": "cbor"`） |
| **`/global_scan_point`** | 10 Hz | **仅导航态有效**；转换到 `map_2d` 的 2D 点云 `{points: [{x, y, z}]}` |
| **`/scan_info`** | 10 Hz | **仅导航态有效**；**三合一**：`odom_pose` + `scan_pose` + `scan`（最适合控制台地图叠层！） |
| **`/odom`** | 50 Hz | 导航时相对地图原点的位姿（`position` + `orientation` 四元数） |
| **`/run_management/global_status`** | 变更触发 | `map_name`、`text`、`status`: `0`等待 / `1`执行中 / `2`取消 / `3`完成 / `4`中断 / `5`暂停 / `6`定位丢失 / `7`异常(终点不可达) / `8`异常暂停(中间点不可达) / `9`充电中 / `10`返桩 / `11`出桩 / `12`返起点 / `13`未出桩 / `14`等待充电信号 |
| `/run_management/task_status` | 变更触发 | `task_name`、`task_type`、`total_looptimes`、`loop_index`、`task_index`、`countdown`、`isGoalReach`、`total_tasks` |
| **`/run_management/task_progress`** | 10 Hz | `data`: `0.0 ~ 1.0` |
| **`/localization_lost`** | 变更触发 | `data`: `true`=定位丢失，`false`=定位准确 |
| **`/run_management/visual_path`** | 10 Hz | `nav_msgs/Path`（`poses[]` 全局规划路径） |
| `/map_progress` | 变更触发 | `Int32`（`0~100`，3D/2D 建图进度） |
| `/agx_arm_task_node/arm_state` | 周期 | 外接机械臂状态：`joint_angle`、`tcp_position`、`state`(1执行中/2就绪/3暂停/4停止/5切模式异常)、`error_code` |

> 相机 RGB/Depth 话题在原手册中有单独条目，但走本控制台千兆网线时**建议直接由 `robot_portal` 独立读取相机并推送 MJPEG**，避免塞爆 `:9090` JSON/WS 通道。

### 4.2 发布控制话题（`op: "publish"`）

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| **`/run_management/virtual_joy`** | `geometry_msgs/Twist` | **全局有效**（建图/非导航/导航均可用！）；10 Hz 持续发；`linear.x` ±1.5 m/s，`linear.y`（**仅 Ranger 系列有效**，横移），`angular.z` ±1.5 rad/s |
| **`/cmd_vel`** | `geometry_msgs/Twist` | **仅导航开启时有效**，字段同上 |
| `/robot_light_ctl` | `RobotLightCmd` | Ranger 仅支持 `front_mode`: `0`关 / `1`开（需软件 ≥ V0.1.2） |
| `/initialpose` | `PoseWithCovarianceStamped` | 导航态重定位（`frame_id: "map"`） |
| **`/run_management/navi_task/cancel`** | `actionlib_msgs/GoalID` | 取消当前导航任务（发 `{"stamp": {"secs": 0, "nsecs": 0}, "id": ""}`） |

### 4.3 调用服务（`op: "call_service"`）

| 服务名 | 关键 `args` | 说明 |
| --- | --- | --- |
| **`/input/op`** | `{"file_name": "", "op_type": "start\|stop\|cancel\|pause\|continue", "id_type": "..."}` | 同 HTTP `/slam_operate`（建图/导航启停、切地图、`close_all`） |
| `/set_park_mode` | `{"data": true\|false}` | **仅 Ranger Mini**：开启/结束驻车 |
| `/chassis_control_service` | `{"distance", "rotation_angle", "motion_type": 0\|1, "linear_x", "angular_z", "stop": false}` | 仅 Navis Bridge > V0.2.6.0；定距直行/定角旋转 |
| `/run_management/pause` | `{"pause": true\|false, "reason": 0}` | 暂停/恢复导航任务 |
| `/run_management/next_goal` | `{"data": true}` | 跳过当前目标去下一个点 |
| `/run_management/set_navi_params` | `{"data": [{"name": "...", "data": "..."}], "params_type": 0\|1}` | 动态改 `point_mode` / `line_mode`（`0`避障 `1`停障 `2`停等7s后避障）、`navis_ctrl_max_vel_x`、`navis_ctrl_max_acc_x`、`follow_line_timeout`；`params_type=0`永久/`1`临时 |
| `/run_management/switch_obstacle_avoid_model` | `{"data": true\|false}` | `true` 避障 / `false` 停障 |
| `/agx_arm_task_node/{velo_move_arm_srv,set_mode_srv,move_arm_srv}` | `id`, `joint_angle`(deg) 等 | 外接机械臂服务（如本机直连 `pyAgxArm` 则无需走这里） |

---

## 5. 直接映射到 `skydive-lunarbot-console`

| 本控制台对象 / 动作 | 推荐对接的 Navis 接口 | 单位 / 坑点 |
| --- | --- | --- |
| `BaseMoveCommand`（`step` / `velocity`） | WS publish `/run_management/virtual_joy`（10 Hz） | 全局有效；停止时务必发全 0 Twist |
| `TelemetryFrame.base.pose` | WS sub `/odom`（或 `/scan_info.odom_pose`） | 四元数转 `yaw`（rad） |
| `TelemetryFrame.lidar`（8 扇区 + 地图点云） | WS sub `/scan` 或 `/scan_info` + `/global_scan_point` | 若加 `compression: "cbor"` 需安装 `cbor2` 解码；按 `laser_link` 偏移投回 `base_link` 算 8 扇区 |
| `TelemetryFrame.battery_pct` | WS sub `/interface_management/BMS_status` | 取 `SOC` |
| `get_map_meta()` / `get_map_png()` | HTTP `/map_info` + `/downloadpng` | 坐标原点定义与 `OccupancyMapMeta` 完全一致 |
| `NavGoalCommand` | HTTP `POST /realtime_task`（`mode="point"`, `loopTime=1`） | **`theta = math.degrees(cmd.yaw)`！**（度制，不是弧度） |
| `NavCancelCommand` | WS publish `/run_management/navi_task/cancel` | 同时也可发 `/run_management/virtual_joy` 归零 |
| `TelemetryFrame.nav` | WS sub `/run_management/global_status` + `task_progress` + `visual_path` | 映射：`0→idle`、`1→navigating`、`2→canceled`、`3→arrived`、`6/7/8→stuck` |
| `RobotModeCommand` (`mapping`/`nav`/`idle`) | WS call_service `/input/op` | `mapping→record_and_map` / `nav→navigation` / `idle→close_all` |
| `engage_estop` | WS publish `/run_management/navi_task/cancel` + 零速 `/run_management/virtual_joy` +（可选）`/set_park_mode` | 同时调用双臂 `electronic_emergency_stop()` |

---

## 6. 建图与导航实操避坑（摘自操作指南）

- **建图**：避开长廊等高度重复特征场景；录制时匀速少旋转、尽量闭环；先 `record_data` → `map_3d` → `map_2d`（或 `record_and_map` → `map_2d`）。
- **特殊障碍**：雷达**无法探测下行楼梯与地面凹陷**，必须在地图编辑里画虚拟墙设为禁区。
- **初始化定位**：每次启动导航后需手动给 `/initialpose`；确认 `/localization_lost` 为 `false` 后再下发任务。
- **常见报障**：目标点距障碍物约 `10 cm` 内会被判定不可达；Web 端临时点刷新即丢（本控制台的语义地标存在 `mac_console`，不受影响）。
