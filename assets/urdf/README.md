# Robot URDF & Mesh Assets

将整机与分部件模型放到此目录下，供后续 Phase 2 替换占位参数：

- `ranger_mini/`：Ranger Mini 底盘 URDF / meshes
- `lift/`：升降柱结构参数与行程限位
- `piperx/`：松灵 PiperX 机械臂 URDF / MDH 参数（替换 `robot_portal/kinematics/piperx_ik.py` 中的占位表）
- `lunarbot_full.urdf`：整机合装 URDF（底盘 -> 升降 -> 胸口相机 -> 左右 PiperX 基座 -> 双腕相机 -> 激光雷达）
