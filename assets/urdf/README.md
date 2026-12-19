# Robot URDF & Reference Assets

- `lunarbot_full.urdf`：整机合装 URDF（`85` links、`84` joints：Ranger Mini 3.0 四轮独立转向/驱动 + 双 DMS135S 升降柱 + 胸口正装 D435i + 双官方 AgileX PiperX 6-DoF 机械臂 + 双 AGX 100mm 夹爪 + 双腕 D435i + Helios 16P 激光雷达 + CH110 IMU + 前视 Orbbec 相机；mesh 路径复用 `../mjcf/meshes/`）。
- `piperx/mdh_params.yaml`：松灵官方 `pyAgxArm` PiperX MDH 参数、关节限位与力矩换算系数（与 `robot_portal/kinematics/piperx_ik.py` 对齐）。
