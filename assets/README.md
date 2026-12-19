# Robot Simulation & Calibration Assets

CAD-exact **URDF**, **MJCF (MuJoCo)**, **OpenUSD (Isaac Sim / PhysX)**, **Web glTF/GLB**, and sensor calibration assets for the Tsinghua LunarBot (`AgileX Ranger Mini 3.0` + dual `DMS135S` lift columns + dual official `AgileX PiperX` 6-DoF arms + dual `AGX 100mm` grippers + 6 sensors).

## Layout

- `urdf/lunarbot_full.urdf` — Full articulated URDF (`85` links, `84` joints: `24` independent + `2` mimic + `58` fixed; reuses `../mjcf/meshes/`).
- `urdf/piperx/mdh_params.yaml` — Official `pyAgxArm` PiperX MDH table, joint limits, and torque coefficients.
- `mjcf/lunarbot_full.xml` & `mjcf/lab_mock_scene.xml` — MuJoCo 4.x robot model + 12m × 10m indoor lab scene matching `MockRobotBackend` occupancy map (`meshes/` + `textures/`).
- `usd/lunarbot_full.usd` — OpenUSD / PhysX articulation (`upAxis=Z`, `metersPerUnit=1.0`, `textures/`).
- `calibration/cameras.yaml` — Exact CAD extrinsics (upright chest D435i `0°` roll, `13.65°` pitch down; dual wrist D435i `20.0°` inward tilt; front Orbbec `30.0°` pitch down; Helios 16P LiDAR; CH110 IMU) + official nominal camera intrinsics.
- `calibration/piperx_site.yaml` — Lift stroke (`0–0.690 m`), arm mount poses (`[0.4155, ±0.201, 0.111998] m` at `q_lift = 0`), official MDH, and site presets.
- `../web/public/models/lunarbot.glb` & `lunarbot_joints.json` — Articulated glTF 2.0 binary (`26` moving joints, PBR multi-materials + Tsinghua side panel textures) for the browser Three.js digital twin.

> [!NOTE]
> Camera extrinsics are CAD-exact; camera intrinsics are official datasheet nominal values. Replace with per-SN factory EEPROM calibration (`rs-enumerate-devices -c` / Orbbec SDK) on the physical robot.
