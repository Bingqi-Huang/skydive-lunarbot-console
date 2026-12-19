# Camera Intrinsics & Extrinsics Calibration

- `cameras.yaml`：`scene`（SN `263422073395`，正装 `0°` roll / 下俯 `13.65°`）、`left_wrist`（SN `261722071977`）、`right_wrist`（SN `263422076564`）、`nav_orbbec`、Helios 16P 与 CH110 IMU 的 CAD 精确外参及官方标称内参（上真机后需用 `rs-enumerate-devices -c` / Orbbec SDK 替换出厂 EEPROM 内参）。
- `piperx_site.yaml`：双 DMS135S 升降柱行程（`0–0.690 m`）、左右 PiperX 基座安装位姿（`[0.4155, ±0.201, 0.111998] m` @ `q_lift=0`）、官方 MDH 与桌面防撞默认值 `z_floor_m`。
