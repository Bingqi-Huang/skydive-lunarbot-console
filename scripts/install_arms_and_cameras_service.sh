#!/usr/bin/env bash
# Deploy & install reusable systemd services for Dual PiPER-X CAN bring-up
# (lunarbot-arms-can.service) and 3x Aligned RealSense D435i RGB-D cameras
# (lunarbot-cameras.service) on lunarbot-mini-pc.
#
# Usage:
#   Local on Ubuntu (lunarbot-mini-pc):
#     bash scripts/install_arms_and_cameras_service.sh [--dry-run] [--start-now] [--yes]
#
#   Remote from Mac over SSH:
#     ROBOT_SSH=lunarbot-mini-pc bash scripts/install_arms_and_cameras_service.sh [--dry-run] [--start-now] [--yes]
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ARMS_SRC="$ROOT_DIR/deploy/arms"
CAMS_SRC="$ROOT_DIR/deploy/cameras"

ROBOT_SSH="${ROBOT_SSH:-}"
INSTALL_DIR="${INSTALL_DIR:-/home/agilex/lunarbot_arms_cameras_service}"
DRY_RUN=0
START_NOW=0
ASSUME_YES=0
ENABLE_SERVICES=1

usage() {
  cat <<'EOF'
Usage: install_arms_and_cameras_service.sh [OPTIONS]

Install lunarbot-arms-can.service and lunarbot-cameras.service on lunarbot-mini-pc.
Set ROBOT_SSH=<host> (e.g. ROBOT_SSH=lunarbot-mini-pc) to deploy remotely via SSH.

Options:
  --dry-run           Print planned commands without modifying local or remote host.
  --start-now         Start both services immediately after enabling (prompts safety check).
  --yes               Skip interactive confirmation prompt for --start-now.
  --no-enable         Install unit files without running systemctl enable.
  --install-dir DIR   Target directory on Ubuntu host (default: /home/agilex/lunarbot_arms_cameras_service).
  -h, --help          Show this help message.
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    --start-now)
      START_NOW=1
      shift
      ;;
    --yes)
      ASSUME_YES=1
      shift
      ;;
    --no-enable)
      ENABLE_SERVICES=0
      shift
      ;;
    --install-dir)
      if [[ $# -lt 2 ]]; then
        echo "Error: --install-dir requires a path argument" >&2
        exit 1
      fi
      INSTALL_DIR="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      usage >&2
      exit 1
      ;;
  esac
done

for required in \
  "$ARMS_SRC/setup_arms_can.sh" \
  "$ARMS_SRC/lunarbot-arms-can.service" \
  "$CAMS_SRC/start_realsense_aligned.sh" \
  "$CAMS_SRC/lunarbot-cameras.service" \
  "$CAMS_SRC/99-lunarbot-realsense-usb.rules" \
  "$CAMS_SRC/lunarbot-usb-tuning.conf" \
  "$CAMS_SRC/99-lunarbot-dds-udp.conf" \
  "$CAMS_SRC/fastdds_udp_only.xml"; do
  if [[ ! -f "$required" ]]; then
    echo "Error: missing required deployment file: $required" >&2
    exit 1
  fi
done

run_cmd() {
  if [[ "$DRY_RUN" -eq 1 ]]; then
    printf '[dry-run]'
    printf ' %q' "$@"
    printf '\n'
  else
    "$@"
  fi
}

confirm_start_now() {
  cat <<'WARN'

========================================================================
⚠️  安全提示 / SAFETY NOTICE (Arms CAN + Aligned RealSense)
========================================================================
启动 lunarbot-arms-can.service 将自动停止互斥的 Wi-Fi 遥操服务
(piper-left-follower / piper-right-follower) 并以 1 Mbps 重新激活
can_left (3-3.2:1.0) 与 can_right (3-3.1.4:1.0)；随后启动 3 路
RealSense D435i 对齐深度 ROS 2 节点 (camera_f / camera_l / camera_r)。

请确认当前无人使用主臂遥操，且双臂电源与急停处于可控状态。
========================================================================
WARN

  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo "[dry-run] Would prompt for confirmation before starting services."
    return 0
  fi

  if [[ "$ASSUME_YES" -eq 1 ]]; then
    echo "[install_arms_and_cameras_service] --yes specified; proceeding to start services."
    return 0
  fi

  read -r -p "确认立即启动双臂 CAN 与三相机服务？请输入 yes 继续 [y/N]: " ans
  case "$ans" in
    y|Y|yes|YES)
      return 0
      ;;
    *)
      echo "[install_arms_and_cameras_service] 已取消立即启动（服务文件仍已安装，可稍后手动 systemctl start）。"
      START_NOW=0
      return 0
      ;;
  esac
}

if [[ "$START_NOW" -eq 1 ]]; then
  confirm_start_now
fi

build_remote_install_script() {
  cat <<EOF
set -euo pipefail
INSTALL_DIR=$(printf '%q' "$INSTALL_DIR")
ENABLE_SERVICES=$ENABLE_SERVICES
START_NOW=$START_NOW

chmod +x "\$INSTALL_DIR/setup_arms_can.sh" "\$INSTALL_DIR/start_realsense_aligned.sh"

if [[ "\$INSTALL_DIR" != "/home/agilex/lunarbot_arms_cameras_service" ]]; then
  sed -i "s|/home/agilex/lunarbot_arms_cameras_service|\$INSTALL_DIR|g" \
    "\$INSTALL_DIR/lunarbot-arms-can.service" \
    "\$INSTALL_DIR/lunarbot-cameras.service"
fi

sudo install -m 0644 "\$INSTALL_DIR/lunarbot-arms-can.service" /etc/systemd/system/lunarbot-arms-can.service
sudo install -m 0644 "\$INSTALL_DIR/lunarbot-cameras.service" /etc/systemd/system/lunarbot-cameras.service
sudo install -m 0644 "\$INSTALL_DIR/99-lunarbot-realsense-usb.rules" /etc/udev/rules.d/99-lunarbot-realsense-usb.rules
sudo install -m 0644 "\$INSTALL_DIR/lunarbot-usb-tuning.conf" /etc/tmpfiles.d/lunarbot-usb-tuning.conf
sudo install -m 0644 "\$INSTALL_DIR/99-lunarbot-dds-udp.conf" /etc/sysctl.d/99-lunarbot-dds-udp.conf
sudo install -d -m 0755 /etc/ros
sudo install -m 0644 "\$INSTALL_DIR/fastdds_udp_only.xml" /etc/ros/fastdds_udp_only.xml
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb --attr-match=idVendor=8086 --attr-match=idProduct=0b3a || true
sudo udevadm trigger --subsystem-match=usb --attr-match=idVendor=0bda --attr-match=idProduct=0411 || true
sudo systemd-tmpfiles --create /etc/tmpfiles.d/lunarbot-usb-tuning.conf || true
sudo sysctl -p /etc/sysctl.d/99-lunarbot-dds-udp.conf || true
sudo systemctl daemon-reload

if [[ "\$ENABLE_SERVICES" -eq 1 ]]; then
  sudo systemctl enable lunarbot-arms-can.service lunarbot-cameras.service
fi

if [[ "\$START_NOW" -eq 1 ]]; then
  sudo systemctl restart lunarbot-arms-can.service lunarbot-cameras.service
fi
EOF
}

if [[ -n "$ROBOT_SSH" ]]; then
  echo "[install_arms_and_cameras_service] Remote deploy target: ${ROBOT_SSH}:${INSTALL_DIR}"
  run_cmd ssh "$ROBOT_SSH" "mkdir -p $(printf '%q' "$INSTALL_DIR")"
  run_cmd rsync -avz \
    "$ARMS_SRC/setup_arms_can.sh" \
    "$ARMS_SRC/lunarbot-arms-can.service" \
    "$CAMS_SRC/start_realsense_aligned.sh" \
    "$CAMS_SRC/lunarbot-cameras.service" \
    "$CAMS_SRC/99-lunarbot-realsense-usb.rules" \
    "$CAMS_SRC/lunarbot-usb-tuning.conf" \
    "$CAMS_SRC/99-lunarbot-dds-udp.conf" \
    "$CAMS_SRC/fastdds_udp_only.xml" \
    "${ROBOT_SSH}:${INSTALL_DIR}/"

  REMOTE_SCRIPT="$(build_remote_install_script)"
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo "[dry-run] ssh -t $ROBOT_SSH 'bash -euo pipefail -c <install_script>'"
    printf '%s\n' "$REMOTE_SCRIPT" | sed 's/^/  | /'
  else
    ssh -t "$ROBOT_SSH" "bash -c $(printf '%q' "$REMOTE_SCRIPT")"
  fi
else
  echo "[install_arms_and_cameras_service] Local install target: ${INSTALL_DIR}"
  run_cmd mkdir -p "$INSTALL_DIR"
  run_cmd install -m 0755 "$ARMS_SRC/setup_arms_can.sh" "$INSTALL_DIR/setup_arms_can.sh"
  run_cmd install -m 0755 "$CAMS_SRC/start_realsense_aligned.sh" "$INSTALL_DIR/start_realsense_aligned.sh"
  run_cmd install -m 0644 "$ARMS_SRC/lunarbot-arms-can.service" "$INSTALL_DIR/lunarbot-arms-can.service"
  run_cmd install -m 0644 "$CAMS_SRC/lunarbot-cameras.service" "$INSTALL_DIR/lunarbot-cameras.service"
  run_cmd install -m 0644 "$CAMS_SRC/99-lunarbot-realsense-usb.rules" "$INSTALL_DIR/99-lunarbot-realsense-usb.rules"
  run_cmd install -m 0644 "$CAMS_SRC/lunarbot-usb-tuning.conf" "$INSTALL_DIR/lunarbot-usb-tuning.conf"
  run_cmd install -m 0644 "$CAMS_SRC/99-lunarbot-dds-udp.conf" "$INSTALL_DIR/99-lunarbot-dds-udp.conf"
  run_cmd install -m 0644 "$CAMS_SRC/fastdds_udp_only.xml" "$INSTALL_DIR/fastdds_udp_only.xml"

  if [[ "$INSTALL_DIR" != "/home/agilex/lunarbot_arms_cameras_service" ]]; then
    if [[ "$DRY_RUN" -eq 1 ]]; then
      echo "[dry-run] rewrite /home/agilex/lunarbot_arms_cameras_service -> $INSTALL_DIR in installed .service files"
    else
      sed -i "s|/home/agilex/lunarbot_arms_cameras_service|$INSTALL_DIR|g" \
        "$INSTALL_DIR/lunarbot-arms-can.service" \
        "$INSTALL_DIR/lunarbot-cameras.service"
    fi
  fi

  run_cmd sudo install -m 0644 "$INSTALL_DIR/lunarbot-arms-can.service" /etc/systemd/system/lunarbot-arms-can.service
  run_cmd sudo install -m 0644 "$INSTALL_DIR/lunarbot-cameras.service" /etc/systemd/system/lunarbot-cameras.service
  run_cmd sudo install -m 0644 "$INSTALL_DIR/99-lunarbot-realsense-usb.rules" /etc/udev/rules.d/99-lunarbot-realsense-usb.rules
  run_cmd sudo install -m 0644 "$INSTALL_DIR/lunarbot-usb-tuning.conf" /etc/tmpfiles.d/lunarbot-usb-tuning.conf
  run_cmd sudo install -m 0644 "$INSTALL_DIR/99-lunarbot-dds-udp.conf" /etc/sysctl.d/99-lunarbot-dds-udp.conf
  run_cmd sudo install -d -m 0755 /etc/ros
  run_cmd sudo install -m 0644 "$INSTALL_DIR/fastdds_udp_only.xml" /etc/ros/fastdds_udp_only.xml
  run_cmd sudo udevadm control --reload-rules
  run_cmd sudo udevadm trigger --subsystem-match=usb --attr-match=idVendor=8086 --attr-match=idProduct=0b3a
  run_cmd sudo udevadm trigger --subsystem-match=usb --attr-match=idVendor=0bda --attr-match=idProduct=0411
  run_cmd sudo systemd-tmpfiles --create /etc/tmpfiles.d/lunarbot-usb-tuning.conf
  run_cmd sudo sysctl -p /etc/sysctl.d/99-lunarbot-dds-udp.conf
  run_cmd sudo systemctl daemon-reload

  if [[ "$ENABLE_SERVICES" -eq 1 ]]; then
    run_cmd sudo systemctl enable lunarbot-arms-can.service lunarbot-cameras.service
  fi

  if [[ "$START_NOW" -eq 1 ]]; then
    run_cmd sudo systemctl restart lunarbot-arms-can.service lunarbot-cameras.service
  fi
fi

cat <<EOF

[install_arms_and_cameras_service] 完成（dry_run=${DRY_RUN}, enabled=${ENABLE_SERVICES}, started=${START_NOW}）。
常用运维命令（在主工控机执行）：
  # 查看服务状态与日志
  sudo systemctl status lunarbot-arms-can.service lunarbot-cameras.service
  journalctl -u lunarbot-arms-can.service -u lunarbot-cameras.service -f

  # 检查双臂 CAN 与三路对齐深度相机
  ${INSTALL_DIR}/setup_arms_can.sh --status
  ROS_DOMAIN_ID=222 ROS_LOCALHOST_ONLY=1 ros2 topic list | grep -E 'camera_[flr]/(color|aligned_depth)'
EOF
