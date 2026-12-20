#!/usr/bin/env bash
# Install and enable the onboard ROS 2 navigation services on the LunarBot main PC:
#   1. lunarbot-base-can.service    (Ranger Mini 3.0 SocketCAN can0 @ 500 kbps)
#   2. lunarbot-base-lidar.service  (ranger_base + rslidar_sdk + 360-deg /scan + rf2o /odom)
#   3. lunarbot-slam.service        (Headless Cartographer 2D SLAM -> live /map) [enabled by default]
#   4. lunarbot-nav2.service        (Headless Nav2 AMCL + planner + controller) [installed, on-demand]
#
# Safety-first default: enables units without starting them (--no-start).
# Pass --start-now to start base-can, base-lidar, and slam immediately.
#
# Usage:
#   bash scripts/install_nav_service.sh [--dry-run] [--start-now] [--no-enable]
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NAV_SRC="${ROOT_DIR}/deploy/nav"
ROBOT_SSH="${ROBOT_SSH:-}"
PORTAL_DIR="${PORTAL_DIR:-/home/agilex/skydive_lunarbot_portal}"
DRY_RUN=0
START_NOW=0
ENABLE_SERVICES=1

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
      shift
      ;;
    --no-enable)
      ENABLE_SERVICES=0
      shift
      ;;
    --portal-dir)
      PORTAL_DIR="$2"
      shift 2
      ;;
    -h|--help)
      cat <<'EOF'
Usage: install_nav_service.sh [--dry-run] [--start-now] [--yes] [--no-enable] [--portal-dir DIR]
EOF
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 1
      ;;
  esac
done

UNITS=(
  lunarbot-base-can.service
  lunarbot-base-lidar.service
  lunarbot-slam.service
  lunarbot-nav2.service
)

for u in "${UNITS[@]}"; do
  if [[ ! -f "${NAV_SRC}/${u}" ]]; then
    echo "Missing unit file: ${NAV_SRC}/${u}" >&2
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

build_nav_install_script() {
  cat <<EOF
set -euo pipefail
PORTAL_DIR=$(printf '%q' "${PORTAL_DIR}")
ENABLE_SERVICES=${ENABLE_SERVICES}
START_NOW=${START_NOW}

chmod +x "\${PORTAL_DIR}/deploy/nav/"*.sh

for u in lunarbot-base-can.service lunarbot-base-lidar.service lunarbot-slam.service lunarbot-nav2.service; do
  tmp_unit="\$(mktemp)"
  sed "s|/home/agilex/skydive_lunarbot_portal|\${PORTAL_DIR}|g" "\${PORTAL_DIR}/deploy/nav/\${u}" > "\${tmp_unit}"
  sudo install -m 0644 "\${tmp_unit}" "/etc/systemd/system/\${u}"
  rm -f "\${tmp_unit}"
done

sudo systemctl daemon-reload

# Allow robot_portal (running as agilex) to restart SLAM/Nav2 cleanly from the Console UI
SUDOERS_TMP="\$(mktemp)"
cat > "\${SUDOERS_TMP}" <<'SUDOEOF'
agilex ALL=(root) NOPASSWD: /usr/bin/systemctl restart lunarbot-slam.service, /usr/bin/systemctl start lunarbot-slam.service, /usr/bin/systemctl stop lunarbot-slam.service, /usr/bin/systemctl restart lunarbot-nav2.service, /usr/bin/systemctl start lunarbot-nav2.service, /usr/bin/systemctl stop lunarbot-nav2.service
SUDOEOF
sudo install -m 0440 "\${SUDOERS_TMP}" /etc/sudoers.d/lunarbot-nav-ctl
rm -f "\${SUDOERS_TMP}"
sudo visudo -cf /etc/sudoers.d/lunarbot-nav-ctl
if [[ -f "\${PORTAL_DIR}/deploy/nav/99-lunarbot-can-usb.rules" ]]; then
  sudo install -m 0644 "\${PORTAL_DIR}/deploy/nav/99-lunarbot-can-usb.rules" /etc/udev/rules.d/99-lunarbot-can-usb.rules
  sudo udevadm control --reload-rules || true
fi

if [[ "\${ENABLE_SERVICES}" -eq 1 ]]; then
  sudo systemctl enable lunarbot-base-can.service lunarbot-base-lidar.service lunarbot-slam.service
  sudo systemctl disable lunarbot-nav2.service 2>/dev/null || true
fi

if [[ "\${START_NOW}" -eq 1 ]]; then
  sudo systemctl restart lunarbot-base-can.service
  sudo systemctl restart lunarbot-base-lidar.service
  sudo systemctl restart lunarbot-slam.service
fi
EOF
}

if [[ -n "${ROBOT_SSH}" ]]; then
  run_cmd ssh "${ROBOT_SSH}" "mkdir -p $(printf '%q' "${PORTAL_DIR}/deploy/nav")"
  run_cmd rsync -avz "${NAV_SRC}/" "${ROBOT_SSH}:${PORTAL_DIR}/deploy/nav/"
  REMOTE_SCRIPT="$(build_nav_install_script)"
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo "[dry-run] ssh -t ${ROBOT_SSH} 'bash -euo pipefail -c <nav_install_script>'"
    printf '%s\n' "${REMOTE_SCRIPT}" | sed 's/^/  | /'
  else
    ssh -t "${ROBOT_SSH}" "bash -c $(printf '%q' "${REMOTE_SCRIPT}")"
  fi
else
  for u in "${UNITS[@]}"; do
    tmp_unit="$(mktemp)"
    sed "s|/home/agilex/skydive_lunarbot_portal|${PORTAL_DIR}|g" "${NAV_SRC}/${u}" > "${tmp_unit}"
    run_cmd sudo install -m 0644 "${tmp_unit}" "/etc/systemd/system/${u}"
    rm -f "${tmp_unit}"
  done

  run_cmd sudo systemctl daemon-reload

  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo "[dry-run] install /etc/sudoers.d/lunarbot-nav-ctl (passwordless slam/nav2 systemctl for agilex)"
  else
    SUDOERS_TMP="$(mktemp)"
    cat > "${SUDOERS_TMP}" <<'SUDOEOF'
agilex ALL=(root) NOPASSWD: /usr/bin/systemctl restart lunarbot-slam.service, /usr/bin/systemctl start lunarbot-slam.service, /usr/bin/systemctl stop lunarbot-slam.service, /usr/bin/systemctl restart lunarbot-nav2.service, /usr/bin/systemctl start lunarbot-nav2.service, /usr/bin/systemctl stop lunarbot-nav2.service
SUDOEOF
    sudo install -m 0440 "${SUDOERS_TMP}" /etc/sudoers.d/lunarbot-nav-ctl
    rm -f "${SUDOERS_TMP}"
    sudo visudo -cf /etc/sudoers.d/lunarbot-nav-ctl
    if [[ -f "${NAV_SRC}/99-lunarbot-can-usb.rules" ]]; then
      sudo install -m 0644 "${NAV_SRC}/99-lunarbot-can-usb.rules" /etc/udev/rules.d/99-lunarbot-can-usb.rules
      sudo udevadm control --reload-rules || true
    fi
  fi

  if [[ "$ENABLE_SERVICES" -eq 1 ]]; then
    # Enable base CAN + base/LiDAR + Cartographer SLAM on boot; keep Nav2 installed on-demand
    run_cmd sudo systemctl enable lunarbot-base-can.service lunarbot-base-lidar.service lunarbot-slam.service
    run_cmd sudo systemctl disable lunarbot-nav2.service 2>/dev/null || true
  fi

  if [[ "$START_NOW" -eq 1 ]]; then
    run_cmd sudo systemctl restart lunarbot-base-can.service
    run_cmd sudo systemctl restart lunarbot-base-lidar.service
    run_cmd sudo systemctl restart lunarbot-slam.service
  fi
fi

echo "[install_nav_service] Done (enable=${ENABLE_SERVICES}, start=${START_NOW})."
