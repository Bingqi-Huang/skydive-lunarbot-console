#!/usr/bin/env bash
# Unified, safety-first systemd service installer for lunarbot-mini-pc (192.168.1.148).
# Installs and enables all 5 onboard services into /etc/systemd/system/:
#   1. lunarbot-arms-can.service     (Dual PiPER-X SocketCAN @ 1 Mbps)
#   2. lunarbot-cameras.service      (3x RealSense D435i aligned RGB-D ROS 2)
#   3. lunarbot-lift.service         (Dual IDS850PRO lift columns ROS 2 driver)
#   4. lunarbot-lift-rezero.service  (Scheme B auto-rezero supervisor)
#   5. lunarbot-portal.service       (Skydive-LunarBot FastAPI real-robot portal)
#
# Safety-first default: enables units WITHOUT starting them (--no-start), so
# lift columns / arms do NOT move unexpectedly during installation. Pass --start
# explicitly after verifying physical clearance around the robot.
#
# Usage (local on main PC 192.168.1.148):
#   bash scripts/install_all_services.sh [--dry-run] [--no-start | --start] [--yes]
#
# Usage (remote from Mac over SSH):
#   ROBOT_SSH=lunarbot-mini-pc bash scripts/install_all_services.sh [--dry-run] [--no-start | --start]
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PORTAL_SRC="${ROOT_DIR}/deploy/portal"

ROBOT_SSH="${ROBOT_SSH:-}"
PORTAL_DIR="${PORTAL_DIR:-/home/agilex/skydive_lunarbot_portal}"
DRY_RUN=0
START_SERVICES=0
ASSUME_YES=0
ENABLE_SERVICES=1

usage() {
  cat <<'EOF'
Usage: install_all_services.sh [OPTIONS]

Install all 5 LunarBot onboard systemd services into /etc/systemd/system/:
  - lunarbot-arms-can.service
  - lunarbot-cameras.service
  - lunarbot-lift.service
  - lunarbot-lift-rezero.service
  - lunarbot-portal.service

Safety default: services are installed and enabled, NOT started (--no-start).
Set ROBOT_SSH=lunarbot-mini-pc to run remotely from Mac over SSH.

Options:
  --dry-run           Print planned commands without modifying local or remote host.
  --no-start          Enable services without starting them (default, safe).
  --start             Start all 5 services after enabling (shows safety warning!).
  --yes               Skip interactive confirmation prompt when using --start.
  --no-enable         Install unit files without running systemctl enable.
  --portal-dir DIR    Portal checkout path on main PC (default: /home/agilex/skydive_lunarbot_portal).
  -h, --help          Show this help message.
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    --no-start)
      START_SERVICES=0
      shift
      ;;
    --start)
      START_SERVICES=1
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
    --portal-dir)
      if [[ $# -lt 2 ]]; then
        echo "Error: --portal-dir requires a path argument" >&2
        exit 1
      fi
      PORTAL_DIR="$2"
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
  "${ROOT_DIR}/scripts/install_arms_and_cameras_service.sh" \
  "${ROOT_DIR}/scripts/install_nav_service.sh" \
  "${ROOT_DIR}/scripts/install_lift_service.sh" \
  "${PORTAL_SRC}/lunarbot-portal.service" \
  "${PORTAL_SRC}/run_portal_venv.sh"; do
  if [[ ! -f "${required}" ]]; then
    echo "Error: missing required deployment file: ${required}" >&2
    exit 1
  fi
done

run_cmd() {
  if [[ "${DRY_RUN}" -eq 1 ]]; then
    printf '[dry-run]'
    printf ' %q' "$@"
    printf '\n'
  else
    "$@"
  fi
}

confirm_start_all() {
  cat <<'WARN'

========================================================================
⚠️  安全警告 / SAFETY WARNING (Start All 5 Onboard Services)
========================================================================
立即启动全部 5 项服务将执行以下物理硬件动作：
  1. lunarbot-arms-can.service   : 停止 Wi-Fi 主从遥操服务并激活 can_left/can_right (1 Mbps)
  2. lunarbot-cameras.service    : 启动 3 路 RealSense D435i 对齐深度 ROS 2 节点
  3. lunarbot-lift.service       : 启动左右双 IDS850PRO 升降柱驱动
  4. lunarbot-lift-rezero.service: 若升降柱未回零，将自动【向下运行至机械下限位】
  5. lunarbot-portal.service     : 启动真机控制门户（:8100），连接 Navis/双臂/双柱/相机

请务必确认：
  - 双臂已处于安全姿态且周围无人员/障碍物；
  - 双升降柱行程下方无障碍物；
  - 物理急停开关处于随时可按状态。
========================================================================
WARN

  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "[dry-run] Would prompt for confirmation before starting all 5 services."
    return 0
  fi

  if [[ "${ASSUME_YES}" -eq 1 ]]; then
    echo "[install_all_services] --yes specified; proceeding to start all 5 services."
    return 0
  fi

  read -r -p "确认现场物理安全并立即启动全部 5 项服务？请输入 yes 继续 [y/N]: " ans
  case "${ans}" in
    y|Y|yes|YES)
      return 0
      ;;
    *)
      echo "[install_all_services] 已取消立即启动（转为 --no-start，仅安装并 enable 单元文件）。"
      START_SERVICES=0
      return 0
      ;;
  esac
}

if [[ "${START_SERVICES}" -eq 1 ]]; then
  confirm_start_all
fi

SUB_ARGS=()
[[ "${DRY_RUN}" -eq 1 ]] && SUB_ARGS+=("--dry-run")
[[ "${ENABLE_SERVICES}" -eq 0 ]] && SUB_ARGS+=("--no-enable")
if [[ "${START_SERVICES}" -eq 1 ]]; then
  SUB_ARGS+=("--start-now" "--yes")
fi

echo "[install_all_services] Step 1/4: Installing lunarbot-arms-can.service & lunarbot-cameras.service ..."
ROBOT_SSH="${ROBOT_SSH}" bash "${ROOT_DIR}/scripts/install_arms_and_cameras_service.sh" ${SUB_ARGS[@]+"${SUB_ARGS[@]}"}

echo ""
echo "[install_all_services] Step 2/4: Installing lunarbot-base-can, lunarbot-base-lidar, lunarbot-slam & lunarbot-nav2 ..."
ROBOT_SSH="${ROBOT_SSH}" PORTAL_DIR="${PORTAL_DIR}" bash "${ROOT_DIR}/scripts/install_nav_service.sh" ${SUB_ARGS[@]+"${SUB_ARGS[@]}"}

echo ""
echo "[install_all_services] Step 3/4: Installing lunarbot-lift.service & lunarbot-lift-rezero.service ..."
ROBOT_SSH="${ROBOT_SSH}" bash "${ROOT_DIR}/scripts/install_lift_service.sh" ${SUB_ARGS[@]+"${SUB_ARGS[@]}"}

echo ""
echo "[install_all_services] Step 4/4: Installing lunarbot-portal.service & enabling user linger ..."

build_portal_install_script() {
  cat <<EOF
set -euo pipefail
PORTAL_DIR=$(printf '%q' "${PORTAL_DIR}")
ENABLE_SERVICES=${ENABLE_SERVICES}
START_SERVICES=${START_SERVICES}

chmod +x "\${PORTAL_DIR}/deploy/portal/run_portal_venv.sh"

TMP_UNIT="\$(mktemp)"
trap 'rm -f "\${TMP_UNIT}"' EXIT
cp "\${PORTAL_DIR}/deploy/portal/lunarbot-portal.service" "\${TMP_UNIT}"
if [[ "\${PORTAL_DIR}" != "/home/agilex/skydive_lunarbot_portal" ]]; then
  sed -i "s|/home/agilex/skydive_lunarbot_portal|\${PORTAL_DIR}|g" "\${TMP_UNIT}"
fi

sudo install -m 0644 "\${TMP_UNIT}" /etc/systemd/system/lunarbot-portal.service
sudo systemctl daemon-reload
sudo loginctl enable-linger agilex 2>/dev/null || true

if [[ "\${ENABLE_SERVICES}" -eq 1 ]]; then
  sudo systemctl enable lunarbot-portal.service
fi

if [[ "\${START_SERVICES}" -eq 1 ]]; then
  sudo systemctl restart lunarbot-portal.service
fi
EOF
}

if [[ -n "${ROBOT_SSH}" ]]; then
  run_cmd ssh "${ROBOT_SSH}" "mkdir -p $(printf '%q' "${PORTAL_DIR}/deploy/portal")"
  run_cmd rsync -avz \
    "${PORTAL_SRC}/run_portal_venv.sh" \
    "${PORTAL_SRC}/lunarbot-portal.service" \
    "${ROBOT_SSH}:${PORTAL_DIR}/deploy/portal/"

  REMOTE_SCRIPT="$(build_portal_install_script)"
  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "[dry-run] ssh -t ${ROBOT_SSH} 'bash -euo pipefail -c <portal_install_script>'"
    printf '%s\n' "${REMOTE_SCRIPT}" | sed 's/^/  | /'
  else
    ssh -t "${ROBOT_SSH}" "bash -c $(printf '%q' "${REMOTE_SCRIPT}")"
  fi
else
  run_cmd mkdir -p "${PORTAL_DIR}/deploy/portal"
  if [[ "${PORTAL_SRC}/run_portal_venv.sh" != "${PORTAL_DIR}/deploy/portal/run_portal_venv.sh" ]]; then
    run_cmd install -m 0755 "${PORTAL_SRC}/run_portal_venv.sh" "${PORTAL_DIR}/deploy/portal/run_portal_venv.sh"
    run_cmd install -m 0644 "${PORTAL_SRC}/lunarbot-portal.service" "${PORTAL_DIR}/deploy/portal/lunarbot-portal.service"
  else
    run_cmd chmod +x "${PORTAL_DIR}/deploy/portal/run_portal_venv.sh"
  fi

  if [[ "${DRY_RUN}" -eq 1 ]]; then
    if [[ "${PORTAL_DIR}" != "/home/agilex/skydive_lunarbot_portal" ]]; then
      echo "[dry-run] rewrite /home/agilex/skydive_lunarbot_portal -> ${PORTAL_DIR} in lunarbot-portal.service"
    fi
    run_cmd sudo install -m 0644 "${PORTAL_DIR}/deploy/portal/lunarbot-portal.service" /etc/systemd/system/lunarbot-portal.service
    run_cmd sudo systemctl daemon-reload
    run_cmd sudo loginctl enable-linger agilex
    if [[ "${ENABLE_SERVICES}" -eq 1 ]]; then
      run_cmd sudo systemctl enable lunarbot-portal.service
    fi
    if [[ "${START_SERVICES}" -eq 1 ]]; then
      run_cmd sudo systemctl restart lunarbot-portal.service
    fi
  else
    TMP_UNIT="$(mktemp)"
    trap 'rm -f "${TMP_UNIT}"' EXIT
    cp "${PORTAL_DIR}/deploy/portal/lunarbot-portal.service" "${TMP_UNIT}"
    if [[ "${PORTAL_DIR}" != "/home/agilex/skydive_lunarbot_portal" ]]; then
      sed -i.bak "s|/home/agilex/skydive_lunarbot_portal|${PORTAL_DIR}|g" "${TMP_UNIT}"
      rm -f "${TMP_UNIT}.bak"
    fi
    sudo install -m 0644 "${TMP_UNIT}" /etc/systemd/system/lunarbot-portal.service
    sudo systemctl daemon-reload
    sudo loginctl enable-linger agilex 2>/dev/null || true
    if [[ "${ENABLE_SERVICES}" -eq 1 ]]; then
      sudo systemctl enable lunarbot-portal.service
    fi
    if [[ "${START_SERVICES}" -eq 1 ]]; then
      sudo systemctl restart lunarbot-portal.service
    fi
  fi
fi

cat <<EOF

[install_all_services] 完成（dry_run=${DRY_RUN}, enabled=${ENABLE_SERVICES}, started=${START_SERVICES}）。
已覆盖全部机载开机自启服务（8 项开机自启 + 1 项按需导航）：
  1. lunarbot-arms-can.service
  2. lunarbot-base-can.service
  3. lunarbot-base-lidar.service
  4. lunarbot-slam.service        (默认开机自启实时建图；lunarbot-nav2.service 已安装按需启用)
  5. lunarbot-cameras.service
  6. lunarbot-lift.service
  7. lunarbot-lift-rezero.service
  8. lunarbot-portal.service

现场确认安全后手动按序启动（主工控机 192.168.1.148）：
  sudo systemctl start lunarbot-arms-can.service lunarbot-cameras.service
  sudo systemctl start lunarbot-lift.service lunarbot-lift-rezero.service
  sudo systemctl start lunarbot-portal.service

查看状态与日志：
  sudo systemctl status lunarbot-arms-can.service lunarbot-cameras.service lunarbot-lift.service lunarbot-lift-rezero.service lunarbot-portal.service
  journalctl -u lunarbot-portal.service -f
EOF
