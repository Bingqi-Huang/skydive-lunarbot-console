#!/usr/bin/env bash
# Launch Skydive-LunarBot onboard robot_portal inside the system-site-packages venv
# (.venv-portal built on Ubuntu 22.04 system Python 3.10 so ROS 2 Humble rclpy,
# pyAgxArm 1.0.0, and FastAPI/Uvicorn coexist cleanly).
#
# Usage:
#   bash deploy/portal/run_portal_venv.sh [--dry-run]
set -euo pipefail

DRY_RUN=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    -h|--help)
      cat <<'EOF'
Usage: run_portal_venv.sh [--dry-run]

Environment overrides:
  PORTAL_DIR          Portal repository root (default: two levels above this script)
  ROS_DISTRO          ROS 2 distribution (default: humble)
  ROS_DOMAIN_ID       ROS 2 domain ID (default: 222)
  ROS_LOCALHOST_ONLY  ROS 2 localhost isolation (default: 1)
  LUNARBOT_BACKEND    Backend mode (default: real)
  LUNARBOT_CONFIG     Config YAML path (default: <PORTAL_DIR>/configs/lunarbot-mini.real.yaml)
  PORTAL_HOST         Bind host (default: 0.0.0.0)
  PORTAL_PORT         Bind port (default: 8100)
EOF
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 1
      ;;
  esac
done

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PORTAL_DIR="${PORTAL_DIR:-$(cd "${SCRIPT_DIR}/../.." && pwd)}"

ROS_DISTRO_NAME="${ROS_DISTRO:-humble}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-222}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
if [[ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" && -f "/etc/ros/fastdds_udp_only.xml" ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="/etc/ros/fastdds_udp_only.xml"
fi
export LUNARBOT_BACKEND="${LUNARBOT_BACKEND:-real}"
export LUNARBOT_CONFIG="${LUNARBOT_CONFIG:-${PORTAL_DIR}/configs/lunarbot-mini.real.yaml}"
export PORTAL_HOST="${PORTAL_HOST:-0.0.0.0}"
export PORTAL_PORT="${PORTAL_PORT:-8100}"
export PYTHONUNBUFFERED=1

# Ensure ~/.local/lib/python3.10/site-packages (where pyAgxArm 1.0.0 is installed) stays visible
unset PYTHONNOUSERSITE || true

VENV_PYTHON="${PORTAL_DIR}/.venv-portal/bin/python"
if [[ -x "${VENV_PYTHON}" ]]; then
  PYTHON_BIN="${VENV_PYTHON}"
elif [[ -x "/usr/bin/python3" ]]; then
  PYTHON_BIN="/usr/bin/python3"
else
  PYTHON_BIN="$(command -v python3 || echo /usr/bin/python3)"
fi

ROS_SETUP="/opt/ros/${ROS_DISTRO_NAME}/setup.bash"
AGILEX_SETUP="${HOME}/agilex_ws/install/setup.bash"
LIFT_SETUP="${HOME}/ids850pro_ws/install/local_setup.bash"

if [[ "${DRY_RUN}" -eq 1 ]]; then
  echo "[dry-run] PORTAL_DIR=${PORTAL_DIR}"
  echo "[dry-run] ROS_DOMAIN_ID=${ROS_DOMAIN_ID} ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY}"
  echo "[dry-run] LUNARBOT_BACKEND=${LUNARBOT_BACKEND}"
  echo "[dry-run] LUNARBOT_CONFIG=${LUNARBOT_CONFIG}"
  echo "[dry-run] PORTAL_HOST=${PORTAL_HOST} PORTAL_PORT=${PORTAL_PORT}"
  echo "[dry-run] source ${ROS_SETUP}"
  echo "[dry-run] source ${AGILEX_SETUP}"
  echo "[dry-run] source ${LIFT_SETUP}"
  echo "[dry-run] PYTHON_BIN=${PYTHON_BIN} (preferred: ${VENV_PYTHON}, fallback: /usr/bin/python3)"
  echo "[dry-run] cd ${PORTAL_DIR} && exec ${PYTHON_BIN} -m robot_portal.main"
  exit 0
fi

if [[ ! -f "${LUNARBOT_CONFIG}" ]]; then
  echo "[run_portal_venv] ERROR: config file not found: ${LUNARBOT_CONFIG}" >&2
  exit 1
fi

set +u
if [[ -f "${ROS_SETUP}" ]]; then
  # shellcheck disable=SC1090
  source "${ROS_SETUP}"
else
  echo "[run_portal_venv] WARNING: ${ROS_SETUP} not found; rclpy topics will be unavailable." >&2
fi
if [[ -f "${AGILEX_SETUP}" ]]; then
  # shellcheck disable=SC1090
  source "${AGILEX_SETUP}"
fi
if [[ -f "${LIFT_SETUP}" ]]; then
  # shellcheck disable=SC1090
  source "${LIFT_SETUP}"
fi
set -u

VENV_SITE=""
if [[ "${PYTHON_BIN}" == "${VENV_PYTHON}" ]]; then
  VENV_SITE="$("${PYTHON_BIN}" -c 'import sysconfig; print(sysconfig.get_path("purelib"))' 2>/dev/null || true)"
fi
if [[ -n "${VENV_SITE}" && -d "${VENV_SITE}" ]]; then
  export PYTHONPATH="${PORTAL_DIR}:${VENV_SITE}${PYTHONPATH:+:${PYTHONPATH}}"
else
  export PYTHONPATH="${PORTAL_DIR}${PYTHONPATH:+:${PYTHONPATH}}"
fi
USER_SITE="${HOME}/.local/lib/python3.10/site-packages"
if [[ -d "${USER_SITE}" && ":${PYTHONPATH}:" != *":${USER_SITE}:"* ]]; then
  export PYTHONPATH="${PYTHONPATH}:${USER_SITE}"
fi

cd "${PORTAL_DIR}"
echo "[run_portal_venv] Starting robot_portal -> http://${PORTAL_HOST}:${PORTAL_PORT} (backend=${LUNARBOT_BACKEND}, python=${PYTHON_BIN}, config=${LUNARBOT_CONFIG})"
exec "${PYTHON_BIN}" -m robot_portal.main
