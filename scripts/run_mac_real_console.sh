#!/usr/bin/env bash
# Launch Mac-side Web Console (mac_console) connected to onboard real robot_portal
# on lunarbot-mini-pc (192.168.1.148:8100).
#
# Usage (run on Mac):
#   bash scripts/run_mac_real_console.sh [--dry-run] [--portal-host 192.168.1.148] [--portal-port 8100]
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

PORTAL_HOST="${PORTAL_HOST:-192.168.1.148}"
PORTAL_PORT="${PORTAL_PORT:-8100}"
MAC_CONSOLE_HOST="${MAC_CONSOLE_HOST:-127.0.0.1}"
MAC_CONSOLE_PORT="${MAC_CONSOLE_PORT:-8000}"
LUNARBOT_CONFIG="${LUNARBOT_CONFIG:-${ROOT_DIR}/configs/lunarbot-mini.real.yaml}"

DRY_RUN=0
SKIP_BUILD=0

usage() {
  cat <<'EOF'
Usage: run_mac_real_console.sh [OPTIONS]

Start mac_console locally on Mac pointed at the real onboard robot_portal
(default: 主工控机 192.168.1.148:8100).

Options:
  --portal-host HOST    Onboard robot_portal IP/hostname (default: 192.168.1.148)
  --portal-port PORT    Onboard robot_portal port (default: 8100)
  --console-host HOST   Local Mac console bind host (default: 127.0.0.1)
  --console-port PORT   Local Mac console bind port (default: 8000)
  --config PATH         Robot config YAML (default: configs/lunarbot-mini.real.yaml)
  --skip-build          Do not attempt to build web/ if web_dist is missing
  --dry-run             Print resolved environment and launch command without starting
  -h, --help            Show this help message
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --portal-host)
      PORTAL_HOST="$2"
      shift 2
      ;;
    --portal-port)
      PORTAL_PORT="$2"
      shift 2
      ;;
    --console-host)
      MAC_CONSOLE_HOST="$2"
      shift 2
      ;;
    --console-port)
      MAC_CONSOLE_PORT="$2"
      shift 2
      ;;
    --config)
      LUNARBOT_CONFIG="$2"
      shift 2
      ;;
    --skip-build)
      SKIP_BUILD=1
      shift
      ;;
    --dry-run)
      DRY_RUN=1
      shift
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

export PORTAL_HOST
export PORTAL_PORT
export MAC_CONSOLE_HOST
export MAC_CONSOLE_PORT
export LUNARBOT_CONFIG

if [[ -x "${ROOT_DIR}/.venv/bin/python" ]]; then
  PY_RUN=("${ROOT_DIR}/.venv/bin/python")
elif command -v uv >/dev/null 2>&1; then
  PY_RUN=(uv run python)
else
  PY_RUN=(python3)
fi

WEB_INDEX="${ROOT_DIR}/mac_console/web_dist/index.html"
CONSOLE_URL="http://${MAC_CONSOLE_HOST}:${MAC_CONSOLE_PORT}"
PORTAL_URL="http://${PORTAL_HOST}:${PORTAL_PORT}"

if [[ "${DRY_RUN}" -eq 1 ]]; then
  echo "[dry-run] LUNARBOT_CONFIG=${LUNARBOT_CONFIG}"
  echo "[dry-run] PORTAL_HOST=${PORTAL_HOST} PORTAL_PORT=${PORTAL_PORT} (${PORTAL_URL})"
  echo "[dry-run] MAC_CONSOLE_HOST=${MAC_CONSOLE_HOST} MAC_CONSOLE_PORT=${MAC_CONSOLE_PORT}"
  if [[ "${SKIP_BUILD}" -eq 0 && ! -f "${WEB_INDEX}" ]]; then
    echo "[dry-run] (cd ${ROOT_DIR}/web && npm install && npm run build)"
  else
    echo "[dry-run] Frontend bundle check: ${WEB_INDEX} (skip_build=${SKIP_BUILD})"
  fi
  echo "[dry-run] Browser URL: ${CONSOLE_URL}"
  printf '[dry-run] cd %q && exec' "${ROOT_DIR}"
  printf ' %q' "${PY_RUN[@]}" -m mac_console.main
  printf '\n'
  exit 0
fi

cd "${ROOT_DIR}"

if [[ ! -f "${LUNARBOT_CONFIG}" ]]; then
  echo "[run_mac_real_console] ERROR: config not found: ${LUNARBOT_CONFIG}" >&2
  exit 1
fi

if [[ "${SKIP_BUILD}" -eq 0 && ! -f "${WEB_INDEX}" ]]; then
  echo "[run_mac_real_console] 未检测到前端构建产物，正在构建 web/ ..."
  (cd "${ROOT_DIR}/web" && npm install && npm run build)
fi

echo "[run_mac_real_console] 目标机载 Portal -> ${PORTAL_URL}"
echo "[run_mac_real_console] 启动 Mac 真机控制台 -> ${CONSOLE_URL}"
echo "[run_mac_real_console] 浏览器打开: ${CONSOLE_URL} (Ctrl+C 退出)"
exec "${PY_RUN[@]}" -m mac_console.main
