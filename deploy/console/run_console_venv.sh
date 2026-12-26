#!/usr/bin/env bash
# Launch Skydive-LunarBot Web Console (mac_console) inside its dedicated venv on the Leader PC (192.168.1.149).
set -euo pipefail

CONSOLE_DIR="${CONSOLE_DIR:-/home/agilex/skydive_lunarbot_console}"
VENV_PY="${CONSOLE_DIR}/.venv-console/bin/python"

if [[ -f /etc/default/lunarbot-console ]]; then
  # shellcheck disable=SC1091
  source /etc/default/lunarbot-console
fi

export PORTAL_HOST="${PORTAL_HOST:-192.168.1.148}"
export PORTAL_PORT="${PORTAL_PORT:-8100}"
export MAC_CONSOLE_HOST="${MAC_CONSOLE_HOST:-0.0.0.0}"
export MAC_CONSOLE_PORT="${MAC_CONSOLE_PORT:-8000}"
export LUNARBOT_CONFIG="${LUNARBOT_CONFIG:-${CONSOLE_DIR}/configs/lunarbot-mini.real.yaml}"
export PYTHONUNBUFFERED=1

cd "${CONSOLE_DIR}"

if [[ ! -x "${VENV_PY}" ]]; then
  echo "[run_console_venv] ERROR: venv python not found at ${VENV_PY}" >&2
  exit 1
fi

if [[ ! -f "${CONSOLE_DIR}/mac_console/web_dist/index.html" ]]; then
  echo "[run_console_venv] ERROR: compiled frontend bundle missing at ${CONSOLE_DIR}/mac_console/web_dist/index.html" >&2
  exit 1
fi

echo "[run_console_venv] Portal=${PORTAL_HOST}:${PORTAL_PORT} Listen=${MAC_CONSOLE_HOST}:${MAC_CONSOLE_PORT}"
exec "${VENV_PY}" -m mac_console.main
