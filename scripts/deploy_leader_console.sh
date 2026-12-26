#!/usr/bin/env bash
# Deploy Skydive-LunarBot Web Console (mac_console + compiled web_dist + venv + systemd + desktop icons)
# onto the Leader Teleoperation PC (192.168.1.149).
#
# Usage:
#   LEADER_SSH=lunarbot-leader bash scripts/deploy_leader_console.sh [--no-start] [--skip-venv] [--sync-data]
set -euo pipefail

LEADER_SSH="${LEADER_SSH:-lunarbot-leader}"
REMOTE_DIR="${REMOTE_DIR:-/home/agilex/skydive_lunarbot_console}"
PORTAL_HOST="${PORTAL_HOST:-192.168.1.148}"
PORTAL_PORT="${PORTAL_PORT:-8100}"
CONSOLE_HOST="${CONSOLE_HOST:-0.0.0.0}"
CONSOLE_PORT="${CONSOLE_PORT:-8000}"
NO_START=0
SKIP_VENV=0
SYNC_DATA=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --no-start)
      NO_START=1
      shift
      ;;
    --skip-venv)
      SKIP_VENV=1
      shift
      ;;
    --sync-data)
      SYNC_DATA=1
      shift
      ;;
    -h|--help)
      cat <<'EOF'
Usage: LEADER_SSH=lunarbot-leader bash scripts/deploy_leader_console.sh [OPTIONS]

Options:
  --no-start   Install & verify everything without starting lunarbot-console.service
  --skip-venv  Skip venv creation / pip install (fast code & web_dist update only)
  --sync-data  Sync local mac_console/data (landmarks/maps) with --ignore-existing
EOF
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 1
      ;;
  esac
done

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [[ ! -f "${ROOT_DIR}/mac_console/web_dist/index.html" ]]; then
  echo "[deploy_leader_console] ERROR: ${ROOT_DIR}/mac_console/web_dist/index.html not found. Run 'cd web && npm run build' first." >&2
  exit 1
fi

echo "[deploy_leader_console] Syncing code + compiled web_dist -> ${LEADER_SSH}:${REMOTE_DIR}/"
ssh "${LEADER_SSH}" "mkdir -p '${REMOTE_DIR}' '${REMOTE_DIR}/deploy' '${REMOTE_DIR}/mac_console/data'"

rsync -avz --delete \
  --exclude '__pycache__' --exclude '*.pyc' --exclude '.DS_Store' --exclude '.venv' --exclude '.venv-console' \
  --exclude 'data/' \
  "${ROOT_DIR}/mac_console/" "${LEADER_SSH}:${REMOTE_DIR}/mac_console/"

rsync -avz --delete \
  --exclude '__pycache__' --exclude '*.pyc' \
  "${ROOT_DIR}/shared" "${ROOT_DIR}/robot_portal" "${ROOT_DIR}/configs" "${ROOT_DIR}/pyproject.toml" \
  "${LEADER_SSH}:${REMOTE_DIR}/"

rsync -avz --delete \
  "${ROOT_DIR}/deploy/console" "${LEADER_SSH}:${REMOTE_DIR}/deploy/"

if [[ "${SYNC_DATA}" -eq 1 && -d "${ROOT_DIR}/mac_console/data" ]]; then
  echo "[deploy_leader_console] Syncing mac_console/data (preserving any existing remote files)..."
  rsync -avz --ignore-existing \
    "${ROOT_DIR}/mac_console/data/" "${LEADER_SSH}:${REMOTE_DIR}/mac_console/data/"
fi

if [[ "${SKIP_VENV}" -eq 0 ]]; then
  if [[ -d "${ROOT_DIR}/wheelhouse" ]]; then
    echo "[deploy_leader_console] Syncing wheelhouse -> ${LEADER_SSH}:${REMOTE_DIR}/wheelhouse/"
    rsync -avz "${ROOT_DIR}/wheelhouse/" "${LEADER_SSH}:${REMOTE_DIR}/wheelhouse/"
  fi

  echo "[deploy_leader_console] Provisioning Python venv (${REMOTE_DIR}/.venv-console)..."
  ssh "${LEADER_SSH}" bash -s -- "${REMOTE_DIR}" <<'REMOTE_VENV'
set -euo pipefail
REMOTE_DIR="$1"
VENV="${REMOTE_DIR}/.venv-console"
if [[ ! -x "${VENV}/bin/pip" ]]; then
  rm -rf "${VENV}"
  if ! python3 -m venv --system-site-packages "${VENV}" 2>/dev/null; then
    rm -rf "${VENV}"
    python3 -m venv --system-site-packages --without-pip "${VENV}"
  fi
fi
if [[ -x "${VENV}/bin/pip" ]]; then
  PIP_ARGS=("${VENV}/bin/pip" install)
else
  SITE_PKG=$("${VENV}/bin/python" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')
  PIP_ARGS=(python3 -m pip install --upgrade --target "${SITE_PKG}")
fi
if [[ -d "${REMOTE_DIR}/wheelhouse" ]]; then
  "${PIP_ARGS[@]}" --no-index --find-links "${REMOTE_DIR}/wheelhouse" \
    fastapi uvicorn httpx websockets pydantic pyyaml python-multipart numpy opencv-python-headless
else
  "${PIP_ARGS[@]}" fastapi 'uvicorn[standard]' httpx websockets pydantic pyyaml python-multipart numpy opencv-python-headless
fi
if ! "${VENV}/bin/python" -c 'import scipy' 2>/dev/null; then
  "${PIP_ARGS[@]}" 'scipy<1.15'
fi
REMOTE_VENV
fi

echo "[deploy_leader_console] Installing systemd unit, sudoers helper, and Desktop shortcuts..."
if [[ -n "${LEADER_SUDO_PASS:-}" ]]; then
  ssh "${LEADER_SSH}" bash -s -- "${REMOTE_DIR}" "${PORTAL_HOST}" "${PORTAL_PORT}" "${CONSOLE_HOST}" "${CONSOLE_PORT}" "${NO_START}" <<REMOTE_SUDO
set -euo pipefail
printf '%s\n' '${LEADER_SUDO_PASS}' | sudo -S -p '' -v
REMOTE_DIR="\$1"; PORTAL_HOST="\$2"; PORTAL_PORT="\$3"; CONSOLE_HOST="\$4"; CONSOLE_PORT="\$5"; NO_START="\$6"
chmod +x \
  "\${REMOTE_DIR}/deploy/console/run_console_venv.sh" \
  "\${REMOTE_DIR}/deploy/console/lunarbot-console-open.sh" \
  "\${REMOTE_DIR}/deploy/console/lunarbot-console-stop.sh"
sudo install -m 0644 "\${REMOTE_DIR}/deploy/console/lunarbot-console.service" /etc/systemd/system/lunarbot-console.service
printf 'PORTAL_HOST=%s\nPORTAL_PORT=%s\nMAC_CONSOLE_HOST=%s\nMAC_CONSOLE_PORT=%s\n' \
  "\${PORTAL_HOST}" "\${PORTAL_PORT}" "\${CONSOLE_HOST}" "\${CONSOLE_PORT}" \
  | sudo tee /etc/default/lunarbot-console >/dev/null
printf 'agilex ALL=(root) NOPASSWD: /bin/systemctl start lunarbot-console.service, /bin/systemctl stop lunarbot-console.service, /bin/systemctl restart lunarbot-console.service, /bin/systemctl status lunarbot-console.service, /usr/bin/systemctl start lunarbot-console.service, /usr/bin/systemctl stop lunarbot-console.service, /usr/bin/systemctl restart lunarbot-console.service, /usr/bin/systemctl status lunarbot-console.service\n' \
  | sudo tee /etc/sudoers.d/lunarbot-console-ctl >/dev/null
sudo chmod 0440 /etc/sudoers.d/lunarbot-console-ctl
sudo visudo -cf /etc/sudoers.d/lunarbot-console-ctl
sudo systemctl daemon-reload
if [[ "\${NO_START}" -eq 0 ]]; then
  sudo systemctl enable lunarbot-console.service
  sudo systemctl restart lunarbot-console.service
else
  echo '[deploy_leader_console] --no-start specified: service installed and ready (not started).'
fi
REMOTE_SUDO
else
  ssh -t "${LEADER_SSH}" "
set -euo pipefail
chmod +x \
  '${REMOTE_DIR}/deploy/console/run_console_venv.sh' \
  '${REMOTE_DIR}/deploy/console/lunarbot-console-open.sh' \
  '${REMOTE_DIR}/deploy/console/lunarbot-console-stop.sh'
sudo install -m 0644 '${REMOTE_DIR}/deploy/console/lunarbot-console.service' /etc/systemd/system/lunarbot-console.service
printf 'PORTAL_HOST=%s\nPORTAL_PORT=%s\nMAC_CONSOLE_HOST=%s\nMAC_CONSOLE_PORT=%s\n' \
  '${PORTAL_HOST}' '${PORTAL_PORT}' '${CONSOLE_HOST}' '${CONSOLE_PORT}' \
  | sudo tee /etc/default/lunarbot-console >/dev/null
printf 'agilex ALL=(root) NOPASSWD: /bin/systemctl start lunarbot-console.service, /bin/systemctl stop lunarbot-console.service, /bin/systemctl restart lunarbot-console.service, /bin/systemctl status lunarbot-console.service, /usr/bin/systemctl start lunarbot-console.service, /usr/bin/systemctl stop lunarbot-console.service, /usr/bin/systemctl restart lunarbot-console.service, /usr/bin/systemctl status lunarbot-console.service\n' \
  | sudo tee /etc/sudoers.d/lunarbot-console-ctl >/dev/null
sudo chmod 0440 /etc/sudoers.d/lunarbot-console-ctl
sudo visudo -cf /etc/sudoers.d/lunarbot-console-ctl
sudo systemctl daemon-reload
if [[ '${NO_START}' -eq 0 ]]; then
  sudo systemctl enable lunarbot-console.service
  sudo systemctl restart lunarbot-console.service
else
  echo '[deploy_leader_console] --no-start specified: service installed and ready (not started).'
fi
"
fi

ssh "${LEADER_SSH}" bash -s -- "${REMOTE_DIR}" "${NO_START}" <<'REMOTE_DESKTOP'
set -euo pipefail
REMOTE_DIR="$1"
NO_START="$2"
cat > "$HOME/Desktop/LunarBot-Web控制台.desktop" <<'DESKTOP'
[Desktop Entry]
Type=Application
Name=LunarBot Web 控制台
Comment=启动并打开 LunarBot 真机 Web 控制台 (127.0.0.1:8000)
Exec=/home/agilex/skydive_lunarbot_console/deploy/console/lunarbot-console-open.sh
Icon=applications-internet
Terminal=false
Categories=Utility;
DESKTOP

cat > "$HOME/Desktop/LunarBot-停止控制台.desktop" <<'DESKTOP'
[Desktop Entry]
Type=Application
Name=LunarBot 停止控制台
Comment=停止本机 lunarbot-console.service
Exec=/home/agilex/skydive_lunarbot_console/deploy/console/lunarbot-console-stop.sh
Icon=process-stop
Terminal=true
Categories=Utility;
DESKTOP

chmod +x "$HOME/Desktop/LunarBot-Web控制台.desktop" "$HOME/Desktop/LunarBot-停止控制台.desktop"
if command -v gio >/dev/null 2>&1; then
  gio set "$HOME/Desktop/LunarBot-Web控制台.desktop" metadata::trusted true 2>/dev/null || true
  gio set "$HOME/Desktop/LunarBot-停止控制台.desktop" metadata::trusted true 2>/dev/null || true
fi

if [[ "${NO_START}" -eq 0 ]]; then
  sleep 2
  systemctl status lunarbot-console.service --no-pager -l | head -n 25
fi

# Zero-side-effect import & frontend bundle self-check
cd "${REMOTE_DIR}"
"${REMOTE_DIR}/.venv-console/bin/python" -c '
import mac_console.main, mac_console.navis_camera, shared.protocol
from pathlib import Path
idx = Path("mac_console/web_dist/index.html")
assert idx.is_file(), "web_dist/index.html missing"
print("LEADER_CONSOLE_SELF_CHECK_OK:", len(idx.read_text()), "bytes")
'
REMOTE_DESKTOP
