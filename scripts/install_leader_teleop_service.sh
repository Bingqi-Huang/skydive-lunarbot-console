#!/usr/bin/env bash
# Idempotent installer for boot auto-start leader CAN + UDP sender services on the Leader Teleop PC (192.168.1.149).
#
# Usage:
#   LEADER_SSH=lunarbot-leader bash scripts/install_leader_teleop_service.sh [--dry-run] [--no-start]
set -euo pipefail

LEADER_SSH="${LEADER_SSH:-lunarbot-leader}"
TARGET_HOST="${TARGET_HOST:-192.168.1.148}"
DRY_RUN=0
NO_START=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    --no-start)
      NO_START=1
      shift
      ;;
    -h|--help)
      echo "Usage: LEADER_SSH=lunarbot-leader bash scripts/install_leader_teleop_service.sh [--dry-run] [--no-start]"
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 1
      ;;
  esac
done

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REMOTE_DIR="/home/agilex/lunarbot_leader_teleop_service"

if [[ "$DRY_RUN" -eq 1 ]]; then
  echo "[dry-run] Would sync deploy/teleop/* -> ${LEADER_SSH}:${REMOTE_DIR}/"
  echo "[dry-run] Would install udev rule + lunarbot-leader-can.service + lunarbot-leader-tx@{left,right}.service (TARGET_HOST=${TARGET_HOST})"
  exit 0
fi

ssh "$LEADER_SSH" "mkdir -p '$REMOTE_DIR'"
rsync -avz \
  "$ROOT_DIR/deploy/teleop/setup_leader_can.sh" \
  "$ROOT_DIR/deploy/teleop/run_leader_tx.sh" \
  "$ROOT_DIR/deploy/teleop/99-lunarbot-leader-can-usb.rules" \
  "$ROOT_DIR/deploy/teleop/lunarbot-leader-can.service" \
  "$ROOT_DIR/deploy/teleop/lunarbot-leader-tx@.service" \
  "$LEADER_SSH:$REMOTE_DIR/"

ssh -t "$LEADER_SSH" "
set -euo pipefail
chmod +x '$REMOTE_DIR/setup_leader_can.sh' '$REMOTE_DIR/run_leader_tx.sh'
# Stop any legacy user-level piper-*-leader units so we never double-send UDP frames
systemctl --user stop piper-left-leader piper-right-leader 2>/dev/null || true
sudo install -m 0644 '$REMOTE_DIR/99-lunarbot-leader-can-usb.rules' /etc/udev/rules.d/99-lunarbot-leader-can-usb.rules
sudo install -m 0644 '$REMOTE_DIR/lunarbot-leader-can.service' /etc/systemd/system/lunarbot-leader-can.service
sudo install -m 0644 '$REMOTE_DIR/lunarbot-leader-tx@.service' /etc/systemd/system/lunarbot-leader-tx@.service
printf 'TARGET_HOST=%s\nLEFT_UDP_PORT=50050\nRIGHT_UDP_PORT=50051\n' '$TARGET_HOST' | sudo tee /etc/default/lunarbot-leader-teleop >/dev/null
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb || true
sudo systemctl daemon-reload
sudo systemctl enable lunarbot-leader-can.service lunarbot-leader-tx@left.service lunarbot-leader-tx@right.service
if [[ '$NO_START' -eq 0 ]]; then
  sudo systemctl restart lunarbot-leader-can.service
  sudo systemctl restart lunarbot-leader-tx@left.service lunarbot-leader-tx@right.service
  sleep 1
  systemctl status lunarbot-leader-can.service lunarbot-leader-tx@left.service lunarbot-leader-tx@right.service --no-pager -l
fi
"
