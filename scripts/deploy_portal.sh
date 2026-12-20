#!/usr/bin/env bash
# Phase 2 helper: sync shared/ + robot_portal/ + configs/ to the onboard Ubuntu PC via rsync + SSH.
# Usage: ROBOT_SSH="agilex@192.168.10.2" bash scripts/deploy_portal.sh
set -euo pipefail

ROBOT_SSH="${ROBOT_SSH:-}"
REMOTE_DIR="${REMOTE_DIR:-~/skydive_lunarbot_portal}"

if [[ -z "$ROBOT_SSH" ]]; then
  echo "Usage: ROBOT_SSH='user@192.168.10.2' bash scripts/deploy_portal.sh"
  exit 1
fi

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
rsync -avz --delete \
  --exclude '__pycache__' --exclude '.venv' --exclude '*.pyc' \
  "$ROOT_DIR/shared" "$ROOT_DIR/robot_portal" "$ROOT_DIR/configs" "$ROOT_DIR/scripts" "$ROOT_DIR/deploy" "$ROOT_DIR/pyproject.toml" \
  "$ROBOT_SSH:$REMOTE_DIR/"

echo "[deploy_portal] 同步完成。可在机载端执行："
echo "  ssh $ROBOT_SSH 'cd $REMOTE_DIR && bash scripts/run_real_portal.sh'"
