#!/usr/bin/env bash
# Onboard Ubuntu launcher for robot_portal in real-robot mode.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

ROS_DISTRO_NAME="${ROS_DISTRO:-humble}"
if [[ -f "/opt/ros/${ROS_DISTRO_NAME}/setup.bash" ]]; then
  set +u
  # shellcheck disable=SC1090
  source "/opt/ros/${ROS_DISTRO_NAME}/setup.bash"
  set -u
elif [[ -f "/opt/ros/noetic/setup.bash" ]]; then
  set +u
  # shellcheck disable=SC1091
  source "/opt/ros/noetic/setup.bash"
  set -u
fi

export LUNARBOT_BACKEND=real
export PORTAL_HOST="${PORTAL_HOST:-0.0.0.0}"
export PORTAL_PORT="${PORTAL_PORT:-8100}"

echo "[run_real_portal] 启动机载真机 Portal -> http://${PORTAL_HOST}:${PORTAL_PORT} (backend=real)"
exec python3 -m robot_portal.main
