#!/usr/bin/env bash
# Onboard Ubuntu launcher for robot_portal in real-robot mode.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

ROS_DISTRO_NAME="${ROS_DISTRO:-humble}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-222}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"

if [[ -f "/opt/ros/${ROS_DISTRO_NAME}/setup.bash" ]]; then
  set +u
  # shellcheck disable=SC1090
  source "/opt/ros/${ROS_DISTRO_NAME}/setup.bash"
  if [[ -f "$HOME/agilex_ws/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "$HOME/agilex_ws/install/setup.bash"
  fi
  if [[ -f "$HOME/ids850pro_ws/install/local_setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "$HOME/ids850pro_ws/install/local_setup.bash"
  fi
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
