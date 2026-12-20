#!/usr/bin/env bash
# Headless Cartographer 2D SLAM launcher (publishes live /map and map -> odom TF).
set -euo pipefail

DRY_RUN=0
if [[ "${1:-}" == "--dry-run" ]]; then
  DRY_RUN=1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_DISTRO_NAME="${ROS_DISTRO:-humble}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-222}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
if [[ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" && -f "/etc/ros/fastdds_udp_only.xml" ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="/etc/ros/fastdds_udp_only.xml"
fi
export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
unset CONDA_PREFIX CONDA_DEFAULT_ENV || true

ROS_SETUP="/opt/ros/${ROS_DISTRO_NAME}/setup.bash"
AGILEX_SETUP="${HOME}/agilex_ws/install/setup.bash"
LUA_BASENAME="${CARTOGRAPHER_LUA:-lds_2d_lunarbot.lua}"
MAP_RESOLUTION="${MAP_RESOLUTION:-0.05}"
MAP_PUBLISH_SEC="${MAP_PUBLISH_SEC:-1.0}"

if [[ "$DRY_RUN" -eq 1 ]]; then
  echo "[dry-run] source ${ROS_SETUP} && source ${AGILEX_SETUP}"
  echo "[dry-run] cartographer_node -configuration_directory ${SCRIPT_DIR} -configuration_basename ${LUA_BASENAME}"
  echo "[dry-run] cartographer_occupancy_grid_node -resolution ${MAP_RESOLUTION} -publish_period_sec ${MAP_PUBLISH_SEC}"
  exit 0
fi

set +u
source "${ROS_SETUP}"
source "${AGILEX_SETUP}"
set -u

PIDS=()
cleanup() {
  for pid in "${PIDS[@]}"; do
    kill -INT "$pid" 2>/dev/null || true
  done
  sleep 1
  for pid in "${PIDS[@]}"; do
    kill -TERM "$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
}
trap cleanup INT TERM EXIT

ros2 run cartographer_ros cartographer_node \
  -configuration_directory "${SCRIPT_DIR}" \
  -configuration_basename "${LUA_BASENAME}" \
  --ros-args -p use_sim_time:=false &
PIDS+=($!)

ros2 run cartographer_ros cartographer_occupancy_grid_node \
  -resolution "${MAP_RESOLUTION}" \
  -publish_period_sec "${MAP_PUBLISH_SEC}" \
  --ros-args -p use_sim_time:=false &
PIDS+=($!)

wait -n "${PIDS[@]}"
