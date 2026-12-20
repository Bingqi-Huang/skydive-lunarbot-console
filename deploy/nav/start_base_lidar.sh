#!/usr/bin/env bash
# Headless launcher for LunarBot chassis (Ranger Mini 3.0) + RS-Helios 16P LiDAR + 360-deg /scan + /odom.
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
export BASE_CAN_IFACE="${BASE_CAN_IFACE:-can0}"
export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
unset CONDA_PREFIX CONDA_DEFAULT_ENV || true

ROS_SETUP="/opt/ros/${ROS_DISTRO_NAME}/setup.bash"
AGILEX_SETUP="${HOME}/agilex_ws/install/setup.bash"
LAUNCH_FILE="${SCRIPT_DIR}/base_lidar.launch.py"

if [[ "$DRY_RUN" -eq 1 ]]; then
  echo "[dry-run] source ${ROS_SETUP} && source ${AGILEX_SETUP}"
  echo "[dry-run] ROS_DOMAIN_ID=${ROS_DOMAIN_ID} ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY} BASE_CAN_IFACE=${BASE_CAN_IFACE}"
  echo "[dry-run] exec ros2 launch ${LAUNCH_FILE} port_name:=${BASE_CAN_IFACE}"
  exit 0
fi

set +u
source "${ROS_SETUP}"
source "${AGILEX_SETUP}"
set -u

exec ros2 launch "${LAUNCH_FILE}" "port_name:=${BASE_CAN_IFACE}"
