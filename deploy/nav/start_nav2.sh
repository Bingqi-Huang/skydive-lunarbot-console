#!/usr/bin/env bash
# Headless Nav2 autonomous navigation stack (AMCL + map_server + planner + controller).
# Mutually exclusive with lunarbot-slam.service.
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
NAV2_PARAMS="${NAV2_PARAMS_FILE:-${SCRIPT_DIR}/nav2_lunarbot.yaml}"
DEFAULT_MAP="${HOME}/lunarbot_maps/default.yaml"
FALLBACK_MAP="${HOME}/agilex_ws/src/ranger_ros2/ranger_bringup/map/map.yaml"
MAP_YAML="${LUNARBOT_MAP_YAML:-}"
if [[ -z "${MAP_YAML}" ]]; then
  if [[ -f "${DEFAULT_MAP}" ]]; then
    MAP_YAML="${DEFAULT_MAP}"
  else
    MAP_YAML="${FALLBACK_MAP}"
  fi
fi

if [[ "$DRY_RUN" -eq 1 ]]; then
  echo "[dry-run] source ${ROS_SETUP} && source ${AGILEX_SETUP}"
  echo "[dry-run] exec ros2 launch nav2_bringup bringup_launch.py use_sim_time:=false map:=${MAP_YAML} params_file:=${NAV2_PARAMS}"
  exit 0
fi

if [[ ! -f "${MAP_YAML}" ]]; then
  echo "[start_nav2] ERROR: Map YAML not found: ${MAP_YAML}. Save a map first via deploy/nav/save_map.sh." >&2
  exit 1
fi

set +u
source "${ROS_SETUP}"
source "${AGILEX_SETUP}"
set -u

exec ros2 launch nav2_bringup bringup_launch.py \
  use_sim_time:=false \
  "map:=${MAP_YAML}" \
  "params_file:=${NAV2_PARAMS}"
