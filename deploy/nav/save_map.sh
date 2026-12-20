#!/usr/bin/env bash
# Save the live Cartographer /map OccupancyGrid to ~/lunarbot_maps/<name>.{pgm,yaml}.
# Usage: bash deploy/nav/save_map.sh [map_name]
set -euo pipefail

MAP_NAME="${1:-default}"
MAP_DIR="${LUNARBOT_MAP_DIR:-${HOME}/lunarbot_maps}"
ROS_DISTRO_NAME="${ROS_DISTRO:-humble}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-222}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
if [[ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" && -f "/etc/ros/fastdds_udp_only.xml" ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="/etc/ros/fastdds_udp_only.xml"
fi
export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
unset CONDA_PREFIX CONDA_DEFAULT_ENV || true

mkdir -p "${MAP_DIR}"
set +u
source "/opt/ros/${ROS_DISTRO_NAME}/setup.bash"
set -u

OUT_PREFIX="${MAP_DIR}/${MAP_NAME}"
echo "[save_map] Saving /map -> ${OUT_PREFIX}.{pgm,yaml} ..."
ros2 run nav2_map_server map_saver_cli -f "${OUT_PREFIX}"
echo "[save_map] Saved: ${OUT_PREFIX}.yaml"
echo "[save_map] To switch from SLAM to Nav2 on this map:"
echo "  echo 'LUNARBOT_MAP_YAML=${OUT_PREFIX}.yaml' | sudo tee /etc/default/lunarbot-nav"
echo "  sudo systemctl start lunarbot-nav2.service"
