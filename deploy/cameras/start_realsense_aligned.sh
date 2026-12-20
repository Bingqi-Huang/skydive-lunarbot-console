#!/usr/bin/env bash
# Launch all 3 Intel RealSense D435i cameras on lunarbot-mini-pc with color-aligned depth.
#
# Publishes:
#   Front scene (263422073395): /camera_f/color/image_raw, /camera_f/aligned_depth_to_color/image_raw
#   Left wrist  (261722071977): /camera_l/color/image_raw, /camera_l/aligned_depth_to_color/image_raw
#   Right wrist (263422076564): /camera_r/color/image_raw, /camera_r/aligned_depth_to_color/image_raw
#
# Wrist cameras use 848x480@15 (16:9 wide FOV) and front uses 1280x720@15 with 640x480@15
# aligned depth so all 3 D435i cameras share the onboard cascaded USB 3.0 hub reliably on cold boot.
#
# Usage:
#   bash start_realsense_aligned.sh [--dry-run]
set -euo pipefail

DRY_RUN=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    -h|--help)
      cat <<'EOF'
Usage: start_realsense_aligned.sh [--dry-run]

Environment overrides:
  ROS_DISTRO          (default: humble)
  ROS_DOMAIN_ID       (default: 222)
  ROS_LOCALHOST_ONLY  (default: 1)
  FRONT_SERIAL        (default: _263422073395)
  LEFT_SERIAL         (default: _261722071977)
  RIGHT_SERIAL        (default: _263422076564)
  FRONT_COLOR_PROFILE (default: 1280x720x15)
  WRIST_COLOR_PROFILE (default: 848x480x15)
  DEPTH_PROFILE       (default: 640x480x15)
  INITIAL_RESET            (default: false)
  STAGGER_SEC              (default: 2; extra settle after previous camera publishes)
  CAMERA_READY_TIMEOUT_SEC (default: 15; max wait per camera before starting next)
EOF
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 1
      ;;
  esac
done

ROS_DISTRO_NAME="${ROS_DISTRO:-humble}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-222}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
if [[ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" && -f "/etc/ros/fastdds_udp_only.xml" ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="/etc/ros/fastdds_udp_only.xml"
fi

FRONT_SERIAL="${FRONT_SERIAL:-_263422073395}"
LEFT_SERIAL="${LEFT_SERIAL:-_261722071977}"
RIGHT_SERIAL="${RIGHT_SERIAL:-_263422076564}"

FRONT_COLOR_PROFILE="${FRONT_COLOR_PROFILE:-1280x720x15}"
WRIST_COLOR_PROFILE="${WRIST_COLOR_PROFILE:-848x480x15}"
DEPTH_PROFILE="${DEPTH_PROFILE:-640x480x15}"
INITIAL_RESET="${INITIAL_RESET:-false}"
STAGGER_SEC="${STAGGER_SEC:-2}"
CAMERA_READY_TIMEOUT_SEC="${CAMERA_READY_TIMEOUT_SEC:-15}"

if [[ "$DRY_RUN" -eq 0 ]]; then
  if [[ -f "/opt/ros/${ROS_DISTRO_NAME}/setup.bash" ]]; then
    set +u
    # shellcheck disable=SC1090
    source "/opt/ros/${ROS_DISTRO_NAME}/setup.bash"
    if [[ -f "$HOME/camera_ros/install/setup.bash" ]]; then
      # shellcheck disable=SC1091
      source "$HOME/camera_ros/install/setup.bash"
    elif [[ -f "$HOME/agilex_ws/install/setup.bash" ]]; then
      # shellcheck disable=SC1091
      source "$HOME/agilex_ws/install/setup.bash"
    fi
    set -u
  else
    echo "[start_realsense_aligned] ERROR: /opt/ros/${ROS_DISTRO_NAME}/setup.bash not found." >&2
    exit 1
  fi
fi

PIDS=()
cleanup() {
  if [[ "${#PIDS[@]}" -eq 0 ]]; then
    return 0
  fi
  echo "[start_realsense_aligned] Shutting down RealSense camera nodes..."
  for pid in "${PIDS[@]}"; do
    if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
      kill -INT "$pid" 2>/dev/null || true
    fi
  done
  wait 2>/dev/null || true
}
trap cleanup SIGINT SIGTERM EXIT

launch_cam() {
  local cam_name="$1"
  local serial_no="$2"
  local color_profile="$3"

  local -a cmd=(
    ros2 launch realsense2_camera rs_launch.py
    "camera_namespace:=/"
    "camera_name:=${cam_name}"
    "serial_no:=${serial_no}"
    "initial_reset:=${INITIAL_RESET}"
    "align_depth.enable:=true"
    "enable_color:=true"
    "enable_depth:=true"
    "rgb_camera.color_profile:=${color_profile}"
    "depth_module.depth_profile:=${DEPTH_PROFILE}"
    "pointcloud.enable:=false"
    "enable_infra1:=false"
    "enable_infra2:=false"
    "enable_gyro:=false"
    "enable_accel:=false"
    "enable_sync:=false"
  )

  if [[ "$DRY_RUN" -eq 1 ]]; then
    printf '[dry-run]'
    printf ' %q' "${cmd[@]}"
    printf '\n'
    return 0
  fi

  echo "[start_realsense_aligned] Launching ${cam_name} (serial=${serial_no}, color=${color_profile}, depth=${DEPTH_PROFILE}, align_depth=true)"
  "${cmd[@]}" &
  PIDS+=("$!")
}

if [[ "$DRY_RUN" -eq 0 ]] && command -v lsusb >/dev/null 2>&1; then
  # Wait up to 12s on cold boot for all 3 RealSense D435i USB devices behind cascaded hubs to settle
  for _ in $(seq 1 12); do
    CAM_COUNT=$(lsusb 2>/dev/null | grep -ci '8086:0b3a' || true)
    if [[ "$CAM_COUNT" -ge 3 ]]; then
      break
    fi
    sleep 1
  done
  sleep 2
fi

wait_for_camera_ready() {
  local cam_name="$1"
  local topic="/${cam_name}/aligned_depth_to_color/image_raw"
  local waited=0

  # Serialize RealSense USB UVC enumeration: wait until the previous camera finishes opening
  # its streams and advertises its aligned-depth publisher before the next librealsense node probes USB.
  while [[ "$waited" -lt "$CAMERA_READY_TIMEOUT_SEC" ]]; do
    if ros2 topic info "$topic" 2>/dev/null | grep -qE 'Publisher count: [1-9]'; then
      echo "[start_realsense_aligned] ${cam_name} ready (${topic} publishing after ${waited}s)"
      break
    fi
    sleep 1
    waited=$((waited + 1))
  done

  if [[ "$waited" -ge "$CAMERA_READY_TIMEOUT_SEC" ]]; then
    echo "[start_realsense_aligned] WARNING: ${cam_name} did not advertise ${topic} within ${CAMERA_READY_TIMEOUT_SEC}s; continuing to next camera." >&2
  fi

  if [[ "$STAGGER_SEC" -gt 0 ]]; then
    sleep "$STAGGER_SEC"
  fi
}

launch_cam "camera_f" "$FRONT_SERIAL" "$FRONT_COLOR_PROFILE"
if [[ "$DRY_RUN" -eq 0 ]]; then
  wait_for_camera_ready "camera_f"
fi
launch_cam "camera_l" "$LEFT_SERIAL" "$WRIST_COLOR_PROFILE"
if [[ "$DRY_RUN" -eq 0 ]]; then
  wait_for_camera_ready "camera_l"
fi
launch_cam "camera_r" "$RIGHT_SERIAL" "$WRIST_COLOR_PROFILE"

if [[ "$DRY_RUN" -eq 1 ]]; then
  exit 0
fi

# Supervise all 3 nodes; exit non-zero if any camera process dies so systemd can restart cleanly
wait -n "${PIDS[@]}"
STATUS=$?
echo "[start_realsense_aligned] A RealSense camera node exited with status ${STATUS}; triggering cleanup." >&2
exit "$STATUS"
