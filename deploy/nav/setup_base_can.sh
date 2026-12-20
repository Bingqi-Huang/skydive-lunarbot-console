#!/usr/bin/env bash
# Idempotent SocketCAN bring-up for the AgileX Ranger Mini 3.0 chassis on the onboard main PC.
# Maps the dedicated chassis USB-CAN adapter (default USB bus 5-1:1.0) to `can0` @ 500 kbps
# without touching the dual PiPER-X arm CAN interfaces (`can_left` / `can_right`).
#
# Usage:
#   sudo bash setup_base_can.sh [--dry-run] [--status]
set -euo pipefail

BASE_USB_SERIAL="${BASE_USB_SERIAL:-002300245631511920313857}"
BASE_USB_BUS="${BASE_USB_BUS:-3-4:1.0}"
BASE_CAN_IFACE="${BASE_CAN_IFACE:-can0}"
BASE_CAN_BITRATE="${BASE_CAN_BITRATE:-500000}"
CAN_WAIT_SEC="${CAN_WAIT_SEC:-15}"
DRY_RUN=0
STATUS_ONLY=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    --status)
      STATUS_ONLY=1
      shift
      ;;
    -h|--help)
      cat <<'EOF'
Usage: setup_base_can.sh [--dry-run] [--status]

Environment overrides:
  BASE_USB_SERIAL   (default: 002300245631511920313857; preferred, port-agnostic)
  BASE_USB_BUS      (default: 5-1:1.0; fallback if serial not set)
  BASE_CAN_IFACE    (default: can0)
  BASE_CAN_BITRATE  (default: 500000)
  CAN_WAIT_SEC      (default: 15)
EOF
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 1
      ;;
  esac
done

run_cmd() {
  if [[ "$DRY_RUN" -eq 1 ]]; then
    printf '[dry-run]'
    printf ' %q' "$@"
    printf '\n'
  else
    "$@"
  fi
}

find_iface_by_serial() {
  local target_serial="$1"
  [[ -n "$target_serial" ]] || return 1
  local dev iface dev_real ser
  for dev in /sys/class/net/*; do
    [[ -e "$dev" ]] || continue
    iface="$(basename "$dev")"
    [[ "$iface" == "can_left" || "$iface" == "can_right" ]] && continue
    if [[ -L "$dev/device" ]]; then
      dev_real="$(readlink -f "$dev/device")"
      ser="$(cat "${dev_real}/../serial" 2>/dev/null || true)"
      if [[ "$ser" == "$target_serial" ]]; then
        echo "$iface"
        return 0
      fi
    fi
  done
  return 1
}

find_iface_by_bus() {
  local target_bus="$1"
  local dev iface bus
  for dev in /sys/class/net/*; do
    [[ -e "$dev" ]] || continue
    iface="$(basename "$dev")"
    [[ "$iface" == "can_left" || "$iface" == "can_right" ]] && continue
    if [[ -L "$dev/device" ]]; then
      bus="$(basename "$(readlink -f "$dev/device")")"
      if [[ "$bus" == "$target_bus" ]]; then
        echo "$iface"
        return 0
      fi
    fi
    if command -v ethtool >/dev/null 2>&1; then
      bus="$(ethtool -i "$iface" 2>/dev/null | awk '/^bus-info:/ {print $2}')"
      if [[ "$bus" == "$target_bus" ]]; then
        echo "$iface"
        return 0
      fi
    fi
  done
  return 1
}

resolve_base_iface() {
  local found=""
  if [[ -n "$BASE_USB_SERIAL" ]]; then
    found="$(find_iface_by_serial "$BASE_USB_SERIAL" || true)"
  fi
  if [[ -z "$found" && -n "$BASE_USB_BUS" ]]; then
    found="$(find_iface_by_bus "$BASE_USB_BUS" || true)"
  fi
  if [[ -n "$found" ]]; then
    echo "$found"
    return 0
  fi
  return 1
}

if [[ "$STATUS_ONLY" -eq 1 ]]; then
  found="$(resolve_base_iface || true)"
  echo "target=${BASE_CAN_IFACE} usb_serial=${BASE_USB_SERIAL} usb_bus=${BASE_USB_BUS} detected_iface=${found:-MISSING}"
  if [[ -n "$found" ]] && command -v ip >/dev/null 2>&1; then
    ip -details link show "$found" 2>/dev/null | head -n 4 || true
  fi
  exit 0
fi

if command -v modprobe >/dev/null 2>&1; then
  run_cmd modprobe gs_usb || true
fi

if [[ "$DRY_RUN" -eq 1 ]]; then
  echo "[dry-run] Resolve USB serial ${BASE_USB_SERIAL} (fallback bus ${BASE_USB_BUS}) -> ${BASE_CAN_IFACE} @ ${BASE_CAN_BITRATE} bps"
  run_cmd ip link set "$BASE_CAN_IFACE" down
  run_cmd ip link set "$BASE_CAN_IFACE" type can bitrate "$BASE_CAN_BITRATE"
  run_cmd ip link set "$BASE_CAN_IFACE" up
  exit 0
fi

attempt=0
cur_iface=""
while true; do
  cur_iface="$(resolve_base_iface || true)"
  if [[ -n "$cur_iface" ]]; then
    break
  fi
  if [[ "$attempt" -ge "$CAN_WAIT_SEC" ]]; then
    break
  fi
  attempt=$((attempt + 1))
  sleep 1
done

if [[ -z "$cur_iface" ]]; then
  echo "[setup_base_can] ERROR: Chassis USB-CAN adapter (serial=${BASE_USB_SERIAL}, bus=${BASE_USB_BUS}) not found after ${CAN_WAIT_SEC}s." >&2
  exit 1
fi

if [[ "$cur_iface" == "can_left" || "$cur_iface" == "can_right" ]]; then
  echo "[setup_base_can] ERROR: Resolved to arm interface ${cur_iface}; refusing to touch arm CAN." >&2
  exit 1
fi

detected_bus="$(basename "$(readlink -f "/sys/class/net/${cur_iface}/device")" 2>/dev/null || echo unknown)"
echo "[setup_base_can] Configuring ${cur_iface} (serial=${BASE_USB_SERIAL}, bus=${detected_bus}) -> ${BASE_CAN_IFACE} @ ${BASE_CAN_BITRATE} bps"
ip link set "$cur_iface" down || true
if [[ "$cur_iface" != "$BASE_CAN_IFACE" ]]; then
  if ip link show "$BASE_CAN_IFACE" >/dev/null 2>&1; then
    occ_bus="$(basename "$(readlink -f "/sys/class/net/${BASE_CAN_IFACE}/device")" 2>/dev/null || true)"
    echo "[setup_base_can] Target name ${BASE_CAN_IFACE} occupied by bus ${occ_bus:-unknown}; renaming temporarily..."
    ip link set "$BASE_CAN_IFACE" down || true
    ip link set "$BASE_CAN_IFACE" name "${BASE_CAN_IFACE}_tmp_$$"
  fi
  ip link set "$cur_iface" name "$BASE_CAN_IFACE"
fi
ip link set "$BASE_CAN_IFACE" type can bitrate "$BASE_CAN_BITRATE"
ip link set "$BASE_CAN_IFACE" up
echo "[setup_base_can] Ranger Mini 3.0 chassis CAN ready (${BASE_CAN_IFACE}=${BASE_USB_BUS}, ${BASE_CAN_BITRATE} bps)."
