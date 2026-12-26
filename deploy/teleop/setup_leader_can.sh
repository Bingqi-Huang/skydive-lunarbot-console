#!/usr/bin/env bash
# Idempotent SocketCAN bring-up for the LunarBot Leader Teleoperation PC (192.168.1.149).
# Maps fixed USB-CAN physical ports to `can_left` (3-4:1.0) and `can_right` (3-3:1.0) at 1 Mbps.
#
# Usage:
#   sudo bash setup_leader_can.sh [--dry-run] [--status]
set -euo pipefail

LEFT_USB_BUS="${LEFT_USB_BUS:-3-4:1.0}"
RIGHT_USB_BUS="${RIGHT_USB_BUS:-3-3:1.0}"
CAN_BITRATE="${CAN_BITRATE:-1000000}"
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
      echo "Usage: setup_leader_can.sh [--dry-run] [--status]"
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

find_iface_by_bus() {
  local target_bus="$1"
  local dev iface bus
  for dev in /sys/class/net/*; do
    [[ -e "$dev" ]] || continue
    iface="$(basename "$dev")"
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

if [[ "$STATUS_ONLY" -eq 1 ]]; then
  for pair in "can_left:${LEFT_USB_BUS}" "can_right:${RIGHT_USB_BUS}"; do
    target_name="${pair%%:*}"
    bus_id="${pair#*:}"
    found="$(find_iface_by_bus "$bus_id" || true)"
    echo "target=${target_name} usb_bus=${bus_id} detected_iface=${found:-MISSING}"
    if [[ -n "$found" ]] && command -v ip >/dev/null 2>&1; then
      ip -details link show "$found" 2>/dev/null | head -n 3 || true
    fi
  done
  exit 0
fi

if command -v modprobe >/dev/null 2>&1; then
  run_cmd modprobe gs_usb || true
fi

bring_up_bus() {
  local target_name="$1"
  local bus_id="$2"
  local cur_iface=""

  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo "[dry-run] Resolve USB bus ${bus_id} -> ${target_name} @ ${CAN_BITRATE} bps"
    run_cmd ip link set "$target_name" down
    run_cmd ip link set "$target_name" type can bitrate "$CAN_BITRATE"
    run_cmd ip link set "$target_name" up
    return 0
  fi

  local attempt=0
  while true; do
    cur_iface="$(find_iface_by_bus "$bus_id" || true)"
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
    echo "[setup_leader_can] ERROR: USB-CAN adapter at bus ${bus_id} (${target_name}) not found after ${CAN_WAIT_SEC}s." >&2
    return 1
  fi

  echo "[setup_leader_can] Configuring ${cur_iface} (bus ${bus_id}) -> ${target_name} @ ${CAN_BITRATE} bps"
  ip link set "$cur_iface" down || true
  if [[ "$cur_iface" != "$target_name" ]]; then
    if ip link show "$target_name" >/dev/null 2>&1; then
      ip link set "$target_name" down || true
      ip link set "$target_name" name "${target_name}_tmp_$$"
    fi
    ip link set "$cur_iface" name "$target_name"
  fi
  ip link set "$target_name" type can bitrate "$CAN_BITRATE"
  ip link set "$target_name" up
}

FAILED=0
bring_up_bus "can_left" "$LEFT_USB_BUS" || FAILED=1
bring_up_bus "can_right" "$RIGHT_USB_BUS" || FAILED=1

if [[ "$FAILED" -ne 0 ]]; then
  echo "[setup_leader_can] One or more leader CAN interfaces failed to initialize." >&2
  exit 1
fi

echo "[setup_leader_can] Dual leader CAN ready (can_left=${LEFT_USB_BUS}, can_right=${RIGHT_USB_BUS}, ${CAN_BITRATE} bps)."
