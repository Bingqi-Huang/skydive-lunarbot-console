#!/usr/bin/env bash
# Launch piper_can_tx.py for one leader arm (`left` -> UDP 50050, `right` -> UDP 50051).
set -euo pipefail

SIDE="${1:-}"
TARGET_HOST="${TARGET_HOST:-192.168.1.148}"
TX_SCRIPT="${TX_SCRIPT:-/home/agilex/piper_wifi_bridge/piper_can_tx.py}"

if [[ -f /etc/default/lunarbot-leader-teleop ]]; then
  # shellcheck disable=SC1091
  source /etc/default/lunarbot-leader-teleop
fi

case "$SIDE" in
  left)
    IFACE="can_left"
    PORT="${LEFT_UDP_PORT:-50050}"
    ;;
  right)
    IFACE="can_right"
    PORT="${RIGHT_UDP_PORT:-50051}"
    ;;
  *)
    echo "Usage: run_leader_tx.sh <left|right>" >&2
    exit 2
    ;;
esac

exec /usr/bin/python3 -u "$TX_SCRIPT" \
  --interface "$IFACE" \
  --target "$TARGET_HOST" \
  --port "$PORT" \
  --heartbeat
