#!/usr/bin/env bash
# Ensure lunarbot-console.service is running locally on the Leader PC (192.168.1.149),
# then open the Web Console in Google Chrome app mode on the mounted display.
set -euo pipefail

CONSOLE_URL="${CONSOLE_URL:-http://127.0.0.1:8000}"

if ! curl -fsS --max-time 1 "${CONSOLE_URL}/api/health" >/dev/null 2>&1; then
  sudo -n systemctl start lunarbot-console.service || sudo systemctl start lunarbot-console.service
  for _ in $(seq 1 30); do
    if curl -fsS --max-time 1 "${CONSOLE_URL}/api/health" >/dev/null 2>&1; then
      break
    fi
    sleep 0.2
  done
fi

if command -v google-chrome >/dev/null 2>&1; then
  exec google-chrome --app="${CONSOLE_URL}" --start-maximized >/dev/null 2>&1 &
elif command -v chromium-browser >/dev/null 2>&1; then
  exec chromium-browser --app="${CONSOLE_URL}" --start-maximized >/dev/null 2>&1 &
elif command -v firefox >/dev/null 2>&1; then
  exec firefox "${CONSOLE_URL}" >/dev/null 2>&1 &
else
  xdg-open "${CONSOLE_URL}" >/dev/null 2>&1 &
fi
