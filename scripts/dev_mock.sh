#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

if [[ ! -f "mac_console/web_dist/index.html" ]]; then
  echo "[dev_mock] 未检测到前端构建产物，正在构建 web/ ..."
  (cd web && npm install && npm run build)
fi

cleanup() {
  echo ""
  echo "[dev_mock] 正在停止 robot_portal 与 mac_console ..."
  [[ -n "${PORTAL_PID:-}" ]] && kill "$PORTAL_PID" 2>/dev/null || true
  [[ -n "${CONSOLE_PID:-}" ]] && kill "$CONSOLE_PID" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "[dev_mock] 启动机载 Mock Portal -> http://127.0.0.1:8100"
LUNARBOT_BACKEND=mock uv run python -m robot_portal.main &
PORTAL_PID=$!

sleep 1.2

echo "[dev_mock] 启动 Mac Console -> http://127.0.0.1:8000"
uv run python -m mac_console.main &
CONSOLE_PID=$!

echo "[dev_mock] 服务已启动！浏览器打开: http://127.0.0.1:8000 (Ctrl+C 退出)"
wait "$PORTAL_PID" "$CONSOLE_PID"
