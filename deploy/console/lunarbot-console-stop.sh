#!/usr/bin/env bash
# Stop the local lunarbot-console.service on the Leader PC (192.168.1.149).
set -euo pipefail

sudo -n systemctl stop lunarbot-console.service || sudo systemctl stop lunarbot-console.service
echo "lunarbot-console.service 已停止。"
