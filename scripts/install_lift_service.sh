#!/usr/bin/env bash
# Deploy & install reusable systemd services for dual IDS850PRO lift columns
# (boot driver auto-start + Scheme B auto-rezero supervisor) on lunarbot-mini-pc.
#
# Usage:
#   Local on Ubuntu (lunarbot-mini-pc):
#     bash scripts/install_lift_service.sh [--dry-run] [--start-now] [--yes]
#
#   Remote from Mac over SSH:
#     ROBOT_SSH=lunarbot-mini-pc bash scripts/install_lift_service.sh [--dry-run] [--start-now] [--yes]
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEPLOY_SRC="$ROOT_DIR/deploy/lift"

ROBOT_SSH="${ROBOT_SSH:-}"
INSTALL_DIR="${INSTALL_DIR:-/home/agilex/lunarbot_lift_service}"
DRY_RUN=0
START_NOW=0
ASSUME_YES=0
ENABLE_SERVICES=1

usage() {
  cat <<'EOF'
Usage: install_lift_service.sh [OPTIONS]

Install lunarbot-lift.service and lunarbot-lift-rezero.service (Scheme B auto-rezero).
Set ROBOT_SSH=<host> (e.g. ROBOT_SSH=lunarbot-mini-pc) to deploy remotely via SSH.

Options:
  --dry-run           Print planned commands without modifying local or remote host.
  --start-now         Start both services immediately after enabling (prompts warning!).
  --yes               Skip interactive confirmation prompt for --start-now.
  --no-enable         Install unit files without running systemctl enable.
  --install-dir DIR   Target directory on Ubuntu host (default: /home/agilex/lunarbot_lift_service).
  -h, --help          Show this help message.
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    --start-now)
      START_NOW=1
      shift
      ;;
    --yes)
      ASSUME_YES=1
      shift
      ;;
    --no-enable)
      ENABLE_SERVICES=0
      shift
      ;;
    --install-dir)
      if [[ $# -lt 2 ]]; then
        echo "Error: --install-dir requires a path argument" >&2
        exit 1
      fi
      INSTALL_DIR="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      usage >&2
      exit 1
      ;;
  esac
done

for required in \
  "$DEPLOY_SRC/lift_auto_rezero.py" \
  "$DEPLOY_SRC/lunarbot-lift.service" \
  "$DEPLOY_SRC/lunarbot-lift-rezero.service"; do
  if [[ ! -f "$required" ]]; then
    echo "Error: missing required deployment file: $required" >&2
    exit 1
  fi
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

confirm_start_now() {
  cat <<'WARN'

========================================================================
⚠️  安全警告 / SAFETY WARNING (Scheme B Auto-Rezero)
========================================================================
启动 lunarbot-lift-rezero.service 后，若左右 IDS850PRO 升降柱处于未回零状态
(init_state=False)，系统将自动执行 /rezero，驱动左右两根升降柱【向下运行至机械下限位】！

请务必先确认：
  1. 双机械臂已收起/避让，升降柱下方及行程范围内无障碍物或人员靠近；
  2. 急停开关与 24V/48V 供电处于可控状态。
========================================================================
WARN

  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo "[dry-run] Would prompt for confirmation before starting services."
    return 0
  fi

  if [[ "$ASSUME_YES" -eq 1 ]]; then
    echo "[install_lift_service] --yes specified; proceeding to start services."
    return 0
  fi

  read -r -p "确认升降柱下方安全并立即启动服务？请输入 yes 继续 [y/N]: " ans
  case "$ans" in
    y|Y|yes|YES)
      return 0
      ;;
    *)
      echo "[install_lift_service] 已取消立即启动（服务文件仍已安装，可稍后手动 systemctl start）。"
      START_NOW=0
      return 0
      ;;
  esac
}

if [[ "$START_NOW" -eq 1 ]]; then
  confirm_start_now
fi

build_remote_install_script() {
  cat <<EOF
set -euo pipefail
INSTALL_DIR=$(printf '%q' "$INSTALL_DIR")
ENABLE_SERVICES=$ENABLE_SERVICES
START_NOW=$START_NOW

chmod +x "\$INSTALL_DIR/lift_auto_rezero.py"

if [[ "\$INSTALL_DIR" != "/home/agilex/lunarbot_lift_service" ]]; then
  sed -i "s|/home/agilex/lunarbot_lift_service|\$INSTALL_DIR|g" "\$INSTALL_DIR/lunarbot-lift-rezero.service"
fi

sudo install -m 0644 "\$INSTALL_DIR/lunarbot-lift.service" /etc/systemd/system/lunarbot-lift.service
sudo install -m 0644 "\$INSTALL_DIR/lunarbot-lift-rezero.service" /etc/systemd/system/lunarbot-lift-rezero.service
sudo systemctl daemon-reload

if [[ "\$ENABLE_SERVICES" -eq 1 ]]; then
  sudo systemctl enable lunarbot-lift.service lunarbot-lift-rezero.service
fi

if [[ "\$START_NOW" -eq 1 ]]; then
  sudo systemctl restart lunarbot-lift.service lunarbot-lift-rezero.service
fi
EOF
}

if [[ -n "$ROBOT_SSH" ]]; then
  echo "[install_lift_service] Remote deploy target: ${ROBOT_SSH}:${INSTALL_DIR}"
  run_cmd ssh "$ROBOT_SSH" "mkdir -p $(printf '%q' "$INSTALL_DIR")"
  run_cmd rsync -avz \
    "$DEPLOY_SRC/lift_auto_rezero.py" \
    "$DEPLOY_SRC/lunarbot-lift.service" \
    "$DEPLOY_SRC/lunarbot-lift-rezero.service" \
    "${ROBOT_SSH}:${INSTALL_DIR}/"

  REMOTE_SCRIPT="$(build_remote_install_script)"
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo "[dry-run] ssh -t $ROBOT_SSH 'bash -euo pipefail -c <install_script>'"
    printf '%s\n' "$REMOTE_SCRIPT" | sed 's/^/  | /'
  else
    # Pass script as -c argument so ssh -t keeps interactive TTY stdin intact for sudo password prompts
    ssh -t "$ROBOT_SSH" "bash -c $(printf '%q' "$REMOTE_SCRIPT")"
  fi
else
  echo "[install_lift_service] Local install target: ${INSTALL_DIR}"
  run_cmd mkdir -p "$INSTALL_DIR"
  run_cmd install -m 0755 "$DEPLOY_SRC/lift_auto_rezero.py" "$INSTALL_DIR/lift_auto_rezero.py"
  run_cmd install -m 0644 "$DEPLOY_SRC/lunarbot-lift.service" "$INSTALL_DIR/lunarbot-lift.service"
  run_cmd install -m 0644 "$DEPLOY_SRC/lunarbot-lift-rezero.service" "$INSTALL_DIR/lunarbot-lift-rezero.service"

  if [[ "$INSTALL_DIR" != "/home/agilex/lunarbot_lift_service" ]]; then
    if [[ "$DRY_RUN" -eq 1 ]]; then
      echo "[dry-run] rewrite /home/agilex/lunarbot_lift_service -> $INSTALL_DIR in $INSTALL_DIR/lunarbot-lift-rezero.service"
    else
      sed -i "s|/home/agilex/lunarbot_lift_service|$INSTALL_DIR|g" "$INSTALL_DIR/lunarbot-lift-rezero.service"
    fi
  fi

  run_cmd sudo install -m 0644 "$INSTALL_DIR/lunarbot-lift.service" /etc/systemd/system/lunarbot-lift.service
  run_cmd sudo install -m 0644 "$INSTALL_DIR/lunarbot-lift-rezero.service" /etc/systemd/system/lunarbot-lift-rezero.service
  run_cmd sudo systemctl daemon-reload

  if [[ "$ENABLE_SERVICES" -eq 1 ]]; then
    run_cmd sudo systemctl enable lunarbot-lift.service lunarbot-lift-rezero.service
  fi

  if [[ "$START_NOW" -eq 1 ]]; then
    run_cmd sudo systemctl restart lunarbot-lift.service lunarbot-lift-rezero.service
  fi
fi

cat <<EOF

[install_lift_service] 完成（dry_run=${DRY_RUN}, enabled=${ENABLE_SERVICES}, started=${START_NOW}）。
常用运维命令（在主工控机执行）：
  # 查看服务状态与日志
  sudo systemctl status lunarbot-lift.service lunarbot-lift-rezero.service
  journalctl -u lunarbot-lift.service -u lunarbot-lift-rezero.service -f

  # 手动启动（确认升降柱下方安全后执行）
  sudo systemctl start lunarbot-lift.service lunarbot-lift-rezero.service

  # 检查双柱在线与回零就绪状态（任何 ROS 2 项目均可调用）
  ROS_DOMAIN_ID=222 ROS_LOCALHOST_ONLY=1 bash -lc 'source /opt/ros/humble/setup.bash && source ~/agilex_ws/install/setup.bash && source ~/ids850pro_ws/install/local_setup.bash && /usr/bin/python3 ${INSTALL_DIR}/lift_auto_rezero.py --status'
EOF
