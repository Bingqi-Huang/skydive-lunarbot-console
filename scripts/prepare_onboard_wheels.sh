#!/usr/bin/env bash
# Prepare offline Python 3.10 Linux x86_64 wheels on Mac and optionally sync
# robot_portal + wheelhouse to lunarbot-mini-pc (192.168.1.148), which has NO
# direct internet/GitHub access on the robot LAN.
#
# Creates/updates a --system-site-packages venv (.venv-portal) on Ubuntu 22.04
# system Python 3.10 so ROS 2 Humble rclpy, pyAgxArm 1.0.0, python-can, numpy,
# scipy, and FastAPI/Uvicorn coexist cleanly — strictly WITHOUT mujoco.
#
# Usage (run on Mac):
#   bash scripts/prepare_onboard_wheels.sh --download-only [--dry-run]
#   bash scripts/prepare_onboard_wheels.sh --sync [--dry-run]
#   bash scripts/prepare_onboard_wheels.sh --sync --skip-download [--dry-run]
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WHEELHOUSE_DIR="${WHEELHOUSE_DIR:-${ROOT_DIR}/wheelhouse}"
ROBOT_SSH="${ROBOT_SSH:-lunarbot-mini-pc}"
REMOTE_DIR="${REMOTE_DIR:-/home/agilex/skydive_lunarbot_portal}"

DO_DOWNLOAD=1
DO_SYNC=0
DRY_RUN=0

usage() {
  cat <<'EOF'
Usage: prepare_onboard_wheels.sh [OPTIONS]

Download Linux x86_64 (cp310 / manylinux) offline wheels for robot_portal
(strictly excluding mujoco) and optionally sync & install into a
--system-site-packages venv on lunarbot-mini-pc (192.168.1.148).

Options:
  --download-only        Download offline wheels into wheelhouse/ only (default).
  --sync                 Download wheels (unless --skip-download), rsync portal +
                         wheelhouse to ROBOT_SSH:REMOTE_DIR, and create/update
                         .venv-portal offline via --no-index --find-links.
  --skip-download        Skip pip download step (use existing wheelhouse/ with --sync).
  --wheelhouse-dir DIR   Local wheelhouse directory (default: <repo>/wheelhouse).
  --robot-ssh HOST       SSH target for main PC (default: lunarbot-mini-pc).
  --remote-dir DIR       Target directory on main PC (default: /home/agilex/skydive_lunarbot_portal).
  --dry-run              Print planned commands without downloading or touching remote host.
  -h, --help             Show this help message.
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --download-only)
      DO_DOWNLOAD=1
      DO_SYNC=0
      shift
      ;;
    --sync)
      DO_SYNC=1
      shift
      ;;
    --skip-download)
      DO_DOWNLOAD=0
      shift
      ;;
    --wheelhouse-dir)
      if [[ $# -lt 2 ]]; then
        echo "Error: --wheelhouse-dir requires a path argument" >&2
        exit 1
      fi
      WHEELHOUSE_DIR="$2"
      shift 2
      ;;
    --robot-ssh)
      if [[ $# -lt 2 ]]; then
        echo "Error: --robot-ssh requires a host argument" >&2
        exit 1
      fi
      ROBOT_SSH="$2"
      shift 2
      ;;
    --remote-dir)
      if [[ $# -lt 2 ]]; then
        echo "Error: --remote-dir requires a path argument" >&2
        exit 1
      fi
      REMOTE_DIR="$2"
      shift 2
      ;;
    --dry-run)
      DRY_RUN=1
      shift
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

# Runtime portal dependencies for Ubuntu 22.04 Python 3.10.
# Intentionally EXCLUDES mujoco (Mac simulation only) and relies on onboard
# system packages for rclpy, pyAgxArm 1.0.0, python-can, and scipy.
# opencv-python-headless is pinned <4.12 with numpy<2 constraint to preserve
# ABI compatibility with ROS 2 Humble & Ubuntu 22.04 system scipy/numpy.
ONBOARD_PACKAGES=(
  "fastapi>=0.115.0"
  "uvicorn>=0.32.0"
  "websockets>=13.1"
  "httptools>=0.6.0"
  "uvloop>=0.19.0"
  "pydantic>=2.9.0"
  "pyyaml>=6.0.2"
  "httpx>=0.27.0"
  "opencv-python-headless>=4.10.0,<4.12.0"
  "python-multipart>=0.0.9"
  "cbor2>=5.6.0"
)

# Guard constraint: keep NumPy on 1.x if pip resolves it for opencv-python-headless
NUMPY_CONSTRAINT="numpy>=1.21.2,<2.0"

run_cmd() {
  if [[ "${DRY_RUN}" -eq 1 ]]; then
    printf '[dry-run]'
    printf ' %q' "$@"
    printf '\n'
  else
    "$@"
  fi
}

resolve_pip_cmd() {
  if [[ -x "${ROOT_DIR}/.venv/bin/python" ]] && "${ROOT_DIR}/.venv/bin/python" -m pip --version >/dev/null 2>&1; then
    PIP_CMD=("${ROOT_DIR}/.venv/bin/python" -m pip)
  elif command -v python3 >/dev/null 2>&1 && python3 -m pip --version >/dev/null 2>&1; then
    PIP_CMD=(python3 -m pip)
  elif command -v pip3 >/dev/null 2>&1; then
    PIP_CMD=(pip3)
  else
    PIP_CMD=(python3 -m pip)
  fi
}

resolve_pip_cmd

REQ_FILE="${WHEELHOUSE_DIR}/requirements-onboard.txt"
CONSTRAINT_FILE="${WHEELHOUSE_DIR}/constraints-onboard.txt"

if [[ "${DO_DOWNLOAD}" -eq 1 ]]; then
  echo "[prepare_onboard_wheels] Target wheelhouse: ${WHEELHOUSE_DIR} (Linux x86_64 cp310, NO mujoco)"
  run_cmd mkdir -p "${WHEELHOUSE_DIR}"

  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "[dry-run] Write ${REQ_FILE}:"
    for pkg in "${ONBOARD_PACKAGES[@]}"; do
      echo "  | ${pkg}"
    done
    echo "[dry-run] Write ${CONSTRAINT_FILE}: ${NUMPY_CONSTRAINT}"
  else
    printf '%s\n' "${ONBOARD_PACKAGES[@]}" > "${REQ_FILE}"
    printf '%s\n' "${NUMPY_CONSTRAINT}" > "${CONSTRAINT_FILE}"
  fi

  run_cmd "${PIP_CMD[@]}" download \
    --dest "${WHEELHOUSE_DIR}" \
    --only-binary=:all: \
    --platform manylinux2014_x86_64 \
    --platform manylinux_2_17_x86_64 \
    --platform manylinux_2_28_x86_64 \
    --python-version 3.10 \
    --implementation cp \
    -c "${CONSTRAINT_FILE}" \
    -r "${REQ_FILE}"

  if [[ "${DRY_RUN}" -eq 0 ]]; then
    if compgen -G "${WHEELHOUSE_DIR}/*mujoco*" >/dev/null; then
      echo "[prepare_onboard_wheels] ERROR: forbidden mujoco artifact found in ${WHEELHOUSE_DIR}!" >&2
      exit 1
    fi
    WHEEL_COUNT="$(find "${WHEELHOUSE_DIR}" -maxdepth 1 -name '*.whl' | wc -l | tr -d ' ')"
    echo "[prepare_onboard_wheels] Downloaded ${WHEEL_COUNT} offline wheel(s) into ${WHEELHOUSE_DIR}."
  else
    echo "[dry-run] Verify zero mujoco wheels exist in ${WHEELHOUSE_DIR}."
  fi
fi

build_remote_venv_script() {
  cat <<EOF
set -euo pipefail
REMOTE_DIR=$(printf '%q' "${REMOTE_DIR}")
VENV_DIR="\${REMOTE_DIR}/.venv-portal"
WHEEL_DIR="\${REMOTE_DIR}/wheelhouse"

if [[ ! -x /usr/bin/python3 ]]; then
  echo "[onboard] ERROR: /usr/bin/python3 not found." >&2
  exit 1
fi

if [[ ! -x "\${VENV_DIR}/bin/python" ]] || ! grep -q "include-system-site-packages = true" "\${VENV_DIR}/pyvenv.cfg" 2>/dev/null; then
  rm -rf "\${VENV_DIR}"
  echo "[onboard] Creating --system-site-packages venv at \${VENV_DIR} ..."
  if ! /usr/bin/python3 -m venv --system-site-packages "\${VENV_DIR}" 2>/dev/null; then
    echo "[onboard] ensurepip unavailable (python3.10-venv not installed); falling back to --without-pip venv ..."
    rm -rf "\${VENV_DIR}"
    /usr/bin/python3 -m venv --without-pip --system-site-packages "\${VENV_DIR}"
  fi
fi

# Install runtime dependencies strictly offline from wheelhouse/
if [[ -x "\${VENV_DIR}/bin/pip" ]]; then
  "\${VENV_DIR}/bin/pip" install \
    --no-index \
    --find-links "\${WHEEL_DIR}" \
    --upgrade-strategy only-if-needed \
    -c "\${WHEEL_DIR}/constraints-onboard.txt" \
    -r "\${WHEEL_DIR}/requirements-onboard.txt"
else
  SITE_DIR="\$("\${VENV_DIR}/bin/python" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
  echo "[onboard] Installing offline wheels into \${SITE_DIR} via system pip ..."
  /usr/bin/python3 -m pip install \
    --no-index \
    --find-links "\${WHEEL_DIR}" \
    --upgrade \
    --target "\${SITE_DIR}" \
    -c "\${WHEEL_DIR}/constraints-onboard.txt" \
    -r "\${WHEEL_DIR}/requirements-onboard.txt"
fi

SITE_DIR="\$("\${VENV_DIR}/bin/python" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
if [[ -d "\${HOME}/.local/lib/python3.10/site-packages" ]]; then
  printf '%s\n' "\${HOME}/.local/lib/python3.10/site-packages" > "\${SITE_DIR}/zz_user_site.pth"
fi

chmod +x "\${REMOTE_DIR}/deploy/portal/run_portal_venv.sh"

# Offline import smoke check with ROS 2 Humble + user site-packages
# Keep .venv-portal site-packages ahead of ~/.local so modern typing_extensions/pydantic win over stale user packages.
unset PYTHONNOUSERSITE || true
set +u
[[ -f /opt/ros/humble/setup.bash ]] && source /opt/ros/humble/setup.bash
[[ -f "\${HOME}/agilex_ws/install/setup.bash" ]] && source "\${HOME}/agilex_ws/install/setup.bash"
[[ -f "\${HOME}/ids850pro_ws/install/local_setup.bash" ]] && source "\${HOME}/ids850pro_ws/install/local_setup.bash"
set -u
export PYTHONPATH="\${REMOTE_DIR}:\${SITE_DIR}\${PYTHONPATH:+:\${PYTHONPATH}}:\${HOME}/.local/lib/python3.10/site-packages"

"\${VENV_DIR}/bin/python" -c '
import fastapi, uvicorn, websockets, pydantic, yaml, httpx, cv2, numpy, scipy, cbor2
from scipy.spatial.transform import Rotation
import robot_portal.config
from robot_portal.backends.real_backend import RealRobotBackend
print("[onboard] Core portal imports OK; numpy=", numpy.__version__, "scipy=", scipy.__version__, "cv2=", cv2.__version__)
try:
    import rclpy
    print("[onboard] rclpy OK")
except ImportError as exc:
    print("[onboard] WARNING: rclpy not importable:", exc)
try:
    import pyAgxArm
    print("[onboard] pyAgxArm OK")
except ImportError as exc:
    print("[onboard] WARNING: pyAgxArm not importable:", exc)
'
EOF
}

if [[ "${DO_SYNC}" -eq 1 ]]; then
  if [[ "${DRY_RUN}" -eq 0 && ! -d "${WHEELHOUSE_DIR}" ]]; then
    echo "[prepare_onboard_wheels] ERROR: wheelhouse directory not found: ${WHEELHOUSE_DIR}" >&2
    exit 1
  fi

  echo "[prepare_onboard_wheels] Syncing portal & wheelhouse -> ${ROBOT_SSH}:${REMOTE_DIR}"
  run_cmd ssh "${ROBOT_SSH}" "mkdir -p $(printf '%q' "${REMOTE_DIR}") $(printf '%q' "${REMOTE_DIR}/wheelhouse")"
  run_cmd rsync -avz --delete \
    --exclude '__pycache__' \
    --exclude '*.pyc' \
    --exclude '.venv' \
    --exclude '.venv-portal' \
    --exclude '.DS_Store' \
    --exclude 'configs/robot.yaml' \
    "${ROOT_DIR}/shared" \
    "${ROOT_DIR}/robot_portal" \
    "${ROOT_DIR}/configs" \
    "${ROOT_DIR}/scripts" \
    "${ROOT_DIR}/deploy" \
    "${ROBOT_SSH}:${REMOTE_DIR}/"
  run_cmd rsync -avz --delete \
    "${WHEELHOUSE_DIR}/" \
    "${ROBOT_SSH}:${REMOTE_DIR}/wheelhouse/"

  REMOTE_SCRIPT="$(build_remote_venv_script)"
  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "[dry-run] ssh ${ROBOT_SSH} 'bash -euo pipefail -c <remote_venv_script>'"
    printf '%s\n' "${REMOTE_SCRIPT}" | sed 's/^/  | /'
  else
    ssh "${ROBOT_SSH}" "bash -c $(printf '%q' "${REMOTE_SCRIPT}")"
  fi
fi

echo "[prepare_onboard_wheels] Done (download=${DO_DOWNLOAD}, sync=${DO_SYNC}, dry_run=${DRY_RUN})."
