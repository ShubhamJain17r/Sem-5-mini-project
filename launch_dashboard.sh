#!/usr/bin/env bash
set -euo pipefail

# One-command Raspberry Pi 5 Web Dashboard Launcher
# Usage:
#   ./launch_dashboard.sh [--dry-run] [--camera 0] [--port 8080] [--fps 10]

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

if [[ ! -f "${SCRIPT_DIR}/venv/bin/activate" ]]; then
  echo "Error: Python virtualenv not found at ${SCRIPT_DIR}/venv" >&2
  echo "Run one-time setup first: ./scripts/setup_rpi.sh" >&2
  exit 1
fi

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/venv/bin/activate"

PORT="${DASHBOARD_PORT:-8080}"
CAMERA="${DASHBOARD_CAMERA:-0}"
FPS="${DASHBOARD_FPS:-10}"

HOST_NAME="$(hostname)"
LAN_IPS="$(hostname -I 2>/dev/null || true)"

echo "Starting xArm 1S Web Dashboard on Raspberry Pi..."
echo "  mDNS URL : http://${HOST_NAME}.local:${PORT}"
for ip in ${LAN_IPS}; do
  echo "  LAN URL  : http://${ip}:${PORT}"
done

exec python3 "${SCRIPT_DIR}/tools/autonomous_dashboard.py" \
  --port "${PORT}" \
  --camera "${CAMERA}" \
  --fps "${FPS}" \
  "$@"
