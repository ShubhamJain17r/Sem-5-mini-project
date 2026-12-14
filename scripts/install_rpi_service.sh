#!/usr/bin/env bash
set -euo pipefail

# Optional systemd service installer for xArm 1S Web Dashboard on Raspberry Pi 5
# Usage:
#   ./scripts/install_rpi_service.sh [--uninstall]

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
SERVICE_NAME="xarm-dashboard.service"
SERVICE_PATH="/etc/systemd/system/${SERVICE_NAME}"

if [[ "${1:-}" == "--uninstall" ]]; then
  sudo systemctl stop "${SERVICE_NAME}" 2>/dev/null || true
  sudo systemctl disable "${SERVICE_NAME}" 2>/dev/null || true
  sudo rm -f "${SERVICE_PATH}"
  sudo systemctl daemon-reload
  echo "Removed ${SERVICE_NAME}."
  exit 0
fi

if [[ ! -x "${REPO_ROOT}/launch_dashboard.sh" ]]; then
  chmod +x "${REPO_ROOT}/launch_dashboard.sh"
fi

sudo tee "${SERVICE_PATH}" >/dev/null <<EOF
[Unit]
Description=xArm 1S Autonomous Sorting Web Dashboard
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=${USER}
WorkingDirectory=${REPO_ROOT}
ExecStart=${REPO_ROOT}/launch_dashboard.sh
Restart=on-failure
RestartSec=5
MemoryMax=1G
StandardOutput=journal
StandardError=journal

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable "${SERVICE_NAME}"
sudo systemctl restart "${SERVICE_NAME}"

echo "Service ${SERVICE_NAME} installed, enabled on boot, and started."
echo "Check status: sudo systemctl status ${SERVICE_NAME}"
echo "View logs   : journalctl -u ${SERVICE_NAME} -f"
