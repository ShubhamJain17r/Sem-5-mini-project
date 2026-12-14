#!/usr/bin/env bash
set -euo pipefail

# One-time Raspberry Pi 5 Setup (headless Python venv + optional udev USB permissions)
# Usage:
#   ./scripts/setup_rpi.sh [--udev]

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
VENV_DIR="${REPO_ROOT}/venv"

INSTALL_UDEV=false
if [[ "${1:-}" == "--udev" ]]; then
  INSTALL_UDEV=true
fi

echo "Setting up Python virtual environment in ${VENV_DIR}..."
if [[ ! -d "${VENV_DIR}" ]]; then
  python3 -m venv "${VENV_DIR}"
fi

# shellcheck disable=SC1091
source "${VENV_DIR}/bin/activate"
pip install --no-cache-dir --upgrade pip
pip install --no-cache-dir -r "${REPO_ROOT}/requirements.txt"

if [[ "${INSTALL_UDEV}" == "true" ]]; then
  echo "Installing udev rules for Hiwonder xArm (USB HID 0483:5750 & Serial)..."
  sudo tee /etc/udev/rules.d/99-xarm.rules >/dev/null <<'EOF'
SUBSYSTEM=="hidraw", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="5750", MODE="0666", GROUP="plugdev"
SUBSYSTEM=="usb", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="5750", MODE="0666", GROUP="plugdev"
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", MODE="0666", GROUP="dialout"
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", MODE="0666", GROUP="dialout"
EOF
  sudo usermod -aG dialout,video,plugdev "${USER}" || true
  sudo udevadm control --reload-rules
  sudo udevadm trigger
  echo "udev rules installed. Log out and back in if group membership changed."
fi

echo ""
echo "Setup complete! Start the dashboard with:"
echo "  ./launch_dashboard.sh"
