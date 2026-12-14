# xArm 1S Autonomous Sorting — Raspberry Pi 5 Edition

Lightweight, standalone Python controller and web dashboard for the **Hiwonder xArm 1S** and **USB webcam**, tuned for **Raspberry Pi 5 (4 GB RAM / 16 GB microSD)** headless operation.

- **Zero ROS 2 / Docker overhead:** Pure Python (`sorting_arm/`, `vision/`, `tools/autonomous_dashboard.py`).
- **Low CPU / RAM / SD-card footprint:** Single-pass ArUco detection, on-demand ~10 FPS MJPEG streaming with JPEG caching, RAM-only frame capture (no SD card writes), and `opencv-python-headless`.
- **Non-overlapping container placement:** 2×2 rear-flip IK slots (`45 mm` spacing) per color container (`Red` & `Green`) with persistent slot tracking and a **Reset Slots** button in the UI.

## Quick Start

1. **Deploy from Laptop (`rpi-deployment` branch, no Git on RPi):**
   ```bash
   ./scripts/deploy_to_rpi.sh --host <RPI_IP_OR_HOST> --user <RPI_USER>
   ```
2. **One-time Setup on Raspberry Pi (via SSH):**
   ```bash
   ssh <RPI_USER>@<RPI_IP_OR_HOST>
   cd ~/Sem-5-mini-project
   ./scripts/setup_rpi.sh --udev
   ```
3. **Launch Web Dashboard on Raspberry Pi:**
   ```bash
   ./launch_dashboard.sh
   ```
4. **Open Dashboard on Laptop Browser:**
   `http://<RPI_IP_OR_HOST>:8080` (e.g., `http://karan.local:8080`)

See [docs/RPI_DEPLOYMENT.md](docs/RPI_DEPLOYMENT.md) for optional `systemd` auto-start, SSH tunneling, and troubleshooting.
