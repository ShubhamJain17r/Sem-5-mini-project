# xArm 1S Autonomous Sorting — Raspberry Pi 5 Edition

Lightweight, standalone Python controller and web dashboard for the **Hiwonder xArm 1S** and **fixed overhead USB webcam**, tuned for **Raspberry Pi 5 (4 GB RAM / 16 GB microSD)** headless operation.

- **Camera Alignment Safety Gate & 5s Auto-Watch Loop:** Halts xArm motion whenever the camera is unaligned or bumped, guides stand adjustments live in **Camera Align HUD**, and starts the **5-second stability + auto-sort cycle** once you click **✅ Camera Aligned & Stable — Start Cycle**. After each batch, it resumes watching continuously.
- **Zero Wrist Gymnastics & Near-ArUco Accuracy:** `Motor 2` (`wrist_roll`) stays locked at `500`; the upright arm rotates `Motor 6` (`base_yaw`) to directly face each object first, with a `25 mm` padded homography warp and `0.55×` silhouette parallax correction for edge/corner accuracy.
- **Non-Overlapping Container Placement:** 2×2 rear-flip IK slots (`56 mm` spacing) cycling cleanly across `1→2→3→4` per color container (`Red` & `Green`) with persistent counters and a **🔄 Reset Slots** button.
- **RPi 5 Lightweight Design:** Single-pass ArUco detection, `10 FPS` MJPEG Camera Align HUD with JPEG caching, RAM-only processing (no SD card writes), `opencv-python-headless`, and strict hardware disconnection gating.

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

See [docs/RPI_DEPLOYMENT.md](docs/RPI_DEPLOYMENT.md) for optional `systemd` auto-start, multi-Wi-Fi priority setup (room Wi-Fi + showcase phone hotspot), SSH tunneling, and troubleshooting.
