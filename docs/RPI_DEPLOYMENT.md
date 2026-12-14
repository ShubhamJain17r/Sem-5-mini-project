# Raspberry Pi 5 Deployment Guide (No Git on RPi)

Develop on your laptop (`rpi-deployment` branch), sync incremental updates to your Raspberry Pi 5 over SSH using `rsync`, and operate the system from your laptop browser.

---

## 1. One-Command Incremental Deploy (from Laptop)

```bash
cd ~/Projects/Sem-5-mini-project

# Preview changes without copying (optional)
./scripts/deploy_to_rpi.sh --dry-run --host karan.local --user karan

# Push updates to RPi
./scripts/deploy_to_rpi.sh --host karan.local --user karan

# Push updates AND restart systemd service (if installed)
./scripts/deploy_to_rpi.sh --restart --host karan.local --user karan
```

`.deployignore` excludes `.git/`, `venv/`, `__pycache__/`, logs, and RPi-local calibration files (`config/camera_calibration.yaml`, `config/camera_alignment.json`, `.robot_calibration.json`) so RPi calibrations are never overwritten.

---

## 2. One-Time Setup on Raspberry Pi 5 (via SSH)

```bash
ssh karan@karan.local
cd ~/Sem-5-mini-project

# Creates lightweight venv (opencv-python-headless) and installs xArm USB udev rules
./scripts/setup_rpi.sh --udev
```

*(If you skipped `--udev` or want to test permissions manually, run `sudo chmod 666 /dev/hidraw* /dev/ttyUSB* /dev/video*`.)*

---

## 3. Launch Web Dashboard on Raspberry Pi

```bash
cd ~/Sem-5-mini-project
./launch_dashboard.sh
```

Useful flags:
- `./launch_dashboard.sh --dry-run` — Safe simulation without commanding physical servos.
- `./launch_dashboard.sh --camera 2` — Select a specific `/dev/video*` device.
- `./launch_dashboard.sh --port 8080 --fps 10` — Override HTTP port or vision FPS.

---

## 4. Access Dashboard from Laptop Browser

- **Direct LAN / mDNS:** Open `http://karan.local:8080` or `http://<RPI_IP>:8080`
- **Via SSH tunnel (if port 8080 is blocked on your network):**
  ```bash
  ssh -L 8080:localhost:8080 karan@karan.local
  ```
  Then open `http://localhost:8080`.

### Container Slot Tracking
- Red and Green containers each have **4 non-overlapping 2×2 slots** (`Red: 0/4`, `Green: 0/4`).
- Occupied slots persist across scans and batches until you click **🔄 Reset Slots** in the dashboard after emptying the physical containers.

---

## 5. Optional: Auto-Start on Boot (`systemd`)

```bash
cd ~/Sem-5-mini-project
./scripts/install_rpi_service.sh
```

Manage the service:
```bash
sudo systemctl status xarm-dashboard.service
journalctl -u xarm-dashboard.service -f
./scripts/install_rpi_service.sh --uninstall   # remove service
```
