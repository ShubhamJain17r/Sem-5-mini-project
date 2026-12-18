# Raspberry Pi 5 Deployment & Operation Guide (No Git on RPi)

Develop on your laptop (`rpi-deployment` branch), sync incremental updates to your Raspberry Pi 5 over SSH using `rsync`, and operate the hands-free dashboard from your laptop browser.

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

## 4. Access & Operate from Laptop Browser

- **Direct LAN / mDNS:** Open `http://karan.local:8080` or `http://<RPI_IP>:8080`
- **Via SSH tunnel (if port 8080 is blocked on your network):**
  ```bash
  ssh -L 8080:localhost:8080 karan@karan.local
  ```
  Then open `http://localhost:8080`.

### Continuous Auto-Watch Workflow (Alignment Gate + 5s Cycle)
1. **Align & Confirm Camera First:** On launch, xArm auto-sorting is halted in `ALIGN_CAMERA` until the overhead camera sees all 4 ArUco markers (`M0–M3`), reaches `>= 85%` alignment, and holds steady for 3 frames. Follow the live **Camera Guidance** banner on the dashboard, then click **✅ Camera Aligned & Stable — Start Cycle** (if the stand is bumped later, xArm halts automatically until re-confirmed).
2. **Place Objects & Step Back:** Detected Red/Green blocks appear immediately in **Golden Zone Targets**, starting a **5.0-second stability countdown** (any new object, shift `> 15 mm`, or hand motion resets the timer).
3. **Face-First Zero-Roll Sort:** After 5.0s of stillness, the arm rotates upright (`Motor 6`) to directly face each object with `Motor 2` (`wrist_roll`) locked level at `500`, picks it, places it into the next non-overlapping 2×2 slot (`56 mm` spacing), returns to `Home Pose`, and resumes watching automatically.
4. **Controls:** **✅ Camera Aligned & Stable / 🔒 Camera Locked**, **⏸ Pause / ▶ Resume Auto-Sort**, **Home Pose**, **🔄 Reset Slots**, and **🛑 E-Stop** (halting motion immediately). Arm buttons are disabled automatically whenever the xArm USB is unplugged.

---

## 5. Multi-Wi-Fi Priority Setup (Room Wi-Fi + Showcase Phone Hotspot)

Raspberry Pi OS Bookworm uses NetworkManager (`nmcli`), so you can configure the Pi to connect to **Karan's room Wi-Fi** by default in his room, while automatically preferring **your phone's hotspot** whenever your hotspot is turned on for a showcase:

```bash
# 1. Check your active Wi-Fi profile name (while connected to your phone hotspot)
nmcli connection show --active

# 2. Give your phone hotspot higher priority (20) + auto-connect
sudo nmcli connection modify "<YOUR_HOTSPOT_NAME>" \
  connection.autoconnect yes \
  connection.autoconnect-priority 20

# 3. Save Karan's room Wi-Fi with normal priority (10) without dropping your current SSH session
sudo nmcli connection add type wifi \
  con-name "karans-wifi" \
  ifname wlan0 \
  ssid "<KARANS_WIFI_SSID>" \
  wifi-sec.key-mgmt wpa-psk \
  wifi-sec.psk "<KARANS_WIFI_PASSWORD>" \
  connection.autoconnect yes \
  connection.autoconnect-priority 10

# 4. Verify saved profiles & priorities
nmcli -f NAME,TYPE,AUTOCONNECT,AUTOCONNECT-PRIORITY connection show
```

---

## 6. Optional: Auto-Start on Boot (`systemd`)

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
