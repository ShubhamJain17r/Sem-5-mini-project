#!/usr/bin/env python3
"""
xArm 1S Autonomous System Web Dashboard (Raspberry Pi 5 Continuous Auto-Watch Edition).

Hands-free browser interface & continuous auto-sorting loop for a fixed overhead stand:
  - Background Hardware Watchdog (Camera & xArm USB probing, hot-unplug detection)
  - Continuous Auto-Watch + 5-Second Stability Countdown (detect -> wait 5s -> median consensus -> sort)
  - Hand/scene motion & object-change reset guard on the 5s countdown
  - Zero Wrist Roll (Motor 2 locked at 500) + Upright Base-Yaw Face-First Picking
  - Non-overlapping 56mm 2x2 container slots with cycling wrap-around
  - Interruptible E-Stop, backend log clearing, and strict hardware disconnection gating

Usage:
  python3 tools/autonomous_dashboard.py [--port 8080] [--camera 0] [--fps 10] [--dry-run]
"""

import argparse
import glob
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
import socket
import sys
import threading
import time
from typing import Any, Dict, List, Optional, Tuple
import urllib.parse

# Ensure project root is importable
script_dir = os.path.dirname(os.path.realpath(__file__))
repo_root = os.path.abspath(os.path.join(script_dir, ".."))
if repo_root not in sys.path:
    sys.path.insert(0, repo_root)

import cv2
import numpy as np
import yaml

from sorting_arm.kinematics import (
    KinematicParameters,
    PlacementSlotManager,
    get_compartment_target,
    load_kinematic_parameters,
    solve_ik,
    world_to_arm_polar,
)
from sorting_arm.xarm_protocol import XArmDriver, find_all_xarm_devices
from vision.align_camera import CameraAligner
from vision.arena_vision_pipeline import ArenaVisionPipeline, DetectedCube


class _ExecutionAborted(Exception):
    """Raised internally when E-Stop or hardware disconnection aborts an active trajectory."""


def build_multiframe_consensus_queue(
    per_frame_cubes: List[List[DetectedCube]],
    params: KinematicParameters,
    cluster_radius_mm: float = 25.0,
) -> List[Dict[str, Any]]:
    """
    Aggregates cube detections across multiple captured frames using spatial clustering
    and median coordinate estimation to reject jitter and outlier detections.
    """
    num_frames = len(per_frame_cubes)
    if num_frames == 0:
        return []

    clusters: List[Dict[str, Any]] = []
    for frame_idx, cubes in enumerate(per_frame_cubes):
        for c in cubes:
            matched = None
            best_dist = cluster_radius_mm
            for cl in clusters:
                if cl["color"] != c.color or frame_idx in cl["frame_ids"]:
                    continue
                dist = math.hypot(c.world_x - cl["mean_x"], c.world_y - cl["mean_y"])
                if dist <= best_dist:
                    best_dist = dist
                    matched = cl
            if matched is not None:
                matched["items"].append(c)
                matched["frame_ids"].add(frame_idx)
                n = len(matched["items"])
                matched["mean_x"] = sum(item.world_x for item in matched["items"]) / n
                matched["mean_y"] = sum(item.world_y for item in matched["items"]) / n
            else:
                clusters.append({
                    "color": c.color,
                    "items": [c],
                    "frame_ids": {frame_idx},
                    "mean_x": float(c.world_x),
                    "mean_y": float(c.world_y),
                })

    min_obs = 1 if num_frames == 1 else math.ceil(num_frames / 2.0)
    queue: List[Dict[str, Any]] = []
    for cl in clusters:
        items = cl["items"]
        if len(items) < min_obs:
            continue

        xs = [float(item.world_x) for item in items]
        ys = [float(item.world_y) for item in items]
        zs = [float(item.world_z) for item in items]
        med_x = float(np.median(xs))
        med_y = float(np.median(ys))
        med_z = float(np.median(zs))
        std_mm = float(math.sqrt(float(np.var(xs)) + float(np.var(ys))))

        avg_aspect = float(sum(float(getattr(item, "aspect_ratio", 1.0)) for item in items) / len(items))

        r, th_arm, z_rel = world_to_arm_polar(med_x, med_y, med_z, arm_id="xarm_1", params=params)
        queue.append({
            "color": cl["color"],
            "world_x": med_x,
            "world_y": med_y,
            "world_z": med_z,
            "z_rel": float(z_rel),
            "reach_r": float(r),
            "theta_arm": float(th_arm),
            "roll_tick": 500,  # Zero wrist gymnastics: Motor 2 locked level
            "aspect_ratio": avg_aspect,
            "observations": len(items),
            "total_frames": num_frames,
            "std_mm": round(std_mm, 2),
            "dest_container": "red" if cl["color"] == "red" else "green",
        })

    queue.sort(key=lambda item: item["reach_r"])
    return queue


class LogManager:
    """Thread-safe circular log buffer with monotonic IDs for incremental UI rendering."""

    def __init__(self, max_entries: int = 120):
        self.max_entries = max_entries
        self.entries: List[Dict[str, Any]] = []
        self._next_id: int = 1
        self.lock = threading.Lock()

    def log(self, level: str, msg: str):
        with self.lock:
            entry = {
                "id": self._next_id,
                "time": time.strftime("%H:%M:%S"),
                "level": level.upper(),
                "msg": msg,
            }
            self._next_id += 1
            self.entries.append(entry)
            if len(self.entries) > self.max_entries:
                self.entries.pop(0)
        print(f"[{entry['time']}] [{entry['level']}] {msg}")

    def get_logs(self) -> List[Dict[str, Any]]:
        with self.lock:
            return list(self.entries)

    def clear(self):
        with self.lock:
            self.entries.clear()


def get_available_cameras() -> List[Dict[str, Any]]:
    """
    Scans host V4L2 video nodes and enumerates active video capture streams.
    Filters out metadata nodes (stream index 1) and labels internal vs external cameras.
    """
    cameras = []
    sys_nodes = sorted(
        glob.glob("/sys/class/video4linux/video*"),
        key=lambda p: int(os.path.basename(p).replace("video", "")) if os.path.basename(p).replace("video", "").isdigit() else 999
    )
    if sys_nodes:
        for node in sys_nodes:
            bname = os.path.basename(node)
            try:
                idx = int(bname.replace("video", ""))
            except ValueError:
                continue
            name_file = os.path.join(node, "name")
            index_file = os.path.join(node, "index")
            name = "USB Camera"
            stream_idx = 0
            if os.path.exists(name_file):
                try:
                    with open(name_file, "r") as f:
                        name = f.read().strip()
                except Exception:
                    pass
            if os.path.exists(index_file):
                try:
                    with open(index_file, "r") as f:
                        stream_idx = int(f.read().strip())
                except Exception:
                    pass

            if stream_idx == 0:
                dev_path = f"/dev/{bname}"
                is_integ = any(w in name.lower() for w in ["integrated", "internal", "built-in", "facetime", "webcam"])
                is_acc = os.access(dev_path, os.R_OK | os.W_OK) if os.path.exists(dev_path) else False
                label = f"Camera {idx}: {name} ({dev_path})"
                label += " [Internal]" if is_integ else " [USB Camera]"
                cameras.append({
                    "index": idx,
                    "device": dev_path,
                    "name": name,
                    "label": label,
                    "is_integrated": is_integ,
                    "accessible": is_acc,
                })

    if not cameras:
        for i in range(4):
            dev = f"/dev/video{i}"
            if os.path.exists(dev):
                cameras.append({
                    "index": i,
                    "device": dev,
                    "name": f"Video Device {i}",
                    "label": f"Camera {i} ({dev})",
                    "is_integrated": False,
                    "accessible": os.access(dev, os.R_OK | os.W_OK),
                })
    return cameras


class AutonomousSystemManager:
    """
    Lightweight RPi 5 controller running continuous auto-watch + 5s debounce sorting,
    zero wrist roll face-first picking, non-overlapping placement slots, and strict hardware gating.
    """

    def __init__(
        self,
        camera_idx: int = 0,
        port: str = "auto",
        dry_run: bool = False,
        fps: float = 10.0,
        debounce_sec: float = 5.0,
        min_stable_frames: int = 3,
        min_alignment_pct: int = 85,
        start_threads: bool = True,
    ):
        self.camera_idx = camera_idx
        self.requested_port = port
        self.dry_run = dry_run
        self.target_fps = max(1.0, min(30.0, float(fps)))
        self.frame_interval_sec = 1.0 / self.target_fps
        self.debounce_sec = float(debounce_sec)
        self.min_stable_frames: int = max(1, int(min_stable_frames))
        self.min_alignment_pct: int = int(min_alignment_pct)
        self.logger = LogManager()

        # Hardware handles
        self.cap: Optional[cv2.VideoCapture] = None
        self.driver: Optional[XArmDriver] = None
        self.params: KinematicParameters = load_kinematic_parameters()
        self.pipeline = ArenaVisionPipeline(config_dir=os.path.join(repo_root, "config"))
        self.aligner = CameraAligner(config_dir=os.path.join(repo_root, "config"))
        self.slot_manager = PlacementSlotManager(grid_cols=2, grid_rows=2, spacing_mm=56.0)

        # Hardware & Connection State
        self.camera_connected = False
        self.camera_perm_ok = False
        self.available_cameras_cache: List[Dict[str, Any]] = []
        self.xarm_connected = False
        self.xarm_port: Optional[str] = None
        self.xarm_type: Optional[str] = None
        self.xarm_perm_ok = False

        # Frame & HUD Cache (RAM-only, no SD card writes)
        self.latest_frame: Optional[np.ndarray] = None
        self.latest_hud_frame: Optional[np.ndarray] = None
        self._hud_seq: int = 0
        self._cached_hud_seq: int = -1
        self._cached_hud_jpg: Optional[bytes] = None
        self.alignment_quality_pct: int = 0
        self.align_prompts: List[str] = []
        self.frame_lock = threading.Lock()

        # Active MJPEG viewer counter (Camera Align HUD only)
        self._viewer_lock = threading.Lock()
        self._active_camera_viewers: int = 0

        # Dynamic cube size & claw open/clamp ticks from config/xarm_hardware.yaml
        self.open_claw_tick = int((self.params.min_safe_ticks or {}).get(1, 250))
        self.clamp_claw_tick, self.cube_center_z_mm = self._load_cube_grasp_config(
            os.path.join(repo_root, "config", "xarm_hardware.yaml")
        )

        # Optical Guidance & Extrinsics + Alignment/Stability Gate
        self.aruco_reports: Dict[int, Any] = {}
        self.all_markers_locked = False
        self.camera_height_mm: Optional[float] = None
        self.depression_angle_deg: Optional[float] = None
        self.distance_to_center_mm: Optional[float] = None
        self._has_valid_homography: bool = False
        self.camera_aligned_live: bool = False
        self.camera_stable_live: bool = False
        self.camera_confirmed: bool = False
        self.stability_frames_count: int = 0
        self._recent_marker_history: List[Dict[int, Tuple[float, float]]] = []
        self._confirmed_marker_centers: Optional[Dict[int, Tuple[float, float]]] = None
        self._misaligned_since: Optional[float] = None
        self.alignment_guidance: List[str] = ["Connect overhead USB camera and bring all 4 ArUco markers (M0-M3) into view."]

        # Continuous Auto-Watch & 5s Debounce State
        self.auto_sort_enabled: bool = True
        self.is_estopped: bool = False
        self._abort_event = threading.Event()
        self.auto_state: str = "NO_CAMERA"
        self.countdown_deadline: Optional[float] = None
        self.countdown_reason: str = ""
        self._tracked_positions: List[Tuple[str, float, float]] = []
        self._consensus_buffer: List[List[DetectedCube]] = []
        self._prev_arena_gray: Optional[np.ndarray] = None
        self.skipped_positions: List[Tuple[str, float, float]] = []
        self.batch_total: int = 0
        self.batch_completed: int = 0

        # Perception & Scheduling
        self.detected_cubes: List[DetectedCube] = []
        self.target_queue: List[Dict[str, Any]] = []
        self.active_target: Optional[Dict[str, Any]] = None
        self.trajectory_step = "idle"
        self.is_executing = False
        self.last_pick_error: Optional[str] = None

        # Current joint ticks
        self.current_joint_ticks = {i: 500 for i in range(1, 7)}
        self.current_joint_ticks[1] = self.open_claw_tick

        self.running = True
        if start_threads:
            self.watchdog_thread = threading.Thread(target=self._background_watchdog_loop, daemon=True)
            self.video_thread = threading.Thread(target=self._background_video_loop, daemon=True)
            self.watchdog_thread.start()
            self.video_thread.start()

        self.logger.log("STAGE", f"RPi 5 Auto-Watch Dashboard Initialized (armed, {self.debounce_sec:.0f}s stability delay).")

    @property
    def can_use_camera(self) -> bool:
        return bool(getattr(self, "camera_connected", False))

    @property
    def can_move_arm(self) -> bool:
        if getattr(self, "dry_run", False):
            return True
        drv = getattr(self, "driver", None)
        if drv is not None and getattr(drv, "is_connected", False):
            return True
        return bool(getattr(self, "xarm_connected", False) and getattr(self, "xarm_perm_ok", False))

    def register_viewer(self, delta: int) -> None:
        with self._viewer_lock:
            self._active_camera_viewers = max(0, self._active_camera_viewers + delta)

    def has_active_camera_viewer(self) -> bool:
        with self._viewer_lock:
            return self._active_camera_viewers > 0

    # -------------------------------------------------------------------------
    # Background Hardware Watchdog Loop
    # -------------------------------------------------------------------------
    def _background_watchdog_loop(self):
        """Continuously checks device nodes, cameras, and permissions every 2.5 seconds."""
        while self.running:
            try:
                self.available_cameras_cache = get_available_cameras()
                dev_path = f"/dev/video{self.camera_idx}"
                if os.path.exists(dev_path):
                    self.camera_perm_ok = os.access(dev_path, os.R_OK | os.W_OK)
                else:
                    self.camera_perm_ok = False
                    self.camera_connected = False
                    if self.cap is not None:
                        try:
                            self.cap.release()
                        except Exception:
                            pass
                        self.cap = None

                devices = find_all_xarm_devices()
                if devices:
                    self.xarm_port = devices[0][0]
                    self.xarm_type = devices[0][1]
                    self.xarm_connected = True
                    self.xarm_perm_ok = os.access(self.xarm_port, os.R_OK | os.W_OK)
                else:
                    if self.driver is not None:
                        try:
                            self.driver.disconnect()
                        except Exception:
                            pass
                        self.driver = None
                    self.xarm_port = None
                    self.xarm_type = None
                    self.xarm_connected = False
                    self.xarm_perm_ok = False
            except Exception as e:
                self.logger.log("WARN", f"Watchdog error: {e}")

            time.sleep(2.5)

    # -------------------------------------------------------------------------
    # Continuous Auto-Watch & 5-Second Debounce Loop
    # -------------------------------------------------------------------------
    def _evaluate_alignment_and_stability(
        self,
        align_centers: Dict[int, Tuple[float, float]],
        align_metrics: Dict[str, Any],
    ) -> None:
        """Evaluates 4-marker alignment quality, directional guidance, and frame-to-frame stability."""
        role_names = {
            0: "M0 (Top-Left)",
            1: "M1 (Top-Right)",
            2: "M2 (Bottom-Left)",
            3: "M3 (Bottom-Right)",
        }

        if not align_metrics.get("detected"):
            missing = align_metrics.get("missing_markers", [0, 1, 2, 3])
            missing_labels = ", ".join(role_names.get(m, f"M{m}") for m in missing)
            self.align_prompts = [f"MISSING ARUCO: {', '.join(f'M{m}' for m in missing)}"] if missing else []
            self.alignment_quality_pct = len(align_centers) * 18
            self.camera_aligned_live = False
            self._recent_marker_history.clear()
            self.stability_frames_count = 0
            self.camera_stable_live = False
            self.alignment_guidance = [f"Bring missing marker(s) into camera view: {missing_labels}."]
            return

        self.align_prompts = list(align_metrics.get("prompts", []))
        if align_metrics.get("is_aligned"):
            self.alignment_quality_pct = 98
        elif align_metrics.get("is_close"):
            self.alignment_quality_pct = 93
        else:
            d_err = math.hypot(align_metrics.get("delta_x_mm", 0.0), align_metrics.get("delta_y_mm", 0.0))
            self.alignment_quality_pct = max(65, min(91, int(round(92 - d_err * 0.4))))

        roll_ok = abs(float(align_metrics.get("roll_deg", 0.0))) <= 8.0
        pitch_ok = 0.80 <= float(align_metrics.get("pitch_ratio", 1.0)) <= 1.25
        yaw_ok = 0.80 <= float(align_metrics.get("yaw_ratio", 1.0)) <= 1.25
        self.camera_aligned_live = (
            self.alignment_quality_pct >= self.min_alignment_pct
            and roll_ok
            and pitch_ok
            and yaw_ok
        )

        if not self.camera_aligned_live:
            self._recent_marker_history.clear()
            self.stability_frames_count = 0
            self.camera_stable_live = False
        else:
            max_jitter = max(
                (
                    math.hypot(prev[m][0] - align_centers[m][0], prev[m][1] - align_centers[m][1])
                    for prev in self._recent_marker_history
                    for m in (0, 1, 2, 3)
                ),
                default=0.0,
            )
            if max_jitter > 4.0:
                self._recent_marker_history = [dict(align_centers)]
            else:
                self._recent_marker_history.append(dict(align_centers))
                if len(self._recent_marker_history) > self.min_stable_frames:
                    self._recent_marker_history.pop(0)
            self.stability_frames_count = len(self._recent_marker_history)
            self.camera_stable_live = self.stability_frames_count >= self.min_stable_frames

        prompts_clean = [p for p in self.align_prompts if "PERFECTLY" not in p]
        if not self.camera_aligned_live:
            if not prompts_clean:
                prompts_clean = [
                    f"Adjust camera stand until alignment reaches at least {self.min_alignment_pct}% "
                    f"(currently {self.alignment_quality_pct}%)."
                ]
            self.alignment_guidance = prompts_clean
        elif not self.camera_stable_live:
            self.alignment_guidance = [
                f"Alignment good ({self.alignment_quality_pct}%) — hold camera stand steady "
                f"({self.stability_frames_count}/{self.min_stable_frames})..."
            ]
        elif not self.camera_confirmed:
            self.alignment_guidance = [
                f"Camera aligned ({self.alignment_quality_pct}%) & stable — press "
                "'Confirm Camera Aligned & Stable' to enable xArm."
            ]
        else:
            self.alignment_guidance = [f"Camera locked at {self.alignment_quality_pct}% — continuous auto-watch active."]

    def _halt_for_camera_misalignment(self, reason: str) -> None:
        """Immediately halts xArm motion and unlocks confirmation when camera alignment drifts or is lost."""
        self.camera_confirmed = False
        self._confirmed_marker_centers = None
        self._misaligned_since = None
        self._recent_marker_history.clear()
        self.stability_frames_count = 0
        self.camera_stable_live = False
        self.countdown_deadline = None
        self._consensus_buffer.clear()
        self._tracked_positions = []
        self.target_queue = []

        if self.is_executing:
            self.is_executing = False
            self._abort_event.set()
            if not self.dry_run and self.driver and self.driver.is_connected:
                try:
                    self.driver.emergency_stop()
                except Exception:
                    pass
            self.logger.log(
                "ERROR",
                f"CAMERA MISALIGNED ({reason}) — Halting xArm motion immediately! Re-align camera & confirm."
            )
        else:
            self.logger.log(
                "WARN",
                f"Camera alignment lost ({reason}) — auto-sort halted until camera is re-aligned & confirmed."
            )

        if not self.is_estopped:
            self.auto_state = "ALIGN_CAMERA"

    def _check_confirmed_alignment_drift(
        self,
        align_centers: Dict[int, Tuple[float, float]],
        now: float,
    ) -> bool:
        """Returns True if confirmed camera alignment drifted or dropped and halted the arm."""
        if not self.camera_confirmed:
            return False

        shifts = [
            math.hypot(pt[0] - self._confirmed_marker_centers[m][0], pt[1] - self._confirmed_marker_centers[m][1])
            for m, pt in align_centers.items()
            if self._confirmed_marker_centers and m in self._confirmed_marker_centers
        ]
        if any(s > 15.0 for s in shifts):
            self._halt_for_camera_misalignment(f"camera shifted {max(shifts):.0f}px")
            return True

        if self.is_executing:
            if len(align_centers) == 0:
                if self._misaligned_since is None:
                    self._misaligned_since = now
                elif (now - self._misaligned_since) >= 1.5:
                    self._halt_for_camera_misalignment("all ArUco markers lost during motion")
                    return True
            else:
                self._misaligned_since = None
            return False

        if len(align_centers) < 2:
            self._halt_for_camera_misalignment("fewer than 2 ArUco markers visible")
            return True

        if not self.camera_aligned_live:
            if self._misaligned_since is None:
                self._misaligned_since = now
            elif (now - self._misaligned_since) >= 2.0:
                self._halt_for_camera_misalignment("camera out of alignment >2s")
                return True
        else:
            self._misaligned_since = None

        return False

    def _render_hud_frame(
        self,
        frame: np.ndarray,
        corners: Any,
        ids: Any,
        cubes: Optional[List[DetectedCube]] = None,
        now: Optional[float] = None,
        align_centers: Optional[Dict[int, Tuple[float, float]]] = None,
        align_metrics: Optional[Dict[str, Any]] = None,
    ) -> None:
        now = time.time() if now is None else now
        if align_centers is None:
            align_centers = self.aligner.centers_from_aruco(corners, ids)
        if align_metrics is None:
            align_metrics = self.aligner.compute_metrics(frame.shape, align_centers)
        hud_img = self.aligner.render_hud(frame, align_metrics, align_centers)

        # Draw live status pill on the Camera Align HUD
        h, w = hud_img.shape[:2]
        if self.auto_state == "ALIGN_CAMERA" or not self.camera_confirmed:
            if self.camera_aligned_live and self.camera_stable_live:
                banner_txt = "ALIGNED & STABLE - CLICK CONFIRM ON DASHBOARD"
                banner_col = (16, 185, 129)
            elif self.camera_aligned_live:
                banner_txt = f"STABILIZING CAMERA STAND ({self.stability_frames_count}/{self.min_stable_frames})..."
                banner_col = (245, 158, 11)
            else:
                banner_txt = "CAMERA UNALIGNED - XARM HALTED"
                banner_col = (239, 68, 68)
        elif self.auto_state == "COUNTDOWN" and self.countdown_deadline is not None:
            rem = max(0.0, self.countdown_deadline - now)
            banner_txt = f"DETECTED {len(cubes or [])} OBJ | AUTO-PICK IN {rem:.1f}s"
            banner_col = (245, 158, 11)
        elif self.auto_state == "SORTING":
            banner_txt = f"AUTO-SORTING ({min(self.batch_completed + 1, max(1, self.batch_total))}/{max(1, self.batch_total)}) - {self.trajectory_step.upper()}"
            banner_col = (59, 130, 246)
        elif self.auto_state == "WAITING_FOR_XARM":
            banner_txt = f"DETECTED {len(cubes or [])} OBJ | WAITING FOR XARM CONNECTION"
            banner_col = (239, 68, 68)
        elif self.auto_state == "ESTOP":
            banner_txt = "EMERGENCY STOPPED"
            banner_col = (239, 68, 68)
        elif self.auto_state == "PAUSED":
            banner_txt = "AUTO-SORT PAUSED"
            banner_col = (100, 116, 139)
        else:
            banner_txt = "IDLE - WATCHING ARENA"
            banner_col = (16, 185, 129)

        cv2.rectangle(hud_img, (10, h - 38), (w - 10, h - 8), (15, 23, 42), -1)
        cv2.rectangle(hud_img, (10, h - 38), (w - 10, h - 8), (banner_col[2], banner_col[1], banner_col[0]), 1)
        cv2.putText(
            hud_img, banner_txt, (20, h - 18),
            cv2.FONT_HERSHEY_SIMPLEX, 0.52, (banner_col[2], banner_col[1], banner_col[0]), 2, cv2.LINE_AA
        )

        with self.frame_lock:
            self.latest_hud_frame = hud_img
            self._hud_seq += 1

    def process_auto_watch_frame(
        self,
        frame: np.ndarray,
        now: Optional[float] = None,
        render_hud: bool = False,
    ) -> None:
        """
        Processes one camera frame through alignment/stability gating and the 5s debounce state machine.
        Exposed cleanly for deterministic unit testing without camera hardware.
        """
        now = time.time() if now is None else float(now)
        with self.frame_lock:
            self.latest_frame = frame

        # Single-pass ArUco detection shared across alignment gate, extrinsics, warp, and HUD
        aruco_res = self.pipeline.detect_aruco_markers(frame)
        corners, ids = aruco_res
        marker_status = self.pipeline.verify_aruco_markers(frame, precomputed_aruco=aruco_res)
        self.aruco_reports = marker_status.get("reports", {})
        all_4 = bool(marker_status.get("all_detected", False))
        self.all_markers_locked = all_4

        align_centers = self.aligner.centers_from_aruco(corners, ids)
        align_metrics = self.aligner.compute_metrics(frame.shape, align_centers)
        self._evaluate_alignment_and_stability(align_centers, align_metrics)

        if self._check_confirmed_alignment_drift(align_centers, now):
            if render_hud:
                self._render_hud_frame(
                    frame, corners, ids, [], now=now, align_centers=align_centers, align_metrics=align_metrics
                )
            return

        if self.is_executing:
            self.auto_state = "SORTING"
            if render_hud:
                self._render_hud_frame(
                    frame, corners, ids, self.detected_cubes, now=now, align_centers=align_centers, align_metrics=align_metrics
                )
            return

        # Fixed-stand homography resilience: update when 4/4 visible, reuse cached H if briefly occluded
        if all_4:
            self.pipeline.lock_homography(False)
            extrinsics = self.pipeline.compute_camera_extrinsics(frame, precomputed_aruco=aruco_res)
            if extrinsics.get("success"):
                self.camera_height_mm = float(extrinsics.get("height_mm", 0.0))
                self.depression_angle_deg = float(extrinsics.get("depression_angle_deg", 0.0))
                self.distance_to_center_mm = float(extrinsics.get("distance_to_arena_center_mm", 0.0))
        elif self._has_valid_homography and self.pipeline.H_matrix is not None:
            self.pipeline.lock_homography(True)

        # Gate capture & 5-second auto-sort cycle until camera is aligned, stable, and user-confirmed
        if not self.camera_confirmed:
            self.countdown_deadline = None
            self._consensus_buffer.clear()
            self._tracked_positions = []
            self.target_queue = []
            self.detected_cubes = []
            self.auto_state = "ESTOP" if self.is_estopped else "ALIGN_CAMERA"
            if render_hud:
                self._render_hud_frame(
                    frame, corners, ids, [], now=now, align_centers=align_centers, align_metrics=align_metrics
                )
            return

        warped, _, raw_cubes = self.pipeline.process_frame(
            frame, draw_grid=False, precomputed_aruco=aruco_res, annotate=False
        )
        if all_4 and self.pipeline.H_matrix is not None:
            self._has_valid_homography = True

        # Detect hand / active motion inside the arena so countdown resets while placing objects
        motion_detected = False
        if warped is not None:
            small_gray = cv2.GaussianBlur(
                cv2.resize(cv2.cvtColor(warped, cv2.COLOR_BGR2GRAY), (150, 125)), (5, 5), 0
            )
            if self._prev_arena_gray is not None:
                mean_diff = float(np.mean(cv2.absdiff(small_gray, self._prev_arena_gray)))
                motion_detected = mean_diff > 6.5
            self._prev_arena_gray = small_gray

        all_pickup = [
            c for c in raw_cubes
            if c.color in ("red", "green") and self._is_in_pickup_zone(c)
        ]

        # Keep skipped positions only while the unpicked cube remains at that spot (<= 15 mm)
        self.skipped_positions = [
            (sc, sx, sy) for (sc, sx, sy) in self.skipped_positions
            if any(c.color == sc and math.hypot(c.world_x - sx, c.world_y - sy) <= 15.0 for c in all_pickup)
        ]
        valid_cubes = [
            c for c in all_pickup
            if not any(c.color == sc and math.hypot(c.world_x - sx, c.world_y - sy) <= 15.0 for (sc, sx, sy) in self.skipped_positions)
        ]
        self.detected_cubes = valid_cubes

        if not valid_cubes:
            self._tracked_positions = []
            self._consensus_buffer.clear()
            self.countdown_deadline = None
            self.countdown_reason = ""
            self.target_queue = []
            if self.is_estopped:
                self.auto_state = "ESTOP"
            elif not self.auto_sort_enabled:
                self.auto_state = "PAUSED"
            else:
                self.auto_state = "IDLE"
        else:
            # Greedy match against previous frame's cube positions (tolerance 15 mm)
            unmatched_prev = list(self._tracked_positions)
            scene_changed = len(valid_cubes) != len(unmatched_prev)
            if not scene_changed:
                for c in valid_cubes:
                    match_idx = None
                    best_d = 15.0
                    for idx, (pc, px, py) in enumerate(unmatched_prev):
                        if pc != c.color:
                            continue
                        d = math.hypot(c.world_x - px, c.world_y - py)
                        if d <= best_d:
                            best_d = d
                            match_idx = idx
                    if match_idx is None:
                        scene_changed = True
                        break
                    unmatched_prev.pop(match_idx)

            self._tracked_positions = [(c.color, float(c.world_x), float(c.world_y)) for c in valid_cubes]

            if scene_changed or motion_detected:
                self._consensus_buffer = [valid_cubes]
            else:
                self._consensus_buffer.append(valid_cubes)
                if len(self._consensus_buffer) > 25:
                    self._consensus_buffer.pop(0)

            self.target_queue = build_multiframe_consensus_queue(self._consensus_buffer, self.params)

            if self.is_estopped:
                self.auto_state = "ESTOP"
                self.countdown_deadline = None
            elif not self.auto_sort_enabled:
                self.auto_state = "PAUSED"
                self.countdown_deadline = None
            elif not self.can_move_arm:
                self.auto_state = "WAITING_FOR_XARM"
                self.countdown_deadline = None
            else:
                if self.countdown_deadline is None or scene_changed or motion_detected:
                    if self.countdown_deadline is None:
                        self.logger.log(
                            "INFO",
                            f"Detected {len(valid_cubes)} object(s) — starting {self.debounce_sec:.0f}s stability countdown."
                        )
                    elif scene_changed:
                        self.logger.log(
                            "INFO",
                            f"Object change detected ({len(valid_cubes)} object(s)) — reset countdown to {self.debounce_sec:.0f}s."
                        )
                    self.countdown_deadline = now + self.debounce_sec
                    self.countdown_reason = "motion" if motion_detected else "new_object"
                    self.auto_state = "COUNTDOWN"
                elif now >= self.countdown_deadline and self.target_queue:
                    batch_targets = list(self.target_queue)
                    self.countdown_deadline = None
                    self._consensus_buffer.clear()
                    self._tracked_positions = []
                    self.start_auto_batch(batch_targets)
                else:
                    self.auto_state = "COUNTDOWN"

        if render_hud:
            self._render_hud_frame(
                frame, corners, ids, valid_cubes, now=now, align_centers=align_centers, align_metrics=align_metrics
            )

    def _background_video_loop(self):
        """Continuously watches the arena from the fixed stand and renders HUD when viewed."""
        while self.running:
            if self.cap is None or not self.cap.isOpened():
                self._open_camera()
                if self.cap is None or not self.cap.isOpened():
                    self.camera_connected = False
                    if self.camera_confirmed:
                        self._halt_for_camera_misalignment("camera disconnected")
                    self.camera_aligned_live = False
                    self.camera_stable_live = False
                    self.stability_frames_count = 0
                    self._recent_marker_history.clear()
                    if not self.is_executing:
                        self.auto_state = "NO_CAMERA"
                        self.target_queue = []
                        self.countdown_deadline = None
                    with self.frame_lock:
                        self.latest_hud_frame = None
                        self._hud_seq += 1
                    time.sleep(0.5)
                    continue

            ret, frame = self.cap.read()
            if not ret or frame is None:
                self.camera_connected = False
                if self.camera_confirmed:
                    self._halt_for_camera_misalignment("camera signal lost")
                self.camera_aligned_live = False
                self.camera_stable_live = False
                self.stability_frames_count = 0
                self._recent_marker_history.clear()
                if not self.is_executing:
                    self.auto_state = "NO_CAMERA"
                    self.target_queue = []
                    self.countdown_deadline = None
                with self.frame_lock:
                    self.latest_hud_frame = None
                    self._hud_seq += 1
                time.sleep(0.25)
                continue

            self.camera_connected = True
            cam_viewing = self.has_active_camera_viewer()
            try:
                self.process_auto_watch_frame(frame, render_hud=cam_viewing)
            except Exception as e:
                self.logger.log("WARN", f"Auto-watch loop error: {e}")

            if cam_viewing:
                time.sleep(self.frame_interval_sec)
            elif self.auto_state == "COUNTDOWN":
                time.sleep(0.20)
            else:
                time.sleep(0.40)

    def _open_camera(self):
        """Attempts opening the selected V4L2 camera device with 1-frame buffer."""
        try:
            if self.cap is not None:
                try:
                    self.cap.release()
                except Exception:
                    pass
                self.cap = None

            dev_path = f"/dev/video{self.camera_idx}"
            if not os.path.exists(dev_path):
                self.camera_connected = False
                return

            self.cap = cv2.VideoCapture(self.camera_idx, cv2.CAP_V4L2)
            if not self.cap.isOpened():
                self.cap = cv2.VideoCapture(self.camera_idx)

            if self.cap.isOpened():
                self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                for _ in range(2):
                    self.cap.read()
                self.camera_connected = True
                self.logger.log("SUCCESS", f"Camera active on {dev_path} (640x480)")
            else:
                self.camera_connected = False
                self.logger.log("WARN", f"Failed to capture frames from {dev_path}")
        except Exception as e:
            self.camera_connected = False
            self.logger.log("WARN", f"Failed to open /dev/video{self.camera_idx}: {e}")

    # -------------------------------------------------------------------------
    # Actions & Command Handlers
    # -------------------------------------------------------------------------
    def switch_camera(self, new_idx: int) -> bool:
        """Dynamically switches active camera device index."""
        with self.frame_lock:
            if self.cap is not None:
                try:
                    self.cap.release()
                except Exception:
                    pass
                self.cap = None
            self.camera_idx = new_idx
            self.latest_frame = None
            self.latest_hud_frame = None
            self._hud_seq += 1
            self.camera_connected = False
            self._prev_arena_gray = None
            self._consensus_buffer.clear()
            self._tracked_positions = []
            self.countdown_deadline = None
            self.camera_confirmed = False
            self.camera_aligned_live = False
            self.camera_stable_live = False
            self.stability_frames_count = 0
            self._recent_marker_history.clear()
            self._confirmed_marker_centers = None
            self._misaligned_since = None
            self._has_valid_homography = False

        self._open_camera()
        self.logger.log("INFO", f"Camera switched to index {new_idx} (/dev/video{new_idx})")
        return self.camera_connected

    @staticmethod
    def _load_cube_grasp_config(hw_yaml: str) -> Tuple[int, float]:
        """Loads full-close claw clamp tick and cube center Z from xarm_hardware.yaml."""
        clamp_tick = 750
        center_z = 22.5
        try:
            with open(hw_yaml, "r") as f:
                data = yaml.safe_load(f) or {}
            arena_cfg = data.get("workspace", {}).get("picking_arena", {})
            center_z = float(arena_cfg.get("cube_center_z_mm", 22.5))
            m1_cfg = (
                data.get("manipulators", {})
                .get("xarm_1", {})
                .get("motors", {})
                .get("motor_1", {})
            )
            span_map = m1_cfg.get("claw_span_mm", {})
            if "tick" in span_map.get("fully_closed_empty", {}):
                clamp_tick = int(span_map["fully_closed_empty"]["tick"])
            elif "max_tick" in m1_cfg:
                clamp_tick = int(m1_cfg["max_tick"])
        except Exception:
            pass
        return clamp_tick, center_z

    @staticmethod
    def _is_in_pickup_zone(c: DetectedCube) -> bool:
        """Validates cube is inside the physical arena and reachable by xArm 1S."""
        return (
            18.0 <= c.world_x <= 332.0
            and 18.0 <= c.world_y <= 282.0
            and 110.0 <= c.r_mm <= 325.0
        )

    def reset_slots(self):
        """Resets occupied red/green container placement slots and skipped-cube memory."""
        self.slot_manager.reset()
        self.skipped_positions.clear()
        self.logger.log("INFO", "Container placement slots reset to 0/4 for Red and Green.")

    def connect_driver(self) -> bool:
        """Connects to physical xArm if not already connected."""
        if self.dry_run:
            return True
        if self.driver is not None and self.driver.is_connected:
            return True

        devices = find_all_xarm_devices()
        target_port = self.requested_port
        if target_port == "auto" and devices:
            target_port = devices[0][0]
        if not target_port or target_port == "auto" or not os.path.exists(target_port):
            self.xarm_connected = False
            return False

        try:
            hw_data = {}
            hw_yaml = os.path.join(repo_root, "config", "xarm_hardware.yaml")
            if os.path.exists(hw_yaml):
                with open(hw_yaml, "r") as f:
                    hw_data = yaml.safe_load(f) or {}
            arm_cfg = hw_data.get("manipulators", {}).get("xarm_1", {})
            motors_cfg = arm_cfg.get("motors", {})
            deviations = {
                sid: int(motors_cfg.get(f"motor_{sid}", {}).get("deviation", 0))
                for sid in range(1, 7)
            }
            max_dev = int(hw_data.get("manipulators", {}).get("max_deviation_ticks", 25))
            self.driver = XArmDriver(
                port=target_port,
                deviations=deviations,
                min_ticks=self.params.min_safe_ticks,
                max_ticks=self.params.max_safe_ticks,
                max_deviation_ticks=max_dev,
            )
            if self.driver.connect():
                self.xarm_connected = True
                self.xarm_port = target_port
                self.logger.log("SUCCESS", f"Connected to xArm controller on {target_port}")
                return True
        except Exception as e:
            self.logger.log("ERROR", f"Failed connecting to xArm: {e}")

        self.xarm_connected = False
        return False

    def _has_nearby_cube(
        self, target_x: float, target_y: float, min_clearance_mm: float = 85.0
    ) -> Tuple[bool, Optional[float]]:
        """Checks if another unpicked cube lies within min_clearance_mm of (target_x, target_y)."""
        nearest_dist: Optional[float] = None
        for item in self.target_queue:
            cx, cy = float(item["world_x"]), float(item["world_y"])
            d = math.hypot(cx - target_x, cy - target_y)
            if 15.0 < d < min_clearance_mm:
                if nearest_dist is None or d < nearest_dist:
                    nearest_dist = d
        return (nearest_dist is not None), nearest_dist

    def start_auto_batch(self, targets: List[Dict[str, Any]]) -> bool:
        """Starts background execution of stabilized consensus targets."""
        if self.is_executing or not self.can_move_arm or not self.camera_confirmed or self.is_estopped or not targets:
            return False
        self.is_executing = True
        self.auto_state = "SORTING"
        self.batch_total = len(targets)
        self.batch_completed = 0
        self._abort_event.clear()
        threading.Thread(target=self._run_auto_batch, args=(targets,), daemon=True).start()
        return True

    def _run_auto_batch(self, targets: List[Dict[str, Any]]) -> None:
        try:
            if not self.connect_driver():
                self.logger.log("ERROR", "Cannot sort: xArm connection failed.")
                return
            for idx, target in enumerate(targets):
                if not self.running or self._abort_event.is_set() or self.is_estopped or not self.can_move_arm:
                    break
                self.target_queue = targets[idx:]
                self.execute_pick_target(target, _managed_batch=True)
                if self._abort_event.is_set() or self.is_estopped:
                    break
                self.batch_completed = idx + 1
                if self._abort_event.wait(0.3):
                    break
        finally:
            aborted = self.is_estopped or self._abort_event.is_set()
            if not aborted:
                self.target_queue = []
                self.logger.log(
                    "SUCCESS",
                    f"Batch complete ({self.batch_completed}/{self.batch_total}) — resuming continuous arena watch."
                )
                self._abort_event.wait(0.6)
                with self.frame_lock:
                    if self.cap is not None and self.cap.isOpened():
                        for _ in range(3):
                            self.cap.read()
                    self._prev_arena_gray = None
                if not self.is_estopped:
                    self.auto_state = "IDLE" if self.auto_sort_enabled else "PAUSED"
            self.is_executing = False
            self.active_target = None

    def execute_pick_target(self, target: Dict[str, Any], _managed_batch: bool = False):
        """
        Executes upright base-yaw face-first pick & rear-flip placement with zero wrist roll
        and interruptible E-Stop abort.
        """
        if not self.can_move_arm:
            self.last_pick_error = "xArm is disconnected."
            self.logger.log("WARN", "Cannot execute pick: xArm is disconnected.")
            return

        abort_ev = getattr(self, "_abort_event", None)
        if abort_ev is None:
            abort_ev = threading.Event()
            self._abort_event = abort_ev

        if not _managed_batch:
            self.is_executing = True
            abort_ev.clear()

        self.active_target = target
        self.last_pick_error = None

        color = target["color"]
        r = target["reach_r"]
        pick_r = r + 1.5  # +1.5mm radial backlash/flex trim to prevent 1-2mm pick shortfall
        theta = target["theta_arm"]
        roll_tick = 500   # Zero wrist gymnastics: always keep Motor 2 level
        dest = target["dest_container"]

        self.logger.log("STAGE", f"Executing Sort for {color.upper()} Block at r={r:.1f}mm (pick_r={pick_r:.1f}mm), th={theta:+.1f}°")

        def _check_abort():
            if abort_ev.is_set() or getattr(self, "is_estopped", False) or not self.is_executing or not self.running:
                raise _ExecutionAborted()

        def dispatch(ticks: Dict[int, int], move_time_ms: int = 600):
            _check_abort()
            self.current_joint_ticks = dict(ticks)
            if not self.dry_run and self.driver and self.driver.is_connected:
                self.driver.set_servo_positions(ticks, duration_ms=move_time_ms)
            if abort_ev.wait(timeout=(move_time_ms / 1000.0) + 0.08):
                raise _ExecutionAborted()
            _check_abort()

        try:
            # Phase 1a: Rotate base (M6) while upright so xArm directly faces the object first
            standoff_ik = solve_ik(r=pick_r, theta=theta, z=80.0, roll_tick=roll_tick, params=self.params, compensate_sag=True)
            if not standoff_ik.success:
                self.last_pick_error = f"Standoff IK failed: {standoff_ik.message}"
                self.logger.log("ERROR", f"  {self.last_pick_error}")
                if hasattr(self, "skipped_positions") and "world_x" in target and "world_y" in target:
                    self.skipped_positions.append((color, float(target["world_x"]), float(target["world_y"])))
                self.trajectory_step = "idle"
                return

            target_m6 = standoff_ik.ticks[6]
            if abs(self.current_joint_ticks.get(6, 500) - target_m6) >= 8:
                self.trajectory_step = "face"
                face_ticks = {1: self.open_claw_tick, 2: 500, 3: 500, 4: 500, 5: 500, 6: target_m6}
                self.logger.log("INFO", f"  Phase 1a: Rotating Base to Face Object (M6 -> {target_m6}, Wrist Roll=500)")
                dispatch(face_ticks, 420)

            # Phase 1b: Overhead Hover Standoff
            self.trajectory_step = "hover"
            ticks = dict(standoff_ik.ticks)
            ticks[1] = self.open_claw_tick
            ticks[2] = 500
            self.logger.log("INFO", f"  Phase 1b: Overhead Standoff (Z=80mm) -> Ticks {ticks}")
            dispatch(ticks, 700)

            # Phase 2: Pure Vertical Plunge
            base_pick_z = float(target.get("z_rel", float(target.get("world_z", self.cube_center_z_mm)) - 5.0))
            pick_z = max(14.0, base_pick_z - 1.5)
            self.trajectory_step = "plunge"
            pick_ik = solve_ik(r=pick_r, theta=theta, z=pick_z, roll_tick=roll_tick, params=self.params, compensate_sag=True)
            if not pick_ik.success:
                self.last_pick_error = f"Pick IK failed: {pick_ik.message}"
                self.logger.log("ERROR", f"  {self.last_pick_error}")
                if hasattr(self, "skipped_positions") and "world_x" in target and "world_y" in target:
                    self.skipped_positions.append((color, float(target["world_x"]), float(target["world_y"])))
                self.trajectory_step = "idle"
                return
            ticks = dict(pick_ik.ticks)
            ticks[1] = self.open_claw_tick
            ticks[2] = 500
            self.logger.log("INFO", f"  Phase 2: Vertical Plunge (Z_rel={pick_z:.1f}mm, Roll=500) -> Ticks {ticks}")
            dispatch(ticks, 700)

            if not self.dry_run and self.driver and self.driver.is_connected:
                if abort_ev.wait(0.10):
                    raise _ExecutionAborted()
                actual_pos = self.driver.get_servo_positions()
                if actual_pos:
                    min_safe = self.params.min_safe_ticks or {i: 150 for i in range(1, 7)}
                    max_safe = self.params.max_safe_ticks or {i: 850 for i in range(1, 7)}
                    trim_ticks = dict(ticks)
                    max_err = 0
                    for mid in (3, 4, 5, 6):
                        err = int(ticks[mid]) - int(actual_pos.get(mid, ticks[mid]))
                        if abs(err) >= 2:
                            corr = max(-12, min(12, err))
                            trim_ticks[mid] = max(min_safe.get(mid, 150), min(max_safe.get(mid, 850), ticks[mid] + corr))
                            max_err = max(max_err, abs(err))
                    if max_err >= 2:
                        self.logger.log("INFO", f"  Closed-loop trim (max err {max_err} ticks) -> {trim_ticks}")
                        dispatch(trim_ticks, 220)
                        if abort_ev.wait(0.10):
                            raise _ExecutionAborted()

            # Phase 3: Firm Clamping
            self.trajectory_step = "clamp"
            clamp_ticks = dict(self.current_joint_ticks)
            clamp_ticks[1] = self.clamp_claw_tick
            clamp_ticks[2] = 500
            self.logger.log("INFO", f"  Phase 3: Firm Grip Clamping at {self.clamp_claw_tick} ticks")
            dispatch(clamp_ticks, 600)

            empty_threshold = 650

            def _read_m1_position(label: str) -> Optional[int]:
                pos = self.driver.read_servo_position(1, timeout_sec=0.25)
                if pos is None:
                    pos_map = self.driver.get_servo_positions() or {}
                    pos = pos_map.get(1)
                self.logger.log("INFO", f"  {label}: Motor 1 readback = {pos} ticks (empty >= {empty_threshold})")
                return int(pos) if pos is not None else None

            def _abort_empty_pick(msg: str):
                self.last_pick_error = msg
                self.logger.log("ERROR", f"  {msg}")
                if hasattr(self, "skipped_positions") and "world_x" in target and "world_y" in target:
                    self.skipped_positions.append((color, float(target["world_x"]), float(target["world_y"])))
                reopen_ticks = dict(self.current_joint_ticks)
                reopen_ticks[1] = self.open_claw_tick
                dispatch(reopen_ticks, 300)
                home_ticks = {1: self.open_claw_tick, 2: 500, 3: 500, 4: 500, 5: 500, 6: 500}
                dispatch(home_ticks, 700)
                self.trajectory_step = "idle"

            if not self.dry_run and self.driver and self.driver.is_connected:
                if abort_ev.wait(0.10):
                    raise _ExecutionAborted()
                m1_actual = _read_m1_position("Grip verify")
                if m1_actual is not None and m1_actual >= empty_threshold:
                    has_neighbor, neighbor_dist = self._has_nearby_cube(
                        float(target["world_x"]), float(target["world_y"]), min_clearance_mm=85.0
                    )
                    if has_neighbor:
                        _abort_empty_pick(
                            f"Could not pick {color.upper()} block (M1={m1_actual} empty); "
                            f"skipping retry to avoid displacing nearby cube ({neighbor_dist:.0f}mm away)."
                        )
                        return

                    retry_z = max(12.5, pick_z - 2.0)
                    self.logger.log("WARN", f"  Empty claw (M1={m1_actual}>={empty_threshold}); retrying once at Z_rel={retry_z:.1f}mm...")
                    reopen_ticks = dict(self.current_joint_ticks)
                    reopen_ticks[1] = self.open_claw_tick
                    dispatch(reopen_ticks, 300)

                    retry_ik = solve_ik(r=pick_r, theta=theta, z=retry_z, roll_tick=roll_tick, params=self.params, compensate_sag=True)
                    if retry_ik.success:
                        rticks = dict(retry_ik.ticks)
                        rticks[1] = self.open_claw_tick
                        rticks[2] = 500
                        dispatch(rticks, 500)
                        rclamp = dict(rticks)
                        rclamp[1] = self.clamp_claw_tick
                        dispatch(rclamp, 600)
                        if abort_ev.wait(0.10):
                            raise _ExecutionAborted()
                        m1_retry = _read_m1_position("Retry grip verify")
                        if m1_retry is not None and m1_retry >= empty_threshold:
                            _abort_empty_pick(f"Could not pick {color.upper()} block after 1 retry (M1={m1_retry} empty).")
                            return
                        self.logger.log("SUCCESS", f"  Retry grasp confirmed (M1={m1_retry} ticks).")

            # Phase 4: Vertical Extraction Lift
            self.trajectory_step = "lift"
            lift_ik = solve_ik(r=pick_r, theta=theta, z=90.0, roll_tick=roll_tick, params=self.params, compensate_sag=True)
            if lift_ik.success:
                ticks = dict(lift_ik.ticks)
                ticks[1] = self.clamp_claw_tick
                ticks[2] = 500
                self.logger.log("INFO", "  Phase 4: Vertical Lift to Z=90mm")
                dispatch(ticks, 600)

            if not self.dry_run and self.driver and self.driver.is_connected:
                if abort_ev.wait(0.08):
                    raise _ExecutionAborted()
                m1_lift = _read_m1_position("Post-lift grip verify")
                if m1_lift is not None and m1_lift >= empty_threshold:
                    _abort_empty_pick(f"Could not pick {color.upper()} block (slipped during lift, M1={m1_lift} empty).")
                    return

            _check_abort()

            # Allocate distinct non-overlapping container slot only after grasp is confirmed
            slot_idx, dx_slot, dy_slot = self.slot_manager.allocate_slot(color)
            drop_target = get_compartment_target(
                color=color,
                arm_id="xarm_1",
                slot_offset_xy=(dx_slot, dy_slot),
                slot_index=slot_idx,
            )
            drop_ticks = (
                drop_target.get("ik_ticks")
                if drop_target
                else {1: 250, 2: 500, 3: 140, 4: 629, 5: 347, 6: 650 if color == "red" else 354}
            )
            slot_world = drop_target["world_xyz"] if drop_target else {"x": 0.0, "y": 0.0, "z": 45.0}

            # Phase 5: High Rear-Facing Transit Over Shoulder
            self.trajectory_step = "rear"
            transit_ticks = {1: self.clamp_claw_tick, 2: 500, 3: 350, 4: 500, 5: 450, 6: drop_ticks[6]}
            self.logger.log(
                "INFO",
                f"  Phase 5: Rear Transit -> {dest.upper()} Slot #{(slot_idx % 4) + 1} "
                f"(X={slot_world['x']:.1f}, Y={slot_world['y']:.1f}, M6={drop_ticks[6]})"
            )
            dispatch(transit_ticks, 700)

            # Phase 6: Container Descent & Release
            self.trajectory_step = "drop"
            target_drop = dict(drop_ticks)
            target_drop[1] = self.clamp_claw_tick
            target_drop[2] = 500
            dispatch(target_drop, 650)

            target_drop[1] = self.open_claw_tick
            self.logger.log(
                "SUCCESS",
                f"  Phase 6: Released into {dest.upper()} Slot #{(slot_idx % 4) + 1} "
                f"({self.slot_manager.get_status()[color]['occupied']}/{self.slot_manager.capacity_per_color})."
            )
            dispatch(target_drop, 350)

            # Clear container vertically via high rear-transit before returning home
            transit_ticks[1] = self.open_claw_tick
            dispatch(transit_ticks, 450)

            # Phase 7: Home Pose Reset
            self.trajectory_step = "home"
            home_ticks = {1: self.open_claw_tick, 2: 500, 3: 500, 4: 500, 5: 500, 6: 500}
            dispatch(home_ticks, 700)
            self.trajectory_step = "idle"

        except _ExecutionAborted:
            self.trajectory_step = "ESTOP" if getattr(self, "is_estopped", False) else "idle"
            self.logger.log("WARN", "  Motion halted immediately.")
        except Exception as e:
            self.logger.log("ERROR", f"Execution error: {e}")
        finally:
            if not _managed_batch:
                self.is_executing = False
                self.active_target = None

    def confirm_camera_alignment(self) -> Tuple[bool, str]:
        """Locks aligned & stable camera view so the capture + 5s auto-sort cycle can run."""
        if not self.can_use_camera:
            msg = "Cannot confirm: camera is disconnected."
            self.logger.log("WARN", msg)
            return False, msg
        if not self.camera_aligned_live:
            guide = "; ".join(self.alignment_guidance) or "Adjust camera stand."
            msg = f"Camera is not aligned yet ({self.alignment_quality_pct}% < {self.min_alignment_pct}%). {guide}"
            self.logger.log("WARN", msg)
            return False, msg
        if not self.camera_stable_live or not self._recent_marker_history:
            msg = (
                f"Camera is not stable yet ({self.stability_frames_count}/{self.min_stable_frames} steady frames) "
                "— hold stand still."
            )
            self.logger.log("WARN", msg)
            return False, msg

        self._confirmed_marker_centers = dict(self._recent_marker_history[-1])
        with self.frame_lock:
            latest = self.latest_frame.copy() if self.latest_frame is not None else None
        if latest is not None:
            self.pipeline.lock_homography(False)
            ar = self.pipeline.detect_aruco_markers(latest)
            undist_ar = self.pipeline._undistort_aruco_corners(latest.shape, ar)
            self.pipeline.calibrate_homography(
                self.pipeline.undistort(latest), force_update=True, precomputed_aruco=undist_ar
            )
            self.pipeline.compute_camera_extrinsics(latest, precomputed_aruco=ar)
            if self.pipeline.H_matrix is not None:
                self._has_valid_homography = True

        self.camera_confirmed = True
        self._misaligned_since = None
        self.countdown_deadline = None
        self._prev_arena_gray = None
        if self.is_estopped:
            self.auto_state = "ESTOP"
        elif not self.auto_sort_enabled:
            self.auto_state = "PAUSED"
        else:
            self.auto_state = "IDLE"
        msg = f"Camera aligned ({self.alignment_quality_pct}%) & locked — 5s auto-sort cycle active!"
        self.logger.log("SUCCESS", msg)
        return True, msg

    def unlock_camera_alignment(self) -> Tuple[bool, str]:
        """Unlocks camera for stand re-alignment and halts xArm auto-sorting."""
        if self.is_executing:
            self._abort_event.set()
            self.is_executing = False
        self.camera_confirmed = False
        self._confirmed_marker_centers = None
        self.countdown_deadline = None
        self._consensus_buffer.clear()
        self._tracked_positions = []
        self.target_queue = []
        if not self.is_estopped:
            self.auto_state = "ALIGN_CAMERA" if self.can_use_camera else "NO_CAMERA"
        msg = "Camera unlocked for re-alignment — xArm auto-sort halted."
        self.logger.log("INFO", msg)
        return True, msg

    def toggle_auto_sort(self, enable: Optional[bool] = None) -> Tuple[bool, str]:
        """Pauses or resumes continuous auto-sorting (also clears E-Stop state on resume)."""
        want = (not self.auto_sort_enabled or self.is_estopped) if enable is None else bool(enable)
        if want:
            if not self.can_move_arm:
                msg = "Cannot enable Auto-Sort: xArm is disconnected."
                self.logger.log("WARN", msg)
                return False, msg
            self.is_estopped = False
            self._abort_event.clear()
            if self.driver is not None:
                self.driver.is_estopped = False
            self.skipped_positions.clear()
            self.auto_sort_enabled = True
            self.countdown_deadline = None
            self.trajectory_step = "idle"
            if not self.can_use_camera:
                self.auto_state = "NO_CAMERA"
            elif not self.camera_confirmed:
                self.auto_state = "ALIGN_CAMERA"
            else:
                self.auto_state = "IDLE"
            msg = "Auto-Sort ARMED — watching arena for objects." if self.camera_confirmed else "Auto-Sort ARMED — align & confirm camera to begin sorting."
            self.logger.log("SUCCESS", msg)
            return True, msg

        self.auto_sort_enabled = False
        self.countdown_deadline = None
        if not self.is_executing and not self.is_estopped:
            self.auto_state = "PAUSED"
        msg = "Auto-Sort PAUSED."
        self.logger.log("INFO", msg)
        return True, msg

    def emergency_stop(self):
        """Immediately halts all motion, cancels pending batches, pauses auto-sort, and cuts torque."""
        self.is_estopped = True
        self.auto_sort_enabled = False
        self.is_executing = False
        self._abort_event.set()
        self.active_target = None
        self.countdown_deadline = None
        self._consensus_buffer.clear()
        self._tracked_positions = []
        self.target_queue = []
        self.auto_state = "ESTOP"
        self.trajectory_step = "ESTOP"
        if not self.dry_run and self.driver and self.driver.is_connected:
            try:
                self.driver.emergency_stop()
            except Exception:
                pass
        self.logger.log("ERROR", "EMERGENCY STOP TRIGGERED — All arm motion and auto-sorting halted!")

    def home_pose(self) -> Tuple[bool, str]:
        """Sends arm to neutral tucked home position (gated on xArm connection)."""
        if not self.can_move_arm:
            msg = "Cannot move to Home Pose: xArm is disconnected."
            self.logger.log("WARN", msg)
            return False, msg

        if self.is_executing:
            self._abort_event.set()
            self.is_executing = False
            time.sleep(0.1)

        if not self.connect_driver():
            msg = "Cannot move to Home Pose: failed to connect to xArm."
            self.logger.log("ERROR", msg)
            return False, msg

        self.is_estopped = False
        self._abort_event.clear()
        if self.driver is not None:
            self.driver.is_estopped = False

        home_ticks = {1: self.open_claw_tick, 2: 500, 3: 500, 4: 500, 5: 500, 6: 500}
        self.current_joint_ticks = dict(home_ticks)
        if not self.dry_run and self.driver and self.driver.is_connected:
            self.driver.set_servo_positions(home_ticks, duration_ms=750)
        self.trajectory_step = "idle"
        if not self.is_executing:
            if not self.can_use_camera:
                self.auto_state = "NO_CAMERA"
            elif not self.camera_confirmed:
                self.auto_state = "ALIGN_CAMERA"
            else:
                self.auto_state = "IDLE" if self.auto_sort_enabled else "PAUSED"
        msg = "Moved arm to Home Pose."
        self.logger.log("INFO", msg)
        return True, msg


# Global Manager Instance
MANAGER: Optional[AutonomousSystemManager] = None


class DashboardHTTPHandler(BaseHTTPRequestHandler):

    def log_message(self, format, *args):
        return

    def do_GET(self):
        global MANAGER
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path

        if path in ("/", "/index.html"):
            html_path = os.path.join(repo_root, "tools", "dashboard_ui", "index.html")
            try:
                with open(html_path, "rb") as f:
                    content = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(content)))
                self.end_headers()
                self.wfile.write(content)
            except Exception as e:
                self.send_error(500, f"Error reading index.html: {e}")
            return

        elif path == "/api/cameras":
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            cams = get_available_cameras()
            if MANAGER:
                MANAGER.available_cameras_cache = cams
            payload = {
                "active_camera_idx": MANAGER.camera_idx if MANAGER else 0,
                "cameras": cams,
            }
            self.wfile.write(json.dumps(payload).encode("utf-8"))
            return

        elif path == "/api/status":
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()

            cams = MANAGER.available_cameras_cache if (MANAGER and MANAGER.available_cameras_cache) else []
            active_cam = next((c for c in cams if c["index"] == (MANAGER.camera_idx if MANAGER else 0)), None)

            rem_sec = None
            if MANAGER and MANAGER.auto_state == "COUNTDOWN" and MANAGER.countdown_deadline is not None:
                rem_sec = round(max(0.0, MANAGER.countdown_deadline - time.time()), 1)

            status_payload = {
                "camera_connected": MANAGER.camera_connected if MANAGER else False,
                "can_use_camera": MANAGER.can_use_camera if MANAGER else False,
                "camera_idx": MANAGER.camera_idx if MANAGER else 0,
                "camera_perm_ok": MANAGER.camera_perm_ok if MANAGER else False,
                "active_camera": active_cam,
                "available_cameras": cams,
                "xarm_connected": MANAGER.xarm_connected if MANAGER else False,
                "can_move_arm": MANAGER.can_move_arm if MANAGER else False,
                "xarm_port": MANAGER.xarm_port if MANAGER else None,
                "xarm_type": getattr(MANAGER, "xarm_type", None) if MANAGER else None,
                "xarm_perm_ok": MANAGER.xarm_perm_ok if MANAGER else False,
                "dry_run": MANAGER.dry_run if MANAGER else False,
                "auto_sort_enabled": MANAGER.auto_sort_enabled if MANAGER else False,
                "is_estopped": MANAGER.is_estopped if MANAGER else False,
                "auto_state": MANAGER.auto_state if MANAGER else "NO_CAMERA",
                "countdown_remaining_sec": rem_sec,
                "countdown_reason": MANAGER.countdown_reason if MANAGER else "",
                "debounce_sec": MANAGER.debounce_sec if MANAGER else 5.0,
                "batch_completed": MANAGER.batch_completed if MANAGER else 0,
                "batch_total": MANAGER.batch_total if MANAGER else 0,
                "alignment_quality_pct": MANAGER.alignment_quality_pct if MANAGER else 0,
                "align_prompts": MANAGER.align_prompts if MANAGER else [],
                "camera_aligned_live": MANAGER.camera_aligned_live if MANAGER else False,
                "camera_stable_live": MANAGER.camera_stable_live if MANAGER else False,
                "camera_confirmed": MANAGER.camera_confirmed if MANAGER else False,
                "stability_frames": MANAGER.stability_frames_count if MANAGER else 0,
                "min_stable_frames": MANAGER.min_stable_frames if MANAGER else 3,
                "min_alignment_pct": MANAGER.min_alignment_pct if MANAGER else 85,
                "alignment_guidance": MANAGER.alignment_guidance if MANAGER else [],
                "clamp_claw_tick": MANAGER.clamp_claw_tick if MANAGER else 750,
                "cube_center_z_mm": MANAGER.cube_center_z_mm if MANAGER else 22.5,
                "all_markers_locked": MANAGER.all_markers_locked if MANAGER else False,
                "camera_height_mm": MANAGER.camera_height_mm if MANAGER else None,
                "depression_angle_deg": MANAGER.depression_angle_deg if MANAGER else None,
                "aruco_reports": MANAGER.aruco_reports if MANAGER else {},
                "target_queue": MANAGER.target_queue if MANAGER else [],
                "slot_status": MANAGER.slot_manager.get_status() if MANAGER else {"red": {"occupied": 0, "capacity": 4}, "green": {"occupied": 0, "capacity": 4}},
                "trajectory_step": MANAGER.trajectory_step if MANAGER else "idle",
                "is_executing": MANAGER.is_executing if MANAGER else False,
                "last_pick_error": MANAGER.last_pick_error if MANAGER else None,
                "logs": MANAGER.logger.get_logs() if MANAGER else [],
            }
            self.wfile.write(json.dumps(status_payload).encode("utf-8"))
            return

        elif path == "/stream/camera":
            self.handle_mjpeg_stream()
            return

        else:
            self.send_error(404, "Endpoint not found.")

    def do_POST(self):
        global MANAGER
        if self.path == "/api/action":
            content_length = int(self.headers.get("Content-Length", 0))
            body = self.rfile.read(content_length)
            try:
                data = json.loads(body.decode("utf-8"))
                action = data.get("action")

                res: Dict[str, Any] = {"success": True, "message": ""}
                if action == "toggle_auto_sort":
                    ok, msg = MANAGER.toggle_auto_sort()
                    res = {"success": ok, "message": msg}
                elif action == "pause_auto_sort":
                    ok, msg = MANAGER.toggle_auto_sort(enable=False)
                    res = {"success": ok, "message": msg}
                elif action == "resume_auto_sort":
                    ok, msg = MANAGER.toggle_auto_sort(enable=True)
                    res = {"success": ok, "message": msg}
                elif action == "confirm_camera":
                    ok, msg = MANAGER.confirm_camera_alignment()
                    res = {"success": ok, "message": msg}
                elif action == "realign_camera":
                    ok, msg = MANAGER.unlock_camera_alignment()
                    res = {"success": ok, "message": msg}
                elif action == "reset_slots":
                    MANAGER.reset_slots()
                    res = {"success": True, "message": "Container slots reset to 0/4."}
                elif action == "clear_logs":
                    MANAGER.logger.clear()
                    res = {"success": True, "message": ""}
                elif action in ("switch_camera", "set_camera"):
                    new_idx = int(data.get("camera_idx", data.get("index", 0)))
                    ok = MANAGER.switch_camera(new_idx)
                    res = {"success": ok, "message": f"Switched to camera index {new_idx}"}
                elif action == "estop":
                    MANAGER.emergency_stop()
                    res = {"success": True, "message": "Emergency stop triggered."}
                elif action == "home":
                    ok, msg = MANAGER.home_pose()
                    res = {"success": ok, "message": msg}
                elif action == "check_hardware":
                    MANAGER._open_camera()
                    MANAGER.connect_driver()
                    res = {"success": True, "message": "Hardware re-probed."}
                else:
                    res = {"success": False, "message": f"Unsupported action: {action}"}

                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(json.dumps(res).encode("utf-8"))
            except Exception as e:
                self.send_error(500, f"Error processing action: {e}")

    def handle_mjpeg_stream(self):
        """Generates on-demand multipart JPEG stream for Camera Align HUD with caching."""
        if MANAGER:
            MANAGER.register_viewer(+1)

        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache, private")
        self.end_headers()

        disconnected_jpg: Optional[bytes] = None
        sleep_sec = MANAGER.frame_interval_sec if MANAGER else 0.1

        try:
            while MANAGER is None or MANAGER.running:
                jpeg_bytes: Optional[bytes] = None
                if MANAGER and MANAGER.camera_connected:
                    with MANAGER.frame_lock:
                        frame = MANAGER.latest_hud_frame if MANAGER.latest_hud_frame is not None else MANAGER.latest_frame
                        if frame is not None:
                            if MANAGER._cached_hud_seq == MANAGER._hud_seq and MANAGER._cached_hud_jpg is not None:
                                jpeg_bytes = MANAGER._cached_hud_jpg
                            else:
                                ret, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
                                if ret:
                                    jpeg_bytes = buf.tobytes()
                                    MANAGER._cached_hud_jpg = jpeg_bytes
                                    MANAGER._cached_hud_seq = MANAGER._hud_seq

                if jpeg_bytes is None:
                    if disconnected_jpg is None:
                        placeholder = np.full((300, 480, 3), 20, dtype=np.uint8)
                        cv2.putText(
                            placeholder, "CAMERA DISCONNECTED", (80, 145),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (100, 100, 220), 2, cv2.LINE_AA
                        )
                        cv2.putText(
                            placeholder, "Connect USB webcam & click Re-Probe", (75, 180),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (140, 140, 160), 1, cv2.LINE_AA
                        )
                        ok, buf = cv2.imencode(".jpg", placeholder, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
                        disconnected_jpg = buf.tobytes() if ok else b""
                    jpeg_bytes = disconnected_jpg

                if jpeg_bytes:
                    self.wfile.write(b"--frame\r\n")
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Content-Length", str(len(jpeg_bytes)))
                    self.end_headers()
                    self.wfile.write(jpeg_bytes)
                    self.wfile.write(b"\r\n")

                time.sleep(sleep_sec)
        except (BrokenPipeError, ConnectionResetError):
            pass
        finally:
            if MANAGER:
                MANAGER.register_viewer(-1)


def _get_local_ips() -> List[str]:
    ips: List[str] = []
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        if ip:
            ips.append(ip)
    except Exception:
        pass
    return ips


def main():
    global MANAGER
    parser = argparse.ArgumentParser(description="xArm 1S Autonomous System Web Dashboard (RPi 5 Auto-Watch)")
    parser.add_argument("--port", type=int, default=8080, help="Web server port (default: 8080)")
    parser.add_argument("--camera", type=int, default=0, help="Camera index (default: 0)")
    parser.add_argument("--serial_port", type=str, default="auto", help="Serial/HID port (default: auto)")
    parser.add_argument("--fps", type=float, default=10.0, help="Vision & MJPEG target FPS (default: 10)")
    parser.add_argument("--debounce", type=float, default=5.0, help="Stability countdown seconds before auto-pick (default: 5.0)")
    parser.add_argument("--dry-run", action="store_true", help="Run in simulation mode without moving physical servos")
    args = parser.parse_args()

    MANAGER = AutonomousSystemManager(
        camera_idx=args.camera,
        port=args.serial_port,
        dry_run=args.dry_run,
        fps=args.fps,
        debounce_sec=args.debounce,
    )

    port = args.port
    server = None
    for attempt_port in [port, port + 1, port + 2, 8000, 8081]:
        try:
            server = ThreadingHTTPServer(("0.0.0.0", attempt_port), DashboardHTTPHandler)
            port = attempt_port
            break
        except OSError:
            continue

    if not server:
        print(f"Failed to bind HTTP server to any port near {args.port}.")
        sys.exit(1)

    hostname = socket.gethostname()
    ips = _get_local_ips()
    print("\n" + "=" * 72)
    print("  xArm 1S Autonomous Dashboard (RPi 5 Continuous Auto-Watch)")
    print(f"  mDNS URL : http://{hostname}.local:{port}")
    for ip in ips:
        print(f"  LAN URL  : http://{ip}:{port}")
    print(f"  Local URL: http://localhost:{port}")
    print("=" * 72 + "\n")

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down dashboard...")
    finally:
        if MANAGER:
            MANAGER.running = False
            if MANAGER.cap:
                MANAGER.cap.release()
            if MANAGER.driver:
                MANAGER.driver.disconnect()


if __name__ == "__main__":
    main()
