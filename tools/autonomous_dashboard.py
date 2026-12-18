#!/usr/bin/env python3
"""
xArm 1S Autonomous System Web Dashboard (Raspberry Pi 5 Standalone Edition).

Lightweight browser interface for the autonomous sorting pipeline:
  - Background Hardware Watchdog (Camera & xArm serial/HID probing, permissions check)
  - Hand-Held / Overhead Camera Assist HUD (single-pass ArUco lock, height & tilt guidance)
  - "Snap & Lock" stationary multi-frame consensus in RAM (no SD card writes)
  - Golden Zone Perception & Dynamic Wrist Roll orientation analysis
  - Nearest-First pick-and-place sequencing with non-overlapping container slots
  - On-demand MJPEG streaming & JPEG frame caching for low RPi 5 CPU/RAM usage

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


def build_multiframe_consensus_queue(
    per_frame_cubes: List[List[DetectedCube]],
    params: KinematicParameters,
    cluster_radius_mm: float = 25.0,
) -> List[Dict[str, Any]]:
    """
    Aggregates cube detections across multiple captured frames using spatial clustering
    and median coordinate estimation to reject handheld shake and outlier detections.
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

        rolls = [int(item.gripper_roll_tick) for item in items]
        roll_tick = int(round(float(np.median(rolls))))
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
            "roll_tick": roll_tick,
            "aspect_ratio": avg_aspect,
            "observations": len(items),
            "total_frames": num_frames,
            "std_mm": round(std_mm, 2),
            "dest_container": "red" if cl["color"] == "red" else "green",
        })

    queue.sort(key=lambda item: item["reach_r"])
    return queue


class LogManager:
    """Thread-safe circular log buffer for live console streaming."""

    def __init__(self, max_entries: int = 120):
        self.max_entries = max_entries
        self.entries: List[Dict[str, str]] = []
        self.lock = threading.Lock()

    def log(self, level: str, msg: str):
        entry = {
            "time": time.strftime("%H:%M:%S"),
            "level": level.upper(),
            "msg": msg,
        }
        with self.lock:
            self.entries.append(entry)
            if len(self.entries) > self.max_entries:
                self.entries.pop(0)
        print(f"[{entry['time']}] [{entry['level']}] {msg}")

    def get_logs(self) -> List[Dict[str, str]]:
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
    Lightweight RPi 5 controller managing camera capture, single-pass ArUco perception,
    non-overlapping placement slots, and xArm hardware execution.
    """

    def __init__(
        self,
        camera_idx: int = 0,
        port: str = "auto",
        dry_run: bool = False,
        fps: float = 10.0,
        start_threads: bool = True,
    ):
        self.camera_idx = camera_idx
        self.requested_port = port
        self.dry_run = dry_run
        self.target_fps = max(1.0, min(30.0, float(fps)))
        self.frame_interval_sec = 1.0 / self.target_fps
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
        self.camera_perm_ok = True
        self.available_cameras_cache: List[Dict[str, Any]] = []
        self.xarm_connected = False
        self.xarm_port: Optional[str] = None
        self.xarm_type: Optional[str] = None
        self.xarm_perm_ok = False

        # Frame & Multi-Snapshot Consensus State (RAM-only, no SD card writes)
        self.latest_frame: Optional[np.ndarray] = None
        self.latest_hud_frame: Optional[np.ndarray] = None
        self.latest_warped: Optional[np.ndarray] = None
        self._hud_seq: int = 0
        self._warped_seq: int = 0
        self._cached_hud_seq: int = -1
        self._cached_hud_jpg: Optional[bytes] = None
        self._cached_warped_seq: int = -1
        self._cached_warped_jpg: Optional[bytes] = None

        self.is_locked = False
        self.captured_frames: List[Dict[str, Any]] = []
        self.target_capture_count: int = 4
        self.alignment_quality_pct: int = 0
        self.align_prompts: List[str] = []
        self.frame_lock = threading.Lock()

        # Active MJPEG viewer counters (for on-demand rendering)
        self._viewer_lock = threading.Lock()
        self._active_camera_viewers: int = 0
        self._active_warped_viewers: int = 0

        # Dynamic cube size & claw open/clamp ticks from config/xarm_hardware.yaml
        self.open_claw_tick = int((self.params.min_safe_ticks or {}).get(1, 250))
        self.clamp_claw_tick, self.cube_center_z_mm = self._load_cube_grasp_config(
            os.path.join(repo_root, "config", "xarm_hardware.yaml")
        )

        # Optical Guidance & Extrinsics
        self.aruco_reports: Dict[int, Any] = {}
        self.all_markers_locked = False
        self.camera_height_mm: Optional[float] = None
        self.depression_angle_deg: Optional[float] = None
        self.distance_to_center_mm: Optional[float] = None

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

        self.logger.log("STAGE", f"RPi 5 Standalone Dashboard Manager Initialized (target {self.target_fps:.0f} FPS).")

    def register_viewer(self, stream_kind: str, delta: int) -> None:
        with self._viewer_lock:
            if stream_kind == "camera":
                self._active_camera_viewers = max(0, self._active_camera_viewers + delta)
            elif stream_kind == "warped":
                self._active_warped_viewers = max(0, self._active_warped_viewers + delta)

    def has_active_viewers(self) -> Tuple[bool, bool]:
        with self._viewer_lock:
            return (self._active_camera_viewers > 0, self._active_warped_viewers > 0)

    # -------------------------------------------------------------------------
    # Background Hardware Watchdog Loop
    # -------------------------------------------------------------------------
    def _background_watchdog_loop(self):
        """Continuously checks device nodes, cameras, and permissions every 3 seconds."""
        while self.running:
            try:
                self.available_cameras_cache = get_available_cameras()
                dev_path = f"/dev/video{self.camera_idx}"
                if os.path.exists(dev_path):
                    self.camera_perm_ok = os.access(dev_path, os.R_OK | os.W_OK)
                else:
                    self.camera_perm_ok = False

                devices = find_all_xarm_devices()
                if devices:
                    self.xarm_port = devices[0][0]
                    self.xarm_type = devices[0][1]
                    self.xarm_connected = True
                    self.xarm_perm_ok = os.access(self.xarm_port, os.R_OK | os.W_OK)
                else:
                    self.xarm_port = None
                    self.xarm_type = None
                    self.xarm_connected = False
                    self.xarm_perm_ok = False
            except Exception as e:
                self.logger.log("WARN", f"Watchdog error: {e}")

            time.sleep(3.0)

    # -------------------------------------------------------------------------
    # Background Video & Single-Pass Optical Guidance Loop
    # -------------------------------------------------------------------------
    def _background_video_loop(self):
        """
        Grabs frames on demand, runs a SINGLE ArUco detection pass per frame,
        and pauses completely while frames are locked or no browser is watching.
        """
        while self.running:
            if self.is_locked:
                time.sleep(0.25)
                continue

            if self.cap is None or not self.cap.isOpened():
                self._open_camera()
                time.sleep(0.35)
                continue

            ret, frame = self.cap.read()
            if not ret or frame is None:
                self.camera_connected = False
                time.sleep(0.15)
                continue

            self.camera_connected = True
            with self.frame_lock:
                self.latest_frame = frame

            cam_viewing, warped_viewing = self.has_active_viewers()
            if not cam_viewing and not warped_viewing:
                # No browser stream open: keep latest_frame fresh for Spacebar/Scan, skip heavy HUD/warp
                time.sleep(0.20)
                continue

            try:
                # Single-pass ArUco detection shared across aligner, extrinsics, verify, and warp
                aruco_res = self.pipeline.detect_aruco_markers(frame)
                corners, ids = aruco_res

                if cam_viewing:
                    align_centers = self.aligner.centers_from_aruco(corners, ids)
                    align_metrics = self.aligner.compute_metrics(frame.shape, align_centers)
                    hud_img = self.aligner.render_hud(frame, align_metrics, align_centers)

                    marker_status = self.pipeline.verify_aruco_markers(frame, precomputed_aruco=aruco_res)
                    self.aruco_reports = marker_status.get("reports", {})
                    self.all_markers_locked = bool(align_metrics.get("detected", False)) or marker_status.get("all_detected", False)
                    if align_metrics.get("detected"):
                        self.align_prompts = list(align_metrics.get("prompts", []))
                        if align_metrics.get("is_aligned"):
                            self.alignment_quality_pct = 98
                        elif align_metrics.get("is_close"):
                            self.alignment_quality_pct = 93
                        else:
                            d_err = math.hypot(align_metrics.get("delta_x_mm", 0.0), align_metrics.get("delta_y_mm", 0.0))
                            self.alignment_quality_pct = max(65, min(91, int(round(92 - d_err * 0.4))))

                        extrinsics = self.pipeline.compute_camera_extrinsics(frame, precomputed_aruco=aruco_res)
                        if extrinsics.get("success"):
                            self.camera_height_mm = float(extrinsics.get("height_mm", 0.0))
                            self.depression_angle_deg = float(extrinsics.get("depression_angle_deg", 0.0))
                            self.distance_to_center_mm = float(extrinsics.get("distance_to_arena_center_mm", 0.0))
                    else:
                        missing = align_metrics.get("missing_markers", [0, 1, 2, 3])
                        missing_str = ", ".join(f"M{m}" for m in missing)
                        self.align_prompts = [f"MISSING ARUCO: {missing_str}"] if missing else []
                        self.alignment_quality_pct = len(align_centers) * 18

                    with self.frame_lock:
                        self.latest_hud_frame = hud_img
                        self._hud_seq += 1

                if warped_viewing:
                    _, annotated_warped, _ = self.pipeline.process_frame(
                        frame, draw_grid=True, precomputed_aruco=aruco_res
                    )
                    if annotated_warped is not None:
                        with self.frame_lock:
                            self.latest_warped = annotated_warped
                            self._warped_seq += 1
            except Exception as e:
                self.logger.log("WARN", f"HUD/vision loop error: {e}")

            time.sleep(self.frame_interval_sec)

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
            self.is_locked = False
            self.latest_frame = None
            self.latest_hud_frame = None
            self.latest_warped = None
            self._hud_seq += 1
            self._warped_seq += 1
            self.camera_connected = False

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

    def snap_and_lock(self) -> bool:
        """Captures a frame into the in-RAM consensus buffer (no SD card writes)."""
        with self.frame_lock:
            if self.latest_frame is None:
                self.logger.log("WARN", "No camera frame available to capture.")
                return False
            frame = self.latest_frame.copy()

        aruco_res = self.pipeline.detect_aruco_markers(frame)
        marker_status = self.pipeline.verify_aruco_markers(frame, precomputed_aruco=aruco_res)
        all_ok = bool(marker_status.get("all_detected", False))
        if all_ok:
            self.pipeline.compute_camera_extrinsics(frame, precomputed_aruco=aruco_res)
        _, ann_cap, cubes = self.pipeline.process_frame(frame, draw_grid=True, precomputed_aruco=aruco_res)

        with self.frame_lock:
            if len(self.captured_frames) >= self.target_capture_count:
                self.captured_frames.pop(0)
            self.captured_frames.append({
                "cubes": cubes,
                "all_markers": all_ok,
                "timestamp": time.time(),
            })
            cap_idx = len(self.captured_frames)
            if ann_cap is not None:
                overlay = ann_cap.copy()
                if cap_idx >= self.target_capture_count:
                    self.is_locked = True
                    cv2.rectangle(overlay, (0, 0), (overlay.shape[1], 40), (16, 185, 129), -1)
                    cv2.putText(
                        overlay,
                        f"LOCKED ({cap_idx}/{self.target_capture_count}f) - READY",
                        (20, 26),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2, cv2.LINE_AA
                    )
                self.latest_warped = overlay
                self._warped_seq += 1
            elif cap_idx >= self.target_capture_count:
                self.is_locked = True

        self.logger.log(
            "STAGE",
            f"Captured frame {cap_idx}/{self.target_capture_count} in RAM "
            f"(Markers: {'4/4' if all_ok else 'Partial'}, Raw cubes: {len(cubes)})."
        )
        self.compute_optimal_consensus()
        if self.is_locked:
            self.logger.log("SUCCESS", "All 4 frames captured & locked — live vision paused to save CPU.")
        return True

    def lock_captures(self) -> bool:
        """Locks current captured consensus (e.g. after 1-3 frames) and pauses live camera processing."""
        with self.frame_lock:
            if not self.captured_frames:
                self.logger.log("WARN", "Capture at least 1 frame (Spacebar) before locking.")
                return False
            self.is_locked = True
        self.compute_optimal_consensus()
        self.logger.log("SUCCESS", f"Locked {len(self.captured_frames)} captured frame(s) — ready to sort!")
        return True

    @staticmethod
    def _is_in_pickup_zone(c: DetectedCube) -> bool:
        """Validates cube is inside the physical arena and reachable by xArm 1S."""
        return (
            25.0 <= c.world_x <= 325.0
            and 25.0 <= c.world_y <= 275.0
            and 110.0 <= c.r_mm <= 325.0
        )

    def compute_optimal_consensus(self):
        """Aggregates all captured frames using spatial clustering and median error correction."""
        with self.frame_lock:
            entries = list(self.captured_frames)

        if not entries:
            self.scan_arena_targets()
            return

        valid_entries = [e for e in entries if e["all_markers"]] or entries
        per_frame_cubes = []
        for entry in valid_entries:
            valid_cubes = [
                c for c in entry["cubes"]
                if c.color in ("red", "green") and self._is_in_pickup_zone(c)
            ]
            per_frame_cubes.append(valid_cubes)

        queue = build_multiframe_consensus_queue(per_frame_cubes, self.params)
        self.target_queue = queue

        if queue:
            self.logger.log(
                "SUCCESS",
                f"Consensus computed from {len(valid_entries)}/{len(entries)} frame(s): {len(queue)} cube(s) locked."
            )
            for idx, t in enumerate(queue):
                self.logger.log(
                    "INFO",
                    f"  Target #{idx+1}: {t['color'].upper()} @ "
                    f"(X={t['world_x']:.1f}, Y={t['world_y']:.1f}, Z={t['world_z']:.1f}) -> "
                    f"r={t['reach_r']:.1f}mm ({t['observations']}/{len(valid_entries)} frames, σ={t['std_mm']:.1f}mm)"
                )
        else:
            self.logger.log("WARN", f"No Red/Green cubes detected across {len(entries)} captured frame(s).")

    def unlock_camera(self):
        """Clears captured multi-frame buffer and resumes live camera feed (slots persist until Reset Slots)."""
        with self.frame_lock:
            self.is_locked = False
            self.captured_frames.clear()
            self.target_queue = []
            self.detected_cubes = []
        self.logger.log("INFO", "Captures cleared; resumed live camera feed.")

    def reset_slots(self):
        """Resets occupied red/green container placement slots back to 0/4."""
        self.slot_manager.reset()
        self.logger.log("INFO", "Container placement slots reset to 0/4 for Red and Green.")

    def scan_arena_targets(self):
        """Runs perception on current live frame and builds Nearest-First queue."""
        with self.frame_lock:
            frame = self.latest_frame.copy() if self.latest_frame is not None else None

        if frame is None:
            self.logger.log("WARN", "Cannot scan: No frame available.")
            return

        aruco_res = self.pipeline.detect_aruco_markers(frame)
        self.pipeline.compute_camera_extrinsics(frame, precomputed_aruco=aruco_res)
        _, annotated, cubes = self.pipeline.process_frame(frame, draw_grid=True, precomputed_aruco=aruco_res)
        self.detected_cubes = cubes
        if annotated is not None:
            with self.frame_lock:
                self.latest_warped = annotated
                self._warped_seq += 1

        queue = []
        for c in cubes:
            if c.color not in ("red", "green") or not self._is_in_pickup_zone(c):
                continue
            r, th_arm, z_rel = world_to_arm_polar(c.world_x, c.world_y, c.world_z, arm_id="xarm_1", params=self.params)
            queue.append({
                "color": c.color,
                "world_x": float(c.world_x),
                "world_y": float(c.world_y),
                "world_z": float(c.world_z),
                "z_rel": float(z_rel),
                "reach_r": float(r),
                "theta_arm": float(th_arm),
                "roll_tick": int(c.gripper_roll_tick),
                "aspect_ratio": float(getattr(c, "aspect_ratio", 1.0)),
                "dest_container": "red" if c.color == "red" else "green",
            })

        queue.sort(key=lambda item: item["reach_r"])
        self.target_queue = queue
        self.last_pick_error = None

        self.logger.log("SUCCESS", f"Scanned arena: {len(queue)} valid targets in Golden Zone.")
        for idx, t in enumerate(queue):
            roll_note = " (90° Roll)" if t["roll_tick"] == 130 else ""
            self.logger.log("INFO", f"  Target #{idx+1}: {t['color'].upper()} @ (X={t['world_x']:.1f}, Y={t['world_y']:.1f}) -> r={t['reach_r']:.1f}mm{roll_note}")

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

    def execute_pick_target(self, target: Dict[str, Any]):
        """Executes the 7-phase top-down plunge trajectory with non-overlapping placement slots."""
        self.active_target = target
        self.is_executing = True
        self.last_pick_error = None

        color = target["color"]
        r = target["reach_r"]
        pick_r = r + 1.5  # +1.5mm radial backlash/flex trim to prevent 1-2mm pick shortfall
        theta = target["theta_arm"]
        aspect_ratio = float(target.get("aspect_ratio", 1.0))
        # Align claw jaws to cube face up to r < 270mm (or elongated blocks) to avoid diagonal corner pinches
        roll_tick = int(target["roll_tick"]) if (r < 270.0 or aspect_ratio >= 1.25) else 500
        dest = target["dest_container"]

        self.logger.log("STAGE", f"Executing Sort for {color.upper()} Block at r={r:.1f}mm (pick_r={pick_r:.1f}mm), th={theta:+.1f}°")

        def dispatch(ticks: Dict[int, int], move_time_ms: int = 600):
            if not self.is_executing:
                return
            self.current_joint_ticks = dict(ticks)
            if not self.dry_run and self.driver and self.driver.is_connected:
                self.driver.set_servo_positions(ticks, duration_ms=move_time_ms)
            time.sleep((move_time_ms / 1000.0) + 0.08)

        try:
            # Phase 1: Overhead Hover Standoff
            self.trajectory_step = "hover"
            standoff_ik = solve_ik(r=pick_r, theta=theta, z=80.0, roll_tick=roll_tick, params=self.params, compensate_sag=True)
            if not standoff_ik.success:
                self.last_pick_error = f"Standoff IK failed: {standoff_ik.message}"
                self.logger.log("ERROR", f"  {self.last_pick_error}")
                self.trajectory_step = "idle"
                return
            ticks = dict(standoff_ik.ticks)
            ticks[1] = self.open_claw_tick
            self.logger.log("INFO", f"  Phase 1: Overhead Standoff (Z=80mm) -> Ticks {ticks}")
            dispatch(ticks, 750)

            # Phase 2: Pure Vertical Plunge
            base_pick_z = float(target.get("z_rel", float(target.get("world_z", self.cube_center_z_mm)) - 5.0))
            pick_z = max(14.0, base_pick_z - 1.5)
            self.trajectory_step = "plunge"
            pick_ik = solve_ik(r=pick_r, theta=theta, z=pick_z, roll_tick=roll_tick, params=self.params, compensate_sag=True)
            if not pick_ik.success:
                self.last_pick_error = f"Pick IK failed: {pick_ik.message}"
                self.logger.log("ERROR", f"  {self.last_pick_error}")
                self.trajectory_step = "idle"
                return
            ticks = dict(pick_ik.ticks)
            ticks[1] = self.open_claw_tick
            self.logger.log("INFO", f"  Phase 2: Vertical Plunge (Z_rel={pick_z:.1f}mm, Roll={roll_tick}) -> Ticks {ticks}")
            dispatch(ticks, 700)

            if not self.dry_run and self.driver and self.driver.is_connected:
                time.sleep(0.10)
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
                        time.sleep(0.10)

            # Phase 3: Firm Clamping
            self.trajectory_step = "clamp"
            clamp_ticks = dict(self.current_joint_ticks)
            clamp_ticks[1] = self.clamp_claw_tick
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
                reopen_ticks = dict(self.current_joint_ticks)
                reopen_ticks[1] = self.open_claw_tick
                dispatch(reopen_ticks, 300)
                home_ticks = {1: self.open_claw_tick, 2: 500, 3: 500, 4: 500, 5: 500, 6: 500}
                dispatch(home_ticks, 700)
                self.trajectory_step = "idle"

            if not self.dry_run and self.driver and self.driver.is_connected:
                time.sleep(0.10)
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
                        dispatch(rticks, 500)
                        rclamp = dict(rticks)
                        rclamp[1] = self.clamp_claw_tick
                        dispatch(rclamp, 600)
                        time.sleep(0.10)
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
                self.logger.log("INFO", "  Phase 4: Vertical Lift to Z=90mm")
                dispatch(ticks, 600)

            if not self.dry_run and self.driver and self.driver.is_connected:
                time.sleep(0.08)
                m1_lift = _read_m1_position("Post-lift grip verify")
                if m1_lift is not None and m1_lift >= empty_threshold:
                    _abort_empty_pick(f"Could not pick {color.upper()} block (slipped during lift, M1={m1_lift} empty).")
                    return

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
                f"  Phase 5: Rear Transit -> {dest.upper()} Slot #{slot_idx + 1} "
                f"(X={slot_world['x']:.1f}, Y={slot_world['y']:.1f}, M6={drop_ticks[6]})"
            )
            dispatch(transit_ticks, 700)

            # Phase 6: Container Descent & Release
            self.trajectory_step = "drop"
            target_drop = dict(drop_ticks)
            target_drop[1] = self.clamp_claw_tick
            dispatch(target_drop, 650)

            target_drop[1] = self.open_claw_tick
            self.logger.log(
                "SUCCESS",
                f"  Phase 6: Released into {dest.upper()} Slot #{slot_idx + 1} "
                f"({self.slot_manager.get_occupied_count(color)}/{self.slot_manager.capacity_per_color})."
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

        except Exception as e:
            self.logger.log("ERROR", f"Execution error: {e}")
        finally:
            self.is_executing = False
            self.active_target = None

    def sort_next(self):
        """Sorts the next target in queue in a background thread."""
        if not self.target_queue:
            self.logger.log("WARN", "Queue is empty. Scan arena first.")
            return
        if self.is_executing:
            self.logger.log("WARN", "Arm is currently busy executing a pick.")
            return

        with self.frame_lock:
            if self.captured_frames and not self.is_locked:
                self.is_locked = True
        self.connect_driver()
        target = self.target_queue.pop(0)
        threading.Thread(target=self.execute_pick_target, args=(target,), daemon=True).start()

    def sort_all(self):
        """Sequentially sorts all items in queue."""
        if not self.target_queue:
            self.logger.log("WARN", "Queue is empty. Scan arena first.")
            return
        if self.is_executing:
            self.logger.log("WARN", "Arm is currently busy.")
            return

        with self.frame_lock:
            if self.captured_frames and not self.is_locked:
                self.is_locked = True

        def run_all():
            self.connect_driver()
            while self.target_queue and self.running:
                target = self.target_queue.pop(0)
                self.execute_pick_target(target)
                time.sleep(0.4)
            self.logger.log("SUCCESS", "All scheduled targets completed!")

        threading.Thread(target=run_all, daemon=True).start()

    def emergency_stop(self):
        """Immediately halts all motion and cuts servo torque."""
        self.logger.log("ERROR", "EMERGENCY STOP TRIGGERED!")
        self.is_executing = False
        self.active_target = None
        self.trajectory_step = "ESTOP"
        if not self.dry_run and self.driver and self.driver.is_connected:
            try:
                self.driver.emergency_stop()
            except Exception:
                pass

    def home_pose(self):
        """Sends arm to neutral tucked home position."""
        self.connect_driver()
        if self.driver is not None:
            self.driver.is_estopped = False
        home_ticks = {1: self.open_claw_tick, 2: 500, 3: 500, 4: 500, 5: 500, 6: 500}
        self.current_joint_ticks = dict(home_ticks)
        if not self.dry_run and self.driver and self.driver.is_connected:
            self.driver.set_servo_positions(home_ticks, duration_ms=750)
        self.logger.log("INFO", "Moved arm to Home Pose.")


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

            status_payload = {
                "camera_connected": MANAGER.camera_connected if MANAGER else False,
                "camera_idx": MANAGER.camera_idx if MANAGER else 0,
                "camera_perm_ok": MANAGER.camera_perm_ok if MANAGER else True,
                "active_camera": active_cam,
                "available_cameras": cams,
                "xarm_connected": MANAGER.xarm_connected if MANAGER else False,
                "xarm_port": MANAGER.xarm_port if MANAGER else None,
                "xarm_type": getattr(MANAGER, "xarm_type", None) if MANAGER else None,
                "xarm_perm_ok": MANAGER.xarm_perm_ok if MANAGER else False,
                "dry_run": MANAGER.dry_run if MANAGER else False,
                "is_locked": MANAGER.is_locked if MANAGER else False,
                "captured_count": len(MANAGER.captured_frames) if MANAGER else 0,
                "target_capture_count": MANAGER.target_capture_count if MANAGER else 4,
                "alignment_quality_pct": MANAGER.alignment_quality_pct if MANAGER else 0,
                "align_prompts": MANAGER.align_prompts if MANAGER else [],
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

        elif path in ("/stream/camera", "/stream/warped"):
            self.handle_mjpeg_stream(path)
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

                res = {"success": True, "message": f"Action {action} processed"}
                if action in ("snap_and_lock", "capture_frame"):
                    MANAGER.snap_and_lock()
                elif action == "lock_captures":
                    MANAGER.lock_captures()
                elif action in ("unlock_camera", "clear_captures"):
                    MANAGER.unlock_camera()
                elif action == "reset_slots":
                    MANAGER.reset_slots()
                elif action in ("switch_camera", "set_camera"):
                    new_idx = int(data.get("camera_idx", data.get("index", 0)))
                    MANAGER.switch_camera(new_idx)
                    res = {"success": True, "message": f"Switched to camera index {new_idx}"}
                elif action == "scan_arena":
                    MANAGER.scan_arena_targets()
                elif action == "sort_next":
                    MANAGER.sort_next()
                elif action == "sort_all":
                    MANAGER.sort_all()
                elif action == "estop":
                    MANAGER.emergency_stop()
                elif action == "home":
                    MANAGER.home_pose()
                elif action == "check_hardware":
                    MANAGER._open_camera()
                    MANAGER.connect_driver()
                else:
                    res = {"success": False, "message": f"Unknown action: {action}"}

                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(json.dumps(res).encode("utf-8"))
            except Exception as e:
                self.send_error(500, f"Error processing action: {e}")

    def handle_mjpeg_stream(self, path: str):
        """Generates on-demand multipart JPEG stream with per-frame JPEG caching."""
        stream_kind = "warped" if path == "/stream/warped" else "camera"
        if MANAGER:
            MANAGER.register_viewer(stream_kind, +1)

        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache, private")
        self.end_headers()

        placeholder_jpg: Optional[bytes] = None
        sleep_sec = MANAGER.frame_interval_sec if MANAGER else 0.1

        try:
            while MANAGER is None or MANAGER.running:
                jpeg_bytes: Optional[bytes] = None
                if MANAGER:
                    with MANAGER.frame_lock:
                        if stream_kind == "camera":
                            if MANAGER.is_locked and MANAGER.latest_warped is not None:
                                if MANAGER._cached_warped_seq == MANAGER._warped_seq and MANAGER._cached_warped_jpg is not None:
                                    jpeg_bytes = MANAGER._cached_warped_jpg
                                else:
                                    ret, buf = cv2.imencode(".jpg", MANAGER.latest_warped, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
                                    if ret:
                                        jpeg_bytes = buf.tobytes()
                                        MANAGER._cached_warped_jpg = jpeg_bytes
                                        MANAGER._cached_warped_seq = MANAGER._warped_seq
                            else:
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
                        else:
                            if MANAGER.latest_warped is not None:
                                if MANAGER._cached_warped_seq == MANAGER._warped_seq and MANAGER._cached_warped_jpg is not None:
                                    jpeg_bytes = MANAGER._cached_warped_jpg
                                else:
                                    ret, buf = cv2.imencode(".jpg", MANAGER.latest_warped, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
                                    if ret:
                                        jpeg_bytes = buf.tobytes()
                                        MANAGER._cached_warped_jpg = jpeg_bytes
                                        MANAGER._cached_warped_seq = MANAGER._warped_seq

                if jpeg_bytes is None:
                    if placeholder_jpg is None:
                        placeholder = np.full((300, 400, 3), 20, dtype=np.uint8)
                        cv2.putText(placeholder, "AWAITING FRAME...", (50, 150),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (120, 120, 120), 2)
                        ok, buf = cv2.imencode(".jpg", placeholder, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
                        placeholder_jpg = buf.tobytes() if ok else b""
                    jpeg_bytes = placeholder_jpg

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
                MANAGER.register_viewer(stream_kind, -1)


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
    parser = argparse.ArgumentParser(description="xArm 1S Autonomous System Web Dashboard (RPi 5)")
    parser.add_argument("--port", type=int, default=8080, help="Web server port (default: 8080)")
    parser.add_argument("--camera", type=int, default=0, help="Camera index (default: 0)")
    parser.add_argument("--serial_port", type=str, default="auto", help="Serial/HID port (default: auto)")
    parser.add_argument("--fps", type=float, default=10.0, help="Vision & MJPEG target FPS (default: 10)")
    parser.add_argument("--dry-run", action="store_true", help="Run in simulation mode without moving physical servos")
    args = parser.parse_args()

    MANAGER = AutonomousSystemManager(
        camera_idx=args.camera,
        port=args.serial_port,
        dry_run=args.dry_run,
        fps=args.fps,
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
    print("  xArm 1S Autonomous Dashboard (Raspberry Pi 5 Standalone)")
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
