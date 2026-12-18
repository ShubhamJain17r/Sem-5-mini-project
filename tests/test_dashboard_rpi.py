#!/usr/bin/env python3
"""Tests for RPi 5 auto-watch dashboard, camera alignment interlock, 5s debounce, E-Stop, and HTTP endpoints."""

from http.server import ThreadingHTTPServer
import json
import os
import sys
import threading
import time
import urllib.error
import urllib.request

test_dir = os.path.dirname(os.path.abspath(__file__))
repo_root = os.path.abspath(os.path.join(test_dir, ".."))
if repo_root not in sys.path:
    sys.path.insert(0, repo_root)

import cv2
import numpy as np

from tools import autonomous_dashboard as dash
from vision.align_camera import CameraAligner
from vision.arena_vision_pipeline import ArenaVisionPipeline


def _make_synthetic_arena_frame(cubes: list, shift_px: tuple = (0, 0)) -> np.ndarray:
    """Create a 640x480 overhead arena frame with 4 ArUco markers and optional colored cubes (world coords)."""
    frame = np.full((480, 640, 3), 235, dtype=np.uint8)
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    sx, sy = shift_px

    def world_to_img(xw, yw):
        u = 120.0 + ((xw - 25.0) / 300.0) * 400.0 + sx
        v = 80.0 + ((275.0 - yw) / 250.0) * 320.0 + sy
        return u, v

    marker_centers = {0: (25.0, 275.0), 1: (325.0, 275.0), 2: (25.0, 25.0), 3: (325.0, 25.0)}
    for mid, (mx, my) in marker_centers.items():
        mu, mv = world_to_img(mx, my)
        m_img = cv2.cvtColor(cv2.aruco.generateImageMarker(aruco_dict, mid, 60), cv2.COLOR_GRAY2BGR)
        x0, y0 = int(round(mu - 30)), int(round(mv - 30))
        frame[y0:y0 + 60, x0:x0 + 60] = m_img

    for color, wx, wy in cubes:
        cu, cv_y = world_to_img(wx, wy)
        bgr = (0, 0, 220) if color == "red" else (0, 180, 0)
        cv2.rectangle(frame, (int(cu - 24), int(cv_y - 24)), (int(cu + 24), int(cv_y + 24)), bgr, -1)

    return frame


def test_dashboard_slot_persistence_and_reset():
    mgr = dash.AutonomousSystemManager(dry_run=True, fps=10.0, start_threads=False)
    assert mgr.slot_manager.get_status() == {
        "red": {"occupied": 0, "capacity": 4},
        "green": {"occupied": 0, "capacity": 4},
    }

    target_red = {
        "color": "red",
        "world_x": 150.0,
        "world_y": 200.0,
        "world_z": 22.5,
        "z_rel": 17.5,
        "reach_r": 176.8,
        "theta_arm": -8.1,
        "roll_tick": 500,
        "aspect_ratio": 1.0,
        "dest_container": "red",
    }

    # Execute two dry-run picks -> occupies Red 2/4 and keeps Motor 2 locked at 500
    mgr.execute_pick_target(target_red)
    assert mgr.current_joint_ticks[2] == 500
    mgr.execute_pick_target(target_red)
    assert mgr.slot_manager.get_occupied_count("red") == 2

    # Unreachable target must abort BEFORE allocating a slot
    bad_target = dict(target_red, reach_r=999.0)
    mgr.execute_pick_target(bad_target)
    assert mgr.slot_manager.get_occupied_count("red") == 2

    # Explicit reset_slots resets back to 0/4
    mgr.reset_slots()
    assert mgr.slot_manager.get_occupied_count("red") == 0


def test_continuous_5s_debounce_and_reset():
    mgr = dash.AutonomousSystemManager(dry_run=True, debounce_sec=5.0, start_threads=False)
    mgr.camera_connected = True
    mgr.pipeline.has_calibration = False  # Pure planar synthetic test without distortion

    launched_batches = []
    mgr.start_auto_batch = lambda targets: launched_batches.append(list(targets)) or True

    empty_frame = _make_synthetic_arena_frame([])
    one_cube_frame = _make_synthetic_arena_frame([("red", 150.0, 200.0)])
    two_cube_frame = _make_synthetic_arena_frame([("red", 150.0, 200.0), ("green", 220.0, 180.0)])

    # 0. Stabilize camera on 3 steady aligned frames, and verify gate blocks 5s cycle until confirmed
    for t_s in (97.0, 98.0, 99.0):
        mgr.process_auto_watch_frame(empty_frame, now=t_s)
    assert mgr.auto_state == "ALIGN_CAMERA"
    assert mgr.camera_aligned_live is True
    assert mgr.camera_stable_live is True
    assert mgr.camera_confirmed is False

    mgr.process_auto_watch_frame(one_cube_frame, now=99.5)
    assert mgr.auto_state == "ALIGN_CAMERA"
    assert mgr.countdown_deadline is None
    assert len(launched_batches) == 0

    ok, _ = mgr.confirm_camera_alignment()
    assert ok is True
    assert mgr.camera_confirmed is True

    # 1. Empty arena -> IDLE
    mgr.process_auto_watch_frame(empty_frame, now=100.0)
    assert mgr.auto_state == "IDLE"
    assert mgr.target_queue == []

    # 2. First cube detected -> COUNTDOWN starts for 5.0s
    mgr.process_auto_watch_frame(one_cube_frame, now=101.0)
    assert mgr.auto_state == "COUNTDOWN"
    assert len(mgr.target_queue) == 1
    assert mgr.countdown_deadline == 106.0

    # 3. Quiet frame at +2.5s -> deadline does NOT reset
    mgr.process_auto_watch_frame(one_cube_frame, now=103.5)
    assert mgr.countdown_deadline == 106.0
    assert len(launched_batches) == 0

    # 4. Second cube added at t=104.0 -> resets 5.0s timer to 109.0!
    mgr.process_auto_watch_frame(two_cube_frame, now=104.0)
    assert len(mgr.target_queue) == 2
    assert mgr.countdown_deadline == 109.0

    # 5. Quiet frames at 106.5 and 108.0 -> must NOT launch early
    mgr.process_auto_watch_frame(two_cube_frame, now=106.5)
    mgr.process_auto_watch_frame(two_cube_frame, now=108.0)
    assert len(launched_batches) == 0

    # 6. After 5s of stillness (t=109.1) -> launches batch with zero wrist roll
    mgr.process_auto_watch_frame(two_cube_frame, now=109.1)
    assert len(launched_batches) == 1
    assert len(launched_batches[0]) == 2
    assert all(item["roll_tick"] == 500 for item in launched_batches[0])


def test_camera_alignment_gate_guidance_and_mid_pick_halt():
    mgr = dash.AutonomousSystemManager(dry_run=True, start_threads=False)
    mgr.camera_connected = True
    mgr.pipeline.has_calibration = False

    # 1. Unaligned / missing markers -> halts cycle & provides actionable guidance
    blank = np.zeros((480, 640, 3), dtype=np.uint8)
    mgr.process_auto_watch_frame(blank, now=10.0)
    assert mgr.auto_state == "ALIGN_CAMERA"
    assert mgr.camera_aligned_live is False
    assert any("missing" in g.lower() for g in mgr.alignment_guidance)
    ok, _ = mgr.confirm_camera_alignment()
    assert ok is False

    # 2. Align & stabilize on 3 steady frames -> confirm succeeds
    aligned_frame = _make_synthetic_arena_frame([])
    for t_s in (20.0, 21.0, 22.0):
        mgr.process_auto_watch_frame(aligned_frame, now=t_s)
    ok, _ = mgr.confirm_camera_alignment()
    assert ok is True
    assert mgr.camera_confirmed is True

    # 3. Simulate camera stand bumped (+30px shift) mid-pick -> xArm halts immediately!
    target_red = {
        "color": "red",
        "world_x": 150.0,
        "world_y": 200.0,
        "world_z": 22.5,
        "z_rel": 17.5,
        "reach_r": 176.8,
        "theta_arm": -25.0,
        "roll_tick": 500,
        "aspect_ratio": 1.0,
        "dest_container": "red",
    }
    t = threading.Thread(target=mgr.execute_pick_target, args=(target_red,), daemon=True)
    t.start()
    time.sleep(0.15)
    bumped_frame = _make_synthetic_arena_frame([], shift_px=(30, 0))
    mgr.process_auto_watch_frame(bumped_frame, now=300.0)
    t.join(timeout=0.6)

    assert not t.is_alive(), "xArm trajectory did not halt immediately on camera misalignment"
    assert mgr.camera_confirmed is False
    assert mgr.auto_state == "ALIGN_CAMERA"
    assert mgr.slot_manager.get_occupied_count("red") == 0


def test_immediate_estop_aborts_mid_pick():
    mgr = dash.AutonomousSystemManager(dry_run=True, start_threads=False)
    target_red = {
        "color": "red",
        "world_x": 150.0,
        "world_y": 200.0,
        "world_z": 22.5,
        "z_rel": 17.5,
        "reach_r": 176.8,
        "theta_arm": -25.0,  # Triggers Phase 1a rotate + Phase 1b hover
        "roll_tick": 500,
        "aspect_ratio": 1.0,
        "dest_container": "red",
    }

    t = threading.Thread(target=mgr.execute_pick_target, args=(target_red,), daemon=True)
    t.start()
    time.sleep(0.15)
    mgr.emergency_stop()
    t.join(timeout=0.6)

    assert not t.is_alive(), "execute_pick_target did not abort promptly on E-Stop"
    assert mgr.is_estopped is True
    assert mgr.auto_sort_enabled is False
    assert mgr.auto_state == "ESTOP"
    assert mgr.slot_manager.get_occupied_count("red") == 0
    assert not any("Phase 6" in entry["msg"] for entry in mgr.logger.get_logs())


def test_hardware_disconnection_gating():
    mgr = dash.AutonomousSystemManager(dry_run=False, start_threads=False)
    mgr.xarm_connected = False
    mgr.xarm_perm_ok = False
    mgr.driver = None
    mgr.camera_connected = True
    mgr.pipeline.has_calibration = False

    assert mgr.can_move_arm is False
    ok, msg = mgr.home_pose()
    assert ok is False
    assert "disconnected" in msg.lower()
    assert not any("Moved arm to Home Pose." in e["msg"] for e in mgr.logger.get_logs())

    empty_frame = _make_synthetic_arena_frame([])
    for t_s in (195.0, 196.0, 197.0):
        mgr.process_auto_watch_frame(empty_frame, now=t_s)
    ok_cam, _ = mgr.confirm_camera_alignment()
    assert ok_cam is True

    frame = _make_synthetic_arena_frame([("red", 150.0, 200.0)])
    mgr.process_auto_watch_frame(frame, now=200.0)
    assert mgr.auto_state == "WAITING_FOR_XARM"
    assert mgr.countdown_deadline is None


def test_dashboard_http_endpoints():
    dash.MANAGER = dash.AutonomousSystemManager(dry_run=True, fps=10.0, start_threads=False)
    dash.MANAGER.slot_manager.allocate_slot("green")

    server = ThreadingHTTPServer(("127.0.0.1", 0), dash.DashboardHTTPHandler)
    port = server.server_address[1]
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()

    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    try:
        # 1. GET / -> Camera Align HUD + confirm button, no Rectified Grid or Capture Frame / Sort Now
        with opener.open(f"http://127.0.0.1:{port}/") as resp:
            assert resp.status == 200
            html = resp.read().decode("utf-8")
            assert "Camera Align HUD" in html
            assert "btn-confirm-camera" in html
            assert "Pause Auto-Sort" in html
            assert "Reset Slots" in html
            assert "Rectified Grid" not in html
            assert "Capture Frame" not in html
            assert "Sort Now" not in html

        # 2. GET /stream/warped -> 404 (removed)
        try:
            opener.open(f"http://127.0.0.1:{port}/stream/warped")
            assert False, "Expected 404 for removed /stream/warped"
        except urllib.error.HTTPError as e:
            assert e.code == 404

        # 3. GET /api/status
        with opener.open(f"http://127.0.0.1:{port}/api/status") as resp:
            assert resp.status == 200
            status = json.loads(resp.read().decode("utf-8"))
            assert status["slot_status"]["green"]["occupied"] == 1
            assert status["dry_run"] is True
            assert status["auto_sort_enabled"] is True
            assert status["camera_confirmed"] is False
            assert isinstance(status["alignment_guidance"], list)
            assert len(status["logs"]) >= 1
            assert "id" in status["logs"][0]

        # 4. POST /api/action clear_logs empties server logs
        req_clear = urllib.request.Request(
            f"http://127.0.0.1:{port}/api/action",
            data=json.dumps({"action": "clear_logs"}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with opener.open(req_clear) as resp:
            assert resp.status == 200
            res = json.loads(resp.read().decode("utf-8"))
            assert res["success"] is True
            assert res["message"] == ""

        with opener.open(f"http://127.0.0.1:{port}/api/status") as resp:
            status_after_clear = json.loads(resp.read().decode("utf-8"))
            assert status_after_clear["logs"] == []

        # 5. POST /api/action reset_slots
        req = urllib.request.Request(
            f"http://127.0.0.1:{port}/api/action",
            data=json.dumps({"action": "reset_slots"}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with opener.open(req) as resp:
            assert resp.status == 200
            res = json.loads(resp.read().decode("utf-8"))
            assert res["success"] is True

        assert dash.MANAGER.slot_manager.get_occupied_count("green") == 0
    finally:
        server.shutdown()
        server.server_close()
        dash.MANAGER.running = False
        dash.MANAGER = None


def test_single_pass_aruco_helpers():
    pipeline = ArenaVisionPipeline(config_dir=os.path.join(repo_root, "config"))
    aligner = CameraAligner(config_dir=os.path.join(repo_root, "config"))
    blank = np.zeros((480, 640, 3), dtype=np.uint8)
    aruco_res = pipeline.detect_aruco_markers(blank)
    status = pipeline.verify_aruco_markers(blank, precomputed_aruco=aruco_res)
    assert status["all_detected"] is False
    centers = aligner.centers_from_aruco(*aruco_res)
    assert centers == {}
