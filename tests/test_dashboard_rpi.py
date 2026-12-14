#!/usr/bin/env python3
"""Tests for RPi 5 standalone dashboard manager, slot persistence, and HTTP endpoints."""

import json
import os
import sys
import threading
import urllib.request
from http.server import ThreadingHTTPServer

test_dir = os.path.dirname(os.path.abspath(__file__))
repo_root = os.path.abspath(os.path.join(test_dir, ".."))
if repo_root not in sys.path:
    sys.path.insert(0, repo_root)

import numpy as np

from tools import autonomous_dashboard as dash
from vision.align_camera import CameraAligner
from vision.arena_vision_pipeline import ArenaVisionPipeline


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

    # Execute two dry-run picks -> occupies Red 2/4
    mgr.execute_pick_target(target_red)
    mgr.execute_pick_target(target_red)
    assert mgr.slot_manager.get_occupied_count("red") == 2

    # Unlocking camera (Reset Captures) must NOT clear occupied container slots
    mgr.unlock_camera()
    assert mgr.slot_manager.get_occupied_count("red") == 2

    # Unreachable target must abort BEFORE allocating a slot
    bad_target = dict(target_red, reach_r=999.0)
    mgr.execute_pick_target(bad_target)
    assert mgr.slot_manager.get_occupied_count("red") == 2

    # Explicit reset_slots resets back to 0/4
    mgr.reset_slots()
    assert mgr.slot_manager.get_occupied_count("red") == 0


def test_dashboard_http_endpoints():
    dash.MANAGER = dash.AutonomousSystemManager(dry_run=True, fps=10.0, start_threads=False)
    dash.MANAGER.slot_manager.allocate_slot("green")

    server = ThreadingHTTPServer(("127.0.0.1", 0), dash.DashboardHTTPHandler)
    port = server.server_address[1]
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()

    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    try:
        # 1. GET /
        with opener.open(f"http://127.0.0.1:{port}/") as resp:
            assert resp.status == 200
            html = resp.read().decode("utf-8")
            assert "Raspberry Pi 5" in html
            assert "Reset Slots" in html

        # 2. GET /api/status
        with opener.open(f"http://127.0.0.1:{port}/api/status") as resp:
            assert resp.status == 200
            status = json.loads(resp.read().decode("utf-8"))
            assert status["slot_status"]["green"]["occupied"] == 1
            assert status["dry_run"] is True

        # 3. POST /api/action reset_slots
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
