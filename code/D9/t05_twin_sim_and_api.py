"""Unit tests for D9 offline SimWorld simulation (Task 3) and Runner/API (Task 4)."""

import sys
import tempfile
import unittest
from pathlib import Path


CODE_ROOT = Path(__file__).resolve().parent.parent  # code/
D6_DIR = str((CODE_ROOT / "D6").resolve())
if D6_DIR not in sys.path:
    sys.path.insert(0, D6_DIR)


def _load_limits():
    import robot_io

    return robot_io.load_limits(CODE_ROOT / "D6" / "robot.json")


class TestSimWorld(unittest.TestCase):
    def test_initial_scene_and_reset(self) -> None:
        from twin_sim import SimWorld

        limits = _load_limits()
        sim = SimWorld(CODE_ROOT, limits)
        snap = sim.snapshot()

        self.assertEqual(
            set(snap.keys()),
            {
                "current_joints",
                "current_pose",
                "gripper_open",
                "held_object_id",
                "objects",
                "auto_obstacles",
                "table_z_mm",
                "camera",
            },
        )
        self.assertTrue(snap["gripper_open"])
        self.assertIsNone(snap["held_object_id"])
        self.assertEqual(snap["table_z_mm"], 0.0)
        self.assertEqual(len(snap["current_joints"]), 6)
        self.assertEqual(len(snap["current_pose"]), 6)

        # Verify camera schema
        cam = snap["camera"]
        self.assertEqual(set(cam.keys()), {"position", "look", "up", "fov_deg", "aspect", "on_wrist"})
        self.assertEqual(len(cam["position"]), 3)
        self.assertEqual(len(cam["look"]), 3)
        self.assertEqual(len(cam["up"]), 3)
        self.assertIsInstance(cam["on_wrist"], bool)

        # Verify 3 pickable objects inside workspace_mm
        objects = snap["objects"]
        self.assertEqual(len(objects), 3)
        obj_keys = {
            "id", "no", "class", "score", "x_mm", "y_mm", "z_top_mm",
            "height_mm", "long_mm", "short_mm", "size_mm", "yaw_deg", "round", "target",
        }
        (x_lo, x_hi), (y_lo, y_hi), _ = limits.workspace_mm
        for obj in objects:
            self.assertEqual(set(obj.keys()), obj_keys)
            self.assertGreaterEqual(obj["x_mm"], x_lo)
            self.assertLessEqual(obj["x_mm"], x_hi)
            self.assertGreaterEqual(obj["y_mm"], y_lo)
            self.assertLessEqual(obj["y_mm"], y_hi)

        by_id = {o["id"]: o for o in objects}
        self.assertEqual(set(by_id.keys()), {"sim_cyl_1", "sim_dice_1", "sim_cyl_2"})
        self.assertEqual((by_id["sim_cyl_1"]["x_mm"], by_id["sim_cyl_1"]["y_mm"]), (110.0, -210.0))
        self.assertEqual((by_id["sim_dice_1"]["x_mm"], by_id["sim_dice_1"]["y_mm"]), (120.0, -350.0))
        self.assertEqual((by_id["sim_cyl_2"]["x_mm"], by_id["sim_cyl_2"]["y_mm"]), (190.0, -400.0))

        # Verify 1 auto obstacle inside workspace_mm
        auto_obs = snap["auto_obstacles"]
        self.assertEqual(len(auto_obs), 1)
        obs = auto_obs[0]
        self.assertEqual(obs["id"], "obs_auto_1")
        self.assertEqual(obs["source"], "auto")
        self.assertEqual(obs["kind"], "box")
        self.assertEqual((obs["x_mm"], obs["y_mm"]), (225.0, -280.0))
        self.assertEqual((obs["width_x_mm"], obs["width_y_mm"], obs["height_mm"]), (80.0, 70.0, 110.0))
        self.assertTrue(obs["enabled"])
        self.assertGreaterEqual(obs["x_mm"], x_lo)
        self.assertLessEqual(obs["x_mm"], x_hi)
        self.assertGreaterEqual(obs["y_mm"], y_lo)
        self.assertLessEqual(obs["y_mm"], y_hi)

        # Mutate state and verify .reset() restores everything
        sim.apply_waypoint(
            {
                "name": "집기(닫기)",
                "x_mm": 110.0,
                "y_mm": -210.0,
                "z_mm": 23.0,
                "rx_deg": 180.0,
                "ry_deg": 0.0,
                "rz_deg": -76.46,
                "speed_mm_s": 20.0,
                "gripper_action": "close",
                "step_index": 0,
                "object_id": "sim_cyl_1",
                "is_detour": False,
            },
            [0.0, -80.0, 80.0, -90.0, -90.0, 0.0],
            all_obstacles=auto_obs,
        )
        mutated = sim.snapshot()
        self.assertFalse(mutated["gripper_open"])
        self.assertEqual(mutated["held_object_id"], "sim_cyl_1")

        restored = sim.reset()
        self.assertTrue(restored["gripper_open"])
        self.assertIsNone(restored["held_object_id"])
        self.assertEqual(restored["current_joints"], snap["current_joints"])
        self.assertEqual(restored["objects"], snap["objects"])

        # Verify overhead camera fallback when D6/T_base_cam.json is absent
        with tempfile.TemporaryDirectory() as tmp:
            sim_fallback = SimWorld(Path(tmp), limits)
            cam_fb = sim_fallback.snapshot()["camera"]
            self.assertFalse(cam_fb["on_wrist"])
            self.assertAlmostEqual(cam_fb["position"][0], 225.0, places=1)
            self.assertAlmostEqual(cam_fb["position"][1], -290.0, places=1)
            self.assertAlmostEqual(cam_fb["position"][2], 620.0, places=1)

    def test_pick_and_stack_on_obstacle_top(self) -> None:
        from twin_sim import SimWorld

        limits = _load_limits()
        sim = SimWorld(CODE_ROOT, limits)
        auto_obs = sim.snapshot()["auto_obstacles"]

        # Pick sim_cyl_1
        sim.apply_waypoint(
            {
                "name": "집기(닫기)",
                "x_mm": 110.0,
                "y_mm": -210.0,
                "z_mm": 23.0,
                "rx_deg": 180.0,
                "ry_deg": 0.0,
                "rz_deg": -76.46,
                "speed_mm_s": 20.0,
                "gripper_action": "close",
                "step_index": 0,
                "object_id": "sim_cyl_1",
                "is_detour": False,
            },
            list(limits.home_joints_deg or [0.0] * 6),
            all_obstacles=auto_obs,
        )
        after_pick = sim.snapshot()
        self.assertFalse(after_pick["gripper_open"])
        self.assertEqual(after_pick["held_object_id"], "sim_cyl_1")

        # Carry over obs_auto_1 (height 110 mm) and drop
        sim.apply_waypoint(
            {
                "name": "놓기(열기)",
                "x_mm": 225.0,
                "y_mm": -280.0,
                "z_mm": 133.0,
                "rx_deg": 180.0,
                "ry_deg": 0.0,
                "rz_deg": -76.46,
                "speed_mm_s": 20.0,
                "gripper_action": "open",
                "step_index": 0,
                "object_id": "sim_cyl_1",
                "is_detour": False,
            },
            list(limits.home_joints_deg or [0.0] * 6),
            all_obstacles=auto_obs,
        )
        after_drop = sim.snapshot()
        self.assertTrue(after_drop["gripper_open"])
        self.assertIsNone(after_drop["held_object_id"])
        cyl = next(o for o in after_drop["objects"] if o["id"] == "sim_cyl_1")
        self.assertAlmostEqual(cyl["x_mm"], 225.0, places=2)
        self.assertAlmostEqual(cyl["y_mm"], -280.0, places=2)
        self.assertAlmostEqual(cyl["z_top_mm"], 150.0, places=2)

    def test_respawn_for_fixed_loop(self) -> None:
        from twin_sim import SimWorld

        limits = _load_limits()
        sim = SimWorld(CODE_ROOT, limits)
        auto_obs = sim.snapshot()["auto_obstacles"]

        # Move sim_cyl_1 from (110, -210) to table spot (330, -210)
        sim.apply_waypoint(
            {
                "name": "집기(닫기)",
                "x_mm": 110.0,
                "y_mm": -210.0,
                "z_mm": 23.0,
                "rx_deg": 180.0,
                "ry_deg": 0.0,
                "rz_deg": -76.46,
                "speed_mm_s": 20.0,
                "gripper_action": "close",
                "step_index": 0,
                "object_id": "sim_cyl_1",
                "is_detour": False,
            },
            list(limits.home_joints_deg or [0.0] * 6),
            all_obstacles=auto_obs,
        )
        sim.apply_waypoint(
            {
                "name": "놓기(열기)",
                "x_mm": 330.0,
                "y_mm": -210.0,
                "z_mm": 23.0,
                "rx_deg": 180.0,
                "ry_deg": 0.0,
                "rz_deg": -76.46,
                "speed_mm_s": 20.0,
                "gripper_action": "open",
                "step_index": 0,
                "object_id": "sim_cyl_1",
                "is_detour": False,
            },
            list(limits.home_joints_deg or [0.0] * 6),
            all_obstacles=auto_obs,
        )

        # Call respawn_for_fixed_loop with pick_place step info
        sim.respawn_for_fixed_loop([
            {
                "action": "pick_place",
                "object_id": "sim_cyl_1",
                "pick_xy": [110.0, -210.0],
                "place": {"x_mm": 330.0, "y_mm": -210.0},
            }
        ])

        after_respawn = sim.snapshot()
        at_source = [
            o for o in after_respawn["objects"]
            if abs(o["x_mm"] - 110.0) <= 30.0 and abs(o["y_mm"] - (-210.0)) <= 30.0
        ]
        self.assertEqual(len(at_source), 1)
        self.assertEqual(at_source[0]["id"], "sim_cyl_1")
        self.assertAlmostEqual(at_source[0]["x_mm"], 110.0, places=2)
        self.assertAlmostEqual(at_source[0]["y_mm"], -210.0, places=2)
        self.assertAlmostEqual(at_source[0]["z_top_mm"], 40.0, places=2)

        at_dest = [
            o for o in after_respawn["objects"]
            if abs(o["x_mm"] - 330.0) <= 30.0 and abs(o["y_mm"] - (-210.0)) <= 30.0
        ]
        self.assertEqual(at_dest, [])

    def test_rotated_and_disabled_obstacles_and_limits_fallback(self) -> None:
        import robot_io
        from twin_sim import SimWorld

        limits = _load_limits()
        sim = SimWorld(CODE_ROOT, limits)

        # Disabled obstacle at (300, -200) should be ignored; enabled rotated box at (300, -200) should catch it
        obs_disabled = {
            "id": "obs_off",
            "source": "manual",
            "kind": "box",
            "label": "off",
            "x_mm": 300.0,
            "y_mm": -200.0,
            "z_base_mm": 0.0,
            "width_x_mm": 100.0,
            "width_y_mm": 100.0,
            "height_mm": 200.0,
            "yaw_deg": 0.0,
            "enabled": False,
        }
        obs_rot = {
            "id": "obs_rot",
            "source": "manual",
            "kind": "box",
            "label": "rot",
            "x_mm": 300.0,
            "y_mm": -200.0,
            "z_base_mm": 10.0,
            "width_x_mm": 100.0,
            "width_y_mm": 40.0,
            "height_mm": 60.0,
            "yaw_deg": 45.0,
            "enabled": True,
        }

        sim.apply_waypoint(
            {"x_mm": 120.0, "y_mm": -350.0, "z_mm": 27.0, "gripper_action": "close"},
            list(limits.home_joints_deg or [0.0] * 6),
            all_obstacles=[obs_disabled, obs_rot],
        )
        self.assertEqual(sim.snapshot()["held_object_id"], "sim_dice_1")

        # Point (300 + 30, -200 + 30) = (330, -170) is at local (42.4, 0) inside 100x40 rotated 45 deg box!
        sim.apply_waypoint(
            {"x_mm": 330.0, "y_mm": -170.0, "z_mm": 97.0, "gripper_action": "open"},
            list(limits.home_joints_deg or [0.0] * 6),
            all_obstacles=[obs_disabled, obs_rot],
        )
        dice = next(o for o in sim.snapshot()["objects"] if o["id"] == "sim_dice_1")
        self.assertAlmostEqual(dice["z_top_mm"], 70.0 + 44.0, places=2)

        # Verify fallback when limits has no home_joints_deg and no home_pose
        no_home_limits = robot_io.Limits(
            practice=True,
            ip=None,
            z_min_mm=15.0,
            workspace_mm=limits.workspace_mm,
            speed_max_mm_s=20.0,
            timeout_s=60.0,
            tool_rotation_deg=limits.tool_rotation_deg,
            home_joints_deg=None,
            home_pose=None,
            tool_offset_mm=172.0,
        )
        sim_no_home = SimWorld(CODE_ROOT, no_home_limits)
        snap_nh = sim_no_home.snapshot()
        self.assertEqual(len(snap_nh["current_joints"]), 6)
        self.assertEqual(len(snap_nh["current_pose"]), 6)


def _make_temp_root(tmp_dir: str, *, camera_setup: str = "eye_to_hand") -> Path:
    """Create a minimal isolated code/ root so API tests never write to code/D9/captures/."""
    import json
    import shutil

    tmp = Path(tmp_dir)
    for rel in (
        "D6/robot.json",
        "D6/robot_io.py",
        "D6/intrinsics.json",
        "D7/place.json",
        "D9/pick_settings.json",
        "D9/demo_log.csv",
        "D9/app_log.csv",
    ):
        src = CODE_ROOT / rel
        if src.exists():
            dst = tmp / rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dst)

    t_src = CODE_ROOT / "D6" / "T_base_cam.json"
    if t_src.exists():
        t_data = json.loads(t_src.read_text(encoding="utf-8"))
        t_data["setup"] = camera_setup
        t_dst = tmp / "D6" / "T_base_cam.json"
        t_dst.parent.mkdir(parents=True, exist_ok=True)
        t_dst.write_text(json.dumps(t_data, ensure_ascii=False, indent=2), encoding="utf-8")

    (tmp / "D9" / "captures").mkdir(parents=True, exist_ok=True)
    return tmp


def _wait_for_state(app, target_states: set[str], timeout_s: float = 15.0) -> dict:
    import time

    deadline = time.monotonic() + timeout_s
    last = {}
    while time.monotonic() < deadline:
        last = app.twin_run_status({})
        if last["state"] in target_states:
            return last
        time.sleep(0.02)
    raise AssertionError(f"Timed out waiting for {target_states}; last status={last}")


class TestTwinApiAndRunner(unittest.TestCase):
    def _import_app(self):
        import importlib

        return importlib.import_module("9_app")

    def test_twin_get_obstacles_plan_and_sim_execute(self) -> None:
        d9 = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp, camera_setup="eye_to_hand")
            app = d9.App(root, real=False)
            try:
                twin = app.twin({})
                self.assertTrue(twin["ok"])
                self.assertEqual(twin["mode"], "sim")
                self.assertEqual(twin["camera_setup"], "eye_to_hand")
                self.assertIn("current_joints", twin)
                self.assertIn("current_pose", twin)
                self.assertIn("gripper_open", twin)
                self.assertIn("held_object_id", twin)
                self.assertIn("obstacles", twin)
                self.assertIn("macros", twin)
                self.assertIn("table_z_mm", twin)
                self.assertIn("run_status", twin)

                # Clear existing auto obstacle and insert a blocking manual wall between (110, -210) and (330, -210)
                app.twin_obstacles({"action": "toggle", "id": "obs_auto_1", "enabled": False})
                obs_resp = app.twin_obstacles({
                    "action": "upsert",
                    "obstacle": {
                        "id": "wall_1",
                        "kind": "box",
                        "label": "수동 벽",
                        "x_mm": 220.0,
                        "y_mm": -210.0,
                        "z_base_mm": 0.0,
                        "width_x_mm": 30.0,
                        "width_y_mm": 140.0,
                        "height_mm": 120.0,
                        "yaw_deg": 0.0,
                        "enabled": True,
                    },
                })
                self.assertTrue(obs_resp["ok"])
                self.assertTrue(any(o["id"] == "wall_1" for o in obs_resp["obstacles"]))

                plan = app.twin_plan({
                    "action": "pick_place",
                    "object_id": "sim_cyl_1",
                    "place": {"x_mm": 350.0, "y_mm": -210.0, "z_surface_mm": 0.0},
                })
                self.assertTrue(plan["ok"], plan.get("reason"))
                self.assertEqual(plan["status"], "detour_proposed")
                self.assertTrue(plan["token"])
                token = plan["token"]

                # Missing estop_ok must be rejected and must NOT consume token
                with self.assertRaises(d9.Reply):
                    app.twin_execute({"token": token, "confirm": True, "estop_ok": False})

                exec_resp = app.twin_execute({"token": token, "confirm": True, "estop_ok": True})
                self.assertTrue(exec_resp["ok"])
                self.assertTrue(exec_resp["started"])

                final_status = _wait_for_state(app, {"done", "error", "stopped"})
                self.assertEqual(final_status["state"], "done", final_status.get("error"))

                after = app.twin({})
                cyl = next(o for o in after["objects"] if o["id"] == "sim_cyl_1")
                self.assertAlmostEqual(cyl["x_mm"], 350.0, delta=2.0)
                self.assertAlmostEqual(cyl["y_mm"], -210.0, delta=2.0)

                # Token cannot be reused
                with self.assertRaises(d9.Reply):
                    app.twin_execute({"token": token, "confirm": True, "estop_ok": True})
            finally:
                app.close()

    def test_fixed_sequence_ordered_multi_object_loop_and_respawn(self) -> None:
        d9 = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp)
            app = d9.App(root, real=False)
            try:
                app.twin_obstacles({"action": "toggle", "id": "obs_auto_1", "enabled": False})
                # Use two well-separated objects (> 100 mm apart) so open gripper + margin never clips neighbors
                with app.sim._lock:
                    app.sim._objects = [
                        {**o, "x_mm": 120.0, "y_mm": -360.0} if o["id"] == "sim_dice_1" else o
                        for o in app.sim._objects
                        if o["id"] in ("sim_cyl_1", "sim_dice_1")
                    ]
                steps = [
                    {
                        "action": "pick_place",
                        "object_id": "sim_dice_1",
                        "pick_xy": [120.0, -360.0],
                        "place": {"x_mm": 350.0, "y_mm": -360.0, "z_surface_mm": 0.0},
                    },
                    {
                        "action": "pick_place",
                        "object_id": "sim_cyl_1",
                        "pick_xy": [110.0, -210.0],
                        "place": {"x_mm": 350.0, "y_mm": -210.0, "z_surface_mm": 0.0},
                    },
                ]
                applied_order = []
                orig_apply = app.sim.apply_waypoint

                def spy_apply(wp, joints_deg, *, all_obstacles=None):
                    if wp.get("gripper_action") == "close":
                        applied_order.append(wp.get("object_id"))
                    return orig_apply(wp, joints_deg, all_obstacles=all_obstacles)

                app.sim.apply_waypoint = spy_apply
                plan = app.twin_plan({
                    "action": "macro",
                    "loop_mode": "fixed_sequence",
                    "steps": steps,
                    "repeat_count": 2,
                })
                self.assertTrue(plan["ok"], plan.get("reason"))
                self.assertTrue(plan["token"])

                resp = app.twin_execute({
                    "token": plan["token"],
                    "confirm": True,
                    "estop_ok": True,
                    "loop_mode": "fixed_sequence",
                    "repeat_count": 2,
                    "sim_respawn": True,
                    "sim_auto_continue": True,
                })
                self.assertTrue(resp["ok"])
                final = _wait_for_state(app, {"done", "error", "stopped"}, timeout_s=20.0)
                self.assertEqual(final["state"], "done", final.get("error"))
                self.assertEqual(final["loop_current"], 2)
                self.assertEqual(applied_order, ["sim_dice_1", "sim_cyl_1", "sim_dice_1", "sim_cyl_1"])
            finally:
                app.close()

    def test_auto_remaining_loop_pauses_for_confirm_and_resumes_or_stops(self) -> None:
        import json
        import threading
        import time
        import urllib.request

        d9 = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp)
            app = d9.App(root, real=False)
            server = None
            srv_thread = None
            try:
                app.twin_obstacles({"action": "toggle", "id": "obs_auto_1", "enabled": False})
                # Space objects > 100 mm apart and simulate a drop chute clearing already-placed parts
                with app.sim._lock:
                    app.sim._objects = [
                        {**app.sim._objects[0], "x_mm": 100.0, "y_mm": -180.0},
                        {**app.sim._objects[1], "x_mm": 100.0, "y_mm": -300.0},
                        {**app.sim._objects[2], "x_mm": 100.0, "y_mm": -420.0},
                    ]
                orig_apply = app.sim.apply_waypoint

                def chute_apply(wp, joints_deg, *, all_obstacles=None):
                    orig_apply(wp, joints_deg, all_obstacles=all_obstacles)
                    if wp.get("gripper_action") == "open":
                        with app.sim._lock:
                            app.sim._objects = [
                                o for o in app.sim._objects
                                if not (abs(o["x_mm"] - 360.0) <= 50.0 and abs(o["y_mm"] - (-240.0)) <= 50.0)
                            ]

                app.sim.apply_waypoint = chute_apply
                plan = app.twin_plan({
                    "action": "macro",
                    "loop_mode": "auto_remaining",
                    "place": {"x_mm": 360.0, "y_mm": -240.0, "z_surface_mm": 0.0},
                })
                self.assertTrue(plan["ok"], plan.get("reason"))

                app.twin_execute({
                    "token": plan["token"],
                    "confirm": True,
                    "estop_ok": True,
                    "loop_mode": "auto_remaining",
                    "sim_auto_continue": False,
                })
                paused1 = _wait_for_state(app, {"paused_for_confirm", "error", "done"})
                self.assertEqual(paused1["state"], "paused_for_confirm", paused1.get("error"))
                tok1 = paused1["pending_confirm"]["token"]
                self.assertTrue(tok1)

                # Missing confirm must be rejected
                with self.assertRaises(d9.Reply):
                    app.twin_resume({"token": tok1, "confirm": False, "estop_ok": True})
                self.assertEqual(app.twin_run_status({})["state"], "paused_for_confirm")

                # Re-plan during pause (yellow ▲ edit flow) must NOT deadlock
                replan = app.twin_plan({
                    "action": "pick_place",
                    "object_id": paused1["pending_confirm"]["next_object"]["id"],
                    "place": {"x_mm": 360.0, "y_mm": -240.0, "z_surface_mm": 0.0},
                    "via_points": [{"x_mm": 230.0, "y_mm": -300.0, "z_mm": 180.0}],
                })
                self.assertTrue(replan["ok"], replan.get("reason"))

                # Valid resume with override_plan_token executes object 2 and pauses before object 3
                resumed = app.twin_resume({
                    "token": tok1,
                    "confirm": True,
                    "estop_ok": True,
                    "override_plan_token": replan["token"],
                })
                self.assertTrue(resumed["ok"])

                paused2 = _wait_for_state(app, {"paused_for_confirm", "error", "done"})
                self.assertEqual(paused2["state"], "paused_for_confirm", paused2.get("error"))
                tok2 = paused2["pending_confirm"]["token"]
                self.assertNotEqual(tok1, tok2)

                # HTTP round-trip check for unlocked /api/twin/run_status and /api/twin/stop
                server = d9.make_server(app, port=0)
                port = server.server_address[1]
                srv_thread = threading.Thread(target=server.serve_forever, daemon=True)
                srv_thread.start()

                with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/twin/run_status", timeout=2.0) as r:
                    status_http = json.loads(r.read().decode("utf-8"))
                self.assertEqual(status_http["state"], "paused_for_confirm")

                req = urllib.request.Request(
                    f"http://127.0.0.1:{port}/api/twin/stop",
                    data=b"{}",
                    method="POST",
                    headers={"Content-Type": "application/json", "Origin": f"http://127.0.0.1:{port}"},
                )
                t0 = time.monotonic()
                with urllib.request.urlopen(req, timeout=2.0) as r:
                    stop_http = json.loads(r.read().decode("utf-8"))
                elapsed = time.monotonic() - t0
                self.assertTrue(stop_http["ok"])
                self.assertLess(elapsed, 0.5)

                stopped = _wait_for_state(app, {"stopped", "error", "done"})
                self.assertEqual(stopped["state"], "stopped")
            finally:
                if server is not None:
                    server.shutdown()
                    server.server_close()
                if srv_thread is not None:
                    srv_thread.join(timeout=2.0)
                app.close()

    def test_real_mid_loop_obstacle_change_pauses_for_confirm(self) -> None:
        from types import SimpleNamespace
        from unittest.mock import patch

        import robot_io
        import twin_obstacles

        d9 = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp, camera_setup="eye_to_hand")
            limits = robot_io.load_limits(root / "D6" / "robot.json")
            base_obj = {
                "id": "obj_1",
                "no": 1,
                "class": "원통",
                "score": 1.0,
                "x_mm": 110.0,
                "y_mm": -210.0,
                "z_top_mm": 40.0,
                "height_mm": 40.0,
                "long_mm": 40.0,
                "short_mm": 40.0,
                "size_mm": 40.0,
                "yaw_deg": 0.0,
                "round": True,
                "target": False,
            }
            blocking_wall = {
                "id": "obs_auto_new",
                "source": "auto",
                "kind": "box",
                "label": "새 장애물",
                "x_mm": 220.0,
                "y_mm": -210.0,
                "z_base_mm": 0.0,
                "width_x_mm": 30.0,
                "width_y_mm": 140.0,
                "height_mm": 120.0,
                "yaw_deg": 0.0,
                "enabled": True,
            }

            move_calls = []
            fake_robot = SimpleNamespace(
                _pose=limits.home_pose,
                _joints=limits.home_joints_deg,
                tool_pose=lambda: fake_robot._pose,
                joints_deg=lambda: fake_robot._joints,
                close=lambda: None,
                estop_released=lambda: True,
                sees_safety=lambda: False,
            )
            fake_gripper = SimpleNamespace(
                grip=lambda: None,
                release=lambda: None,
                disconnect=lambda: None,
            )

            def spy_move_to(robot, lim, pose, speed, xy_free=False):
                move_calls.append({"pose": pose, "speed": speed, "xy_free": xy_free})
                self.assertFalse(xy_free)
                self.assertLessEqual(speed, lim.speed_max_mm_s)
                flange_next = robot_io.to_flange(lim, pose)
                fake_robot._pose = flange_next
                rv = __import__("twin_planner")._load_deps(CODE_ROOT)[0]
                dh = rv.load_dh()
                to_flange, _ = d9.pick_engine._flange_from_tip(rv, dh, not lim.practice, lim)
                solved = rv.solve(dh, fake_robot._joints, rv.pose_matrix(rv.pose6(pose)) @ to_flange)
                if solved is not None:
                    fake_robot._joints = tuple(float(v) for v in solved)

            scan_count = {"n": 0}

            def fake_scan(*args, **kwargs):
                scan_count["n"] += 1
                obs = [] if scan_count["n"] == 1 else [blocking_wall]
                return {"objects": [dict(base_obj)], "auto_obstacles": obs, "table_z_mm": 0.0}

            fake_rio = SimpleNamespace(
                Pose=robot_io.Pose,
                SafetyError=robot_io.SafetyError,
                HOME_TOL_DEG=robot_io.HOME_TOL_DEG,
                to_tip=robot_io.to_tip,
                to_flange=robot_io.to_flange,
                load_limits=lambda p: limits,
                read_now=lambda real, lim: (fake_robot._pose, fake_robot._joints),
                connect=lambda real, lim: fake_robot,
                move_to=spy_move_to,
            )

            fake_cam = SimpleNamespace(close=lambda: None, check=lambda reconnect=True: True, capture=lambda *a, **k: None)
            fake_mod = SimpleNamespace(FIND_BY_HEIGHT=False, CameraSession=lambda: fake_cam)
            with (
                patch.object(d9, "_load", return_value=fake_mod),
                patch.object(d9.pick_engine, "load_robot_io", return_value=fake_rio),
                patch.object(d9.pick_engine, "connect_gripper", return_value=fake_gripper),
                patch.object(d9.pick_engine, "gripper_wait_s", return_value=0.0),
                patch.object(twin_obstacles, "scan_real_scene", side_effect=fake_scan),
            ):
                app = d9.App(root, real=True)
                try:
                    # eye_to_hand scan works even away from home and warns when tip XY is inside workspace
                    fake_robot._pose = robot_io.to_flange(
                        limits, robot_io.Pose(150.0, -250.0, 220.0, limits.tool_rotation_deg)
                    )
                    scan1 = app.twin_scan({})
                    self.assertTrue(scan1["ok"])
                    self.assertEqual(scan1["camera_setup"], "eye_to_hand")
                    self.assertTrue(scan1["arm_in_view_warning"])

                    # Restore home pose for planning Loop 1
                    fake_robot._pose = limits.home_pose
                    fake_robot._joints = limits.home_joints_deg

                    plan = app.twin_plan({
                        "action": "macro",
                        "loop_mode": "fixed_sequence",
                        "steps": [
                            {
                                "action": "pick_place",
                                "object_id": "obj_1",
                                "place": {"x_mm": 330.0, "y_mm": -210.0, "z_surface_mm": 0.0},
                            }
                        ],
                        "repeat_count": 2,
                    })
                    self.assertTrue(plan["ok"], plan.get("reason"))
                    self.assertEqual(plan["status"], "clear")

                    app.twin_execute({
                        "token": plan["token"],
                        "confirm": True,
                        "estop_ok": True,
                        "loop_mode": "fixed_sequence",
                        "repeat_count": 2,
                        "rescan_each_loop": True,
                    })

                    paused = _wait_for_state(app, {"paused_for_confirm", "error", "done"})
                    self.assertEqual(paused["state"], "paused_for_confirm", paused.get("error"))
                    self.assertTrue(paused["pending_confirm"]["token"])
                    self.assertNotEqual(paused["pending_confirm"]["token"], plan["token"])
                    self.assertEqual(paused["pending_confirm"]["plan"]["status"], "detour_proposed")

                    loop1_moves = len(move_calls)
                    self.assertGreater(loop1_moves, 0)
                    # Wait briefly and confirm robot NEVER moves automatically while paused
                    import time

                    time.sleep(0.15)
                    self.assertEqual(len(move_calls), loop1_moves)
                    self.assertEqual(app.twin_run_status({})["state"], "paused_for_confirm")

                    # Stop cleanly
                    app.twin_stop({})
                    stopped = _wait_for_state(app, {"stopped", "error", "done"})
                    self.assertEqual(stopped["state"], "stopped")
                finally:
                    app.close()

    def test_obstacle_mutation_invalidates_pending_token(self) -> None:
        d9 = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp)
            app = d9.App(root, real=False)
            try:
                app.twin_obstacles({"action": "toggle", "id": "obs_auto_1", "enabled": False})
                plan = app.twin_plan({
                    "action": "pick_place",
                    "object_id": "sim_cyl_1",
                    "place": {"x_mm": 350.0, "y_mm": -210.0, "z_surface_mm": 0.0},
                })
                self.assertTrue(plan["ok"], plan.get("reason"))
                old_token = plan["token"]

                app.twin_obstacles({
                    "action": "upsert",
                    "obstacle": {
                        "id": "manual_new",
                        "kind": "cylinder",
                        "label": "신규 장애물",
                        "x_mm": 300.0,
                        "y_mm": -380.0,
                        "z_base_mm": 0.0,
                        "width_x_mm": 50.0,
                        "height_mm": 70.0,
                        "enabled": True,
                    },
                })

                with self.assertRaises(d9.Reply):
                    app.twin_execute({"token": old_token, "confirm": True, "estop_ok": True})
            finally:
                app.close()

    def test_manager_summary_and_zero_object_scan(self) -> None:
        from types import SimpleNamespace
        from unittest.mock import patch

        import robot_io
        import twin_obstacles

        d9 = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp, camera_setup="eye_in_hand")
            app_sim = d9.App(root, real=False)
            try:
                summary = app_sim.manager_summary({})
                self.assertTrue(summary["ok"])
                self.assertEqual(summary["demo_total"], 11)
                self.assertEqual(summary["demo_completed"], 10)
                self.assertEqual(summary["demo_failed"], 1)
                self.assertEqual(summary["app_total"], 11)
                self.assertEqual(summary["app_completed"], 10)
                self.assertEqual(summary["app_failed"], 1)

                # sim mode endpoints work without hardware
                self.assertEqual(app_sim.state({})["mode"], "sim")
                link = app_sim.link({})
                self.assertTrue(link["robot"] and link["camera"])
                self.assertEqual(link["gripper"], "open")
                self.assertEqual(app_sim.check_camera({})["state"], "connected")
                self.assertTrue(app_sim.test_robot({})["ok"])

                # macros save/delete and sim reset
                saved = app_sim.twin_macros({"action": "save", "macro": {"id": "m1", "name": "테스트", "steps": []}})
                self.assertTrue(saved["ok"])
                self.assertEqual([m["id"] for m in saved["macros"]], ["m1"])
                deleted = app_sim.twin_macros({"action": "delete", "id": "m1"})
                self.assertEqual(deleted["macros"], [])
                reset_resp = app_sim.twin_sim_reset({})
                self.assertTrue(reset_resp["ok"])
                self.assertEqual(len(reset_resp["objects"]), 3)
            finally:
                app_sim.close()

            # Mocked real eye_in_hand scan: off-home rejected; at-home with 0 objects returns ok=True, objects=[]
            limits = robot_io.load_limits(root / "D6" / "robot.json")
            state = {"joints": tuple(v + 5.0 for v in limits.home_joints_deg), "pose": limits.home_pose}
            fake_rio = SimpleNamespace(
                HOME_TOL_DEG=robot_io.HOME_TOL_DEG,
                to_tip=robot_io.to_tip,
                load_limits=lambda p: limits,
                read_now=lambda real, lim: (state["pose"], state["joints"]),
            )
            fake_cam = SimpleNamespace(close=lambda: None, check=lambda reconnect=True: True)
            fake_mod = SimpleNamespace(FIND_BY_HEIGHT=False, CameraSession=lambda: fake_cam)
            with (
                patch.object(d9, "_load", return_value=fake_mod),
                patch.object(d9.pick_engine, "load_robot_io", return_value=fake_rio),
                patch.object(twin_obstacles, "scan_real_scene", return_value={"objects": [], "auto_obstacles": [], "table_z_mm": 0.0}),
            ):
                app_real = d9.App(root, real=True)
                try:
                    with self.assertRaises(d9.Reply) as ctx:
                        app_real.twin_sim_reset({})
                    self.assertEqual(ctx.exception.status, 400)

                    off_home = app_real.twin_scan({})
                    self.assertFalse(off_home["ok"])
                    self.assertTrue(off_home.get("need_home"))

                    state["joints"] = limits.home_joints_deg
                    zero_scan = app_real.twin_scan({})
                    self.assertTrue(zero_scan["ok"])
                    self.assertEqual(zero_scan["objects"], [])
                    self.assertEqual(zero_scan["camera_setup"], "eye_in_hand")
                finally:
                    app_real.close()


if __name__ == "__main__":
    unittest.main()
