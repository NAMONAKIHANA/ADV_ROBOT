"""Unit tests for offline SimWorld simulation (Task 3) and Runner/API (Task 4)."""

import sys
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parent.parent / folder) for folder in ("", "camera", "robot", "twin", "tools")]

import sys
import tempfile
import unittest
from pathlib import Path


CODE_ROOT = Path(__file__).resolve().parent.parent  # code/


def _load_limits():
    import robot_io

    return robot_io.load_limits(CODE_ROOT / "config" / "robot.json")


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
        self.assertEqual((by_id["sim_cyl_1"]["x_mm"], by_id["sim_cyl_1"]["y_mm"]), (100.0, -180.0))
        self.assertEqual((by_id["sim_dice_1"]["x_mm"], by_id["sim_dice_1"]["y_mm"]), (90.0, -305.0))
        self.assertEqual((by_id["sim_cyl_2"]["x_mm"], by_id["sim_cyl_2"]["y_mm"]), (100.0, -430.0))

        # Verify 1 auto obstacle inside workspace_mm
        auto_obs = snap["auto_obstacles"]
        self.assertEqual(len(auto_obs), 1)
        obs = auto_obs[0]
        self.assertEqual(obs["id"], "obs_auto_1")
        self.assertEqual(obs["source"], "auto")
        self.assertEqual(obs["kind"], "box")
        self.assertEqual((obs["x_mm"], obs["y_mm"]), (245.0, -290.0))
        self.assertEqual((obs["width_x_mm"], obs["width_y_mm"], obs["height_mm"]), (60.0, 90.0, 110.0))
        self.assertTrue(obs["enabled"])
        self.assertGreaterEqual(obs["x_mm"], x_lo)
        self.assertLessEqual(obs["x_mm"], x_hi)
        self.assertGreaterEqual(obs["y_mm"], y_lo)
        self.assertLessEqual(obs["y_mm"], y_hi)

        # Mutate state and verify .reset() restores everything
        sim.apply_waypoint(
            {
                "name": "집기(닫기)",
                "x_mm": 100.0,
                "y_mm": -180.0,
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

        # Verify overhead camera fallback when T_base_cam.json is absent
        with tempfile.TemporaryDirectory() as tmp:
            sim_fallback = SimWorld(Path(tmp), limits)
            cam_fb = sim_fallback.snapshot()["camera"]
            self.assertFalse(cam_fb["on_wrist"])
            self.assertAlmostEqual(cam_fb["position"][0], (x_lo + x_hi) / 2, places=1)
            self.assertAlmostEqual(cam_fb["position"][1], (y_lo + y_hi) / 2, places=1)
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
                "x_mm": 100.0,
                "y_mm": -180.0,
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
                "x_mm": 245.0,
                "y_mm": -290.0,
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
        self.assertAlmostEqual(cyl["x_mm"], 245.0, places=2)
        self.assertAlmostEqual(cyl["y_mm"], -290.0, places=2)
        self.assertAlmostEqual(cyl["z_top_mm"], 150.0, places=2)

    def test_respawn_for_fixed_loop(self) -> None:
        from twin_sim import SimWorld

        limits = _load_limits()
        sim = SimWorld(CODE_ROOT, limits)
        auto_obs = sim.snapshot()["auto_obstacles"]

        # Move sim_cyl_1 from (100, -180) to table spot (330, -210)
        sim.apply_waypoint(
            {
                "name": "집기(닫기)",
                "x_mm": 100.0,
                "y_mm": -180.0,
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
                "pick_xy": [100.0, -180.0],
                "place": {"x_mm": 330.0, "y_mm": -210.0},
            }
        ])

        after_respawn = sim.snapshot()
        at_source = [
            o for o in after_respawn["objects"]
            if abs(o["x_mm"] - 100.0) <= 30.0 and abs(o["y_mm"] - (-180.0)) <= 30.0
        ]
        self.assertEqual(len(at_source), 1)
        self.assertEqual(at_source[0]["id"], "sim_cyl_1")
        self.assertAlmostEqual(at_source[0]["x_mm"], 100.0, places=2)
        self.assertAlmostEqual(at_source[0]["y_mm"], -180.0, places=2)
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
            {"x_mm": 90.0, "y_mm": -305.0, "z_mm": 27.0, "gripper_action": "close"},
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

    def test_sim_world_set_live_joints_moves_held_object_smoothly(self) -> None:
        from twin_sim import SimWorld

        limits = _load_limits()
        sim = SimWorld(CODE_ROOT, limits)
        auto_obs = sim.snapshot()["auto_obstacles"]
        sim.apply_waypoint(
            {"x_mm": 100.0, "y_mm": -180.0, "z_mm": 23.0, "gripper_action": "close", "object_id": "sim_cyl_1"},
            list(limits.home_joints_deg or [0.0] * 6),
            all_obstacles=auto_obs,
        )
        self.assertAlmostEqual(sim.held_carry_dz_mm(), 17.0, places=2)
        snap = sim.set_live_joints(list(limits.home_joints_deg or [0.0] * 6))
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
        cyl = next(o for o in snap["objects"] if o["id"] == "sim_cyl_1")
        self.assertAlmostEqual(cyl["x_mm"], snap["current_pose"][0], places=1)
        self.assertAlmostEqual(cyl["y_mm"], snap["current_pose"][1], places=1)
        self.assertAlmostEqual(cyl["z_top_mm"], snap["current_pose"][2] + 17.0, places=1)


def _make_temp_root(tmp_dir: str, *, camera_setup: str = "eye_to_hand") -> Path:
    """Create a minimal isolated code/ root so API tests never write to code/captures/."""
    import json
    import shutil

    tmp = Path(tmp_dir)
    for rel in (
        "config/robot.json",
        "robot/robot_io.py",
        "config/intrinsics.json",
        "config/place.json",
        "config/pick_settings.json",
    ):
        src = CODE_ROOT / rel
        if src.exists():
            dst = tmp / rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dst)

    code_dir = tmp
    code_dir.mkdir(parents=True, exist_ok=True)
    # Deterministic synthetic CSVs (demo_log.csv intentionally omits 전체_s to verify stage-sum fallback)
    (code_dir / "logs").mkdir(exist_ok=True)
    (code_dir / "logs" / "demo_log.csv").write_text(
        "시연,회,시각,모드,장면,결과,멈춘 이유,촬영_s,검출_s,좌표변환_s,모션+DO_s,변형,물체,물체_X_mm,물체_Y_mm,놓을 곳\n"
        "d1,1,2026-12-23 11:00:00,실제 장비,,완주,,4.0,1.0,0.5,54.5,기본,원통,300.0,-300.0,\"(200, -150)\"\n"
        "d1,2,2026-12-23 11:05:00,실제 장비,,완주,,5.0,1.0,0.5,33.5,기본,주사위,310.0,-310.0,\"(290, -200)\"\n"
        "d1,3,2026-12-23 11:10:00,실제 장비,,4단계 모션+DO,비상정지,4.0,1.0,0.5,,기본,,,,\n",
        encoding="utf-8-sig",
    )
    (code_dir / "logs" / "app_log.csv").write_text(
        "time,mode,class,slot,object_x_mm,object_y_mm,raw_x_mm,raw_y_mm,offset_dx_mm,offset_dy_mm,grip_z_mm,place_x_mm,place_y_mm,expected_total_s,actual_total_s,do_on_waypoint,do_off_waypoint,completed,result,wait_ok,overrides\n"
        "2026-12-23 11:00:00,real,원통,원통,300,-300,300,-300,0,0,23,200,-150,35,36.0,2,5,true,완주,true,\n"
        "2026-12-23 11:05:00,real,주사위,주사위,310,-310,310,-310,0,0,24,290,-200,32,34.0,2,5,true,완주,true,\n"
        "2026-12-23 11:10:00,real,주사위,주사위,300,-340,300,-340,0,0,24,290,-200,30,19.0,2,0,false,중단,true,\n",
        encoding="utf-8-sig",
    )

    t_src = CODE_ROOT / "config" / "T_base_cam.json"
    if t_src.exists():
        t_data = json.loads(t_src.read_text(encoding="utf-8"))
        t_data["setup"] = camera_setup
        t_dst = tmp / "config" / "T_base_cam.json"
        t_dst.parent.mkdir(parents=True, exist_ok=True)
        t_dst.write_text(json.dumps(t_data, ensure_ascii=False, indent=2), encoding="utf-8")

    (tmp / "captures").mkdir(parents=True, exist_ok=True)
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

        return importlib.import_module("app")

    def test_default_sim_scene_all_objects_pickable_with_detour(self) -> None:
        import math
        import numpy as np
        import twin_planner as tp

        robot_app = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp)
            app = robot_app.App(root, real=False)
            try:
                snap = app.sim.snapshot()
                objs = snap["objects"]
                obs = snap["auto_obstacles"][0]
                (x_lo, x_hi), (y_lo, y_hi), _ = app.sim.limits.workspace_mm

                # All 3 objects strictly inside workspace, >= 120 mm apart, >= 95 mm from obs_auto_1 faces
                for i, a in enumerate(objs):
                    self.assertGreaterEqual(a["x_mm"], x_lo)
                    self.assertLessEqual(a["x_mm"], x_hi)
                    self.assertGreaterEqual(a["y_mm"], y_lo)
                    self.assertLessEqual(a["y_mm"], y_hi)
                    d_obs = float(tp._obs_xy_distances(np.array([[a["x_mm"], a["y_mm"]]]), obs)[0])
                    self.assertGreaterEqual(d_obs, 95.0, f"{a['id']} too close to obs_auto_1: {d_obs:.1f}")
                    for b in objs[i + 1:]:
                        d_pair = math.hypot(a["x_mm"] - b["x_mm"], a["y_mm"] - b["y_mm"])
                        self.assertGreaterEqual(d_pair, 120.0, f"{a['id']} & {b['id']} too close: {d_pair:.1f}")

                # All 3 default objects plan cleanly with obs_auto_1 enabled, and sim_cyl_1 detours across it
                places = {
                    "sim_cyl_1": {"x_mm": 360.0, "y_mm": -350.0, "z_surface_mm": 0.0},
                    "sim_dice_1": {"x_mm": 360.0, "y_mm": -290.0, "z_surface_mm": 0.0},
                    "sim_cyl_2": {"x_mm": 350.0, "y_mm": -200.0, "z_surface_mm": 0.0},
                }
                statuses = {}
                for obj in objs:
                    res = app.twin_plan({
                        "action": "pick_place",
                        "object_id": obj["id"],
                        "place": places[obj["id"]],
                    })
                    self.assertTrue(res["ok"], f"{obj['id']} failed: {res.get('reason')}")
                    self.assertIn(res["status"], ("clear", "detour_proposed"))
                    statuses[obj["id"]] = res["status"]
                self.assertEqual(statuses["sim_cyl_1"], "detour_proposed", statuses)
            finally:
                app.close()

    def test_twin_get_obstacles_plan_and_sim_execute(self) -> None:
        robot_app = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp, camera_setup="eye_to_hand")
            app = robot_app.App(root, real=False)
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
                with self.assertRaises(robot_app.Reply):
                    app.twin_execute({"token": token, "confirm": True, "estop_ok": False})

                exec_resp = app.twin_execute({"token": token, "confirm": True, "estop_ok": True})
                self.assertTrue(exec_resp["ok"])
                self.assertTrue(exec_resp["started"])

                final_status = _wait_for_state(app, {"done", "error", "stopped"})
                self.assertEqual(final_status["state"], "done", final_status.get("error"))
                self.assertEqual(app.moved, 1)
                self.assertEqual(app.manager_summary({})["demo_total"], 3)

                after = app.twin({})
                cyl = next(o for o in after["objects"] if o["id"] == "sim_cyl_1")
                self.assertAlmostEqual(cyl["x_mm"], 350.0, delta=2.0)
                self.assertAlmostEqual(cyl["y_mm"], -210.0, delta=2.0)

                # Token cannot be reused
                with self.assertRaises(robot_app.Reply):
                    app.twin_execute({"token": token, "confirm": True, "estop_ok": True})
            finally:
                app.close()

    def test_fixed_sequence_ordered_multi_object_loop_and_respawn(self) -> None:
        robot_app = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp)
            app = robot_app.App(root, real=False)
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
                        "pick_xy": [100.0, -180.0],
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

        robot_app = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp)
            app = robot_app.App(root, real=False)
            server = None
            srv_thread = None
            try:
                app.twin_obstacles({"action": "toggle", "id": "obs_auto_1", "enabled": False})
                # Space objects > 120 mm apart and do NOT delete placed parts (real auto-offset drop slots)
                with app.sim._lock:
                    app.sim._objects = [
                        {**app.sim._objects[0], "x_mm": 100.0, "y_mm": -180.0},
                        {**app.sim._objects[1], "x_mm": 100.0, "y_mm": -305.0},
                        {**app.sim._objects[2], "x_mm": 100.0, "y_mm": -430.0},
                    ]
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
                slot2 = paused1["pending_confirm"]["place"]
                self.assertIsNotNone(slot2)
                self.assertNotEqual((slot2["x_mm"], slot2["y_mm"]), (360.0, -240.0))

                # Missing confirm must be rejected
                with self.assertRaises(robot_app.Reply):
                    app.twin_resume({"token": tok1, "confirm": False, "estop_ok": True})
                self.assertEqual(app.twin_run_status({})["state"], "paused_for_confirm")

                # Re-plan during pause (yellow ▲ edit flow) must NOT deadlock
                replan = app.twin_plan({
                    "action": "pick_place",
                    "object_id": paused1["pending_confirm"]["next_object"]["id"],
                    "place": slot2,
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
                slot3 = paused2["pending_confirm"]["place"]
                self.assertIsNotNone(slot3)
                self.assertNotEqual((slot3["x_mm"], slot3["y_mm"]), (slot2["x_mm"], slot2["y_mm"]))
                self.assertEqual(len(app.sim.snapshot()["objects"]), 3)

                # HTTP round-trip check for unlocked /api/twin/run_status and /api/twin/stop
                server = robot_app.make_server(app, port=0)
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

                # Verify full 3-object auto_remaining completes cleanly without deleting placed parts
                app.twin_sim_reset({})
                app.twin_obstacles({"action": "toggle", "id": "obs_auto_1", "enabled": False})
                with app.sim._lock:
                    app.sim._objects = [
                        {**app.sim._objects[0], "x_mm": 100.0, "y_mm": -180.0},
                        {**app.sim._objects[1], "x_mm": 100.0, "y_mm": -305.0},
                        {**app.sim._objects[2], "x_mm": 100.0, "y_mm": -430.0},
                    ]
                full_plan = app.twin_plan({
                    "action": "macro",
                    "loop_mode": "auto_remaining",
                    "place": {"x_mm": 360.0, "y_mm": -240.0, "z_surface_mm": 0.0},
                })
                self.assertTrue(full_plan["ok"], full_plan.get("reason"))
                moved_before = app.moved
                app.twin_execute({
                    "token": full_plan["token"],
                    "confirm": True,
                    "estop_ok": True,
                    "loop_mode": "auto_remaining",
                    "sim_auto_continue": True,
                })
                finished = _wait_for_state(app, {"done", "error", "stopped"}, timeout_s=20.0)
                self.assertEqual(finished["state"], "done", finished.get("error"))
                self.assertEqual(app.moved - moved_before, 3)
                final_objs = app.sim.snapshot()["objects"]
                self.assertEqual(len(final_objs), 3)
                for obj in final_objs:
                    self.assertGreater(obj["x_mm"], 200.0)
                import math
                for i, a in enumerate(final_objs):
                    for b in final_objs[i + 1:]:
                        self.assertGreaterEqual(math.hypot(a["x_mm"] - b["x_mm"], a["y_mm"] - b["y_mm"]), 98.0)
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

        robot_app = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp, camera_setup="eye_to_hand")
            limits = robot_io.load_limits(root / "config" / "robot.json")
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
                to_flange, _ = robot_app.pick_engine._flange_from_tip(rv, dh, not lim.practice, lim)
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
            fake_mod = SimpleNamespace(
                FIND_BY_HEIGHT=False,
                CameraSession=lambda: fake_cam,
                STAGES=("촬영", "검출", "좌표변환", "모션+DO"),
            )
            with (
                patch.object(robot_app, "_load", return_value=fake_mod),
                patch.object(robot_app.App, "_failed_checks", return_value=""),
                patch.object(robot_app.pick_engine, "load_robot_io", return_value=fake_rio),
                patch.object(robot_app.pick_engine, "connect_gripper", return_value=fake_gripper),
                patch.object(robot_app.pick_engine, "gripper_wait_s", return_value=0.0),
                patch.object(twin_obstacles, "scan_real_scene", side_effect=fake_scan),
            ):
                app = robot_app.App(root, real=True)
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
        robot_app = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp)
            app = robot_app.App(root, real=False)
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

                with self.assertRaises(robot_app.Reply):
                    app.twin_execute({"token": old_token, "confirm": True, "estop_ok": True})
            finally:
                app.close()

    def test_manager_summary_and_zero_object_scan(self) -> None:
        from types import SimpleNamespace
        from unittest.mock import patch

        import robot_io
        import twin_obstacles

        robot_app = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp, camera_setup="eye_in_hand")
            app_sim = robot_app.App(root, real=False)
            try:
                summary = app_sim.manager_summary({})
                self.assertTrue(summary["ok"])
                self.assertEqual(summary["demo_total"], 3)
                self.assertEqual(summary["demo_completed"], 2)
                self.assertEqual(summary["demo_failed"], 1)
                self.assertAlmostEqual(summary["demo_avg_total_s"], 50.0, places=2)
                self.assertEqual(summary["demo_recent"][0]["total_s"], "60.0")
                self.assertEqual(summary["app_total"], 3)
                self.assertEqual(summary["app_completed"], 2)
                self.assertEqual(summary["app_failed"], 1)
                self.assertAlmostEqual(summary["app_avg_actual_s"], 35.0, places=2)

                # sim mode endpoints work without hardware
                self.assertEqual(app_sim.state({})["mode"], "sim")
                link = app_sim.link({})
                self.assertTrue(link["robot"] and link["camera"])
                self.assertEqual(link["gripper"], "open")
                self.assertEqual(app_sim.check_camera({})["state"], "connected")
                self.assertTrue(app_sim.test_robot({})["ok"])

                # sim mode reset_slots must reject with 400 and never create slots.json
                with self.assertRaises(robot_app.Reply) as slots_ctx:
                    app_sim.reset_slots({})
                self.assertEqual(slots_ctx.exception.status, 400)
                self.assertFalse((root / "captures" / "slots.json").exists())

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
            limits = robot_io.load_limits(root / "config" / "robot.json")
            state = {"joints": tuple(v + 5.0 for v in limits.home_joints_deg), "pose": limits.home_pose}
            fake_rio = SimpleNamespace(
                HOME_TOL_DEG=robot_io.HOME_TOL_DEG,
                to_tip=robot_io.to_tip,
                load_limits=lambda p: limits,
                read_now=lambda real, lim: (state["pose"], state["joints"]),
            )
            fake_cam = SimpleNamespace(close=lambda: None, check=lambda reconnect=True: True)
            fake_mod = SimpleNamespace(
                FIND_BY_HEIGHT=False,
                CameraSession=lambda: fake_cam,
                STAGES=("촬영", "검출", "좌표변환", "모션+DO"),
            )
            import numpy as np
            fake_color = np.full((60, 80, 3), 120, dtype=np.uint8)
            with (
                patch.object(robot_app, "_load", return_value=fake_mod),
                patch.object(robot_app.pick_engine, "load_robot_io", return_value=fake_rio),
                patch.object(
                    twin_obstacles,
                    "scan_real_scene",
                    return_value={"objects": [], "auto_obstacles": [], "table_z_mm": 0.0, "color": fake_color},
                ),
            ):
                app_real = robot_app.App(root, real=True)
                try:
                    with self.assertRaises(robot_app.Reply) as ctx:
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
                    self.assertEqual(zero_scan["photo"], "scene")
                    self.assertTrue(zero_scan["frame_id"])
                    png_bytes = app_real.image_bytes("scene", zero_scan["frame_id"])
                    self.assertTrue(png_bytes and png_bytes.startswith(b"\x89PNG"))
                finally:
                    app_real.close()

    def test_saved_places_save_replace_delete_and_reject(self) -> None:
        robot_app = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp, camera_setup="eye_in_hand")
            app = robot_app.App(root, real=False)
            try:
                self.assertEqual(app.twin({})["saved_places"], [])
                (x_lo, x_hi), (y_lo, y_hi), _ = app.sim.limits.workspace_mm
                x, y = (x_lo + x_hi) / 2, (y_lo + y_hi) / 2
                spot = {"name": " 왼쪽  상자 ", "x_mm": x, "y_mm": y, "z_surface_mm": 0.0, "on_obstacle": False}
                first = app.twin_places({"action": "save", "place": spot})["saved_places"]
                self.assertEqual([p["name"] for p in first], ["왼쪽 상자"])
                moved = app.twin_places({"action": "save", "place": {**spot, "x_mm": x + 10}})["saved_places"]
                self.assertEqual(len(moved), 1)
                self.assertEqual(moved[0]["id"], first[0]["id"])
                self.assertAlmostEqual(moved[0]["x_mm"], round(x + 10, 1))
                for bad in (
                    {**spot, "name": " "},
                    {**spot, "x_mm": "abc"},
                    {**spot, "x_mm": float("nan")},
                    {**spot, "x_mm": x_hi + 1},
                    None,
                ):
                    with self.assertRaises(robot_app.Reply) as ctx:
                        app.twin_places({"action": "save", "place": bad})
                    self.assertEqual(ctx.exception.status, 400)
                self.assertEqual(app.twin({})["saved_places"], moved)
            finally:
                app.close()

            reopened = robot_app.App(root, real=False)
            try:
                self.assertEqual(reopened.twin({})["saved_places"], moved)
                left = reopened.twin_places({"action": "delete", "id": moved[0]["id"]})["saved_places"]
                self.assertEqual(left, [])
                (root / "captures" / "saved_places.json").write_text("깨진 파일", encoding="utf-8")
                self.assertEqual(reopened.twin({})["saved_places"], [])
            finally:
                reopened.close()

    def test_manager_summary_missing_and_corrupt_csvs(self) -> None:
        robot_app = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp)
            demo = root / "logs" / "demo_log.csv"
            app_log = root / "logs" / "app_log.csv"
            demo.unlink()
            app_log.unlink()

            app = robot_app.App(root, real=False)
            try:
                missing = app.manager_summary({})
                self.assertTrue(missing["ok"])
                self.assertEqual(missing["demo_total"], 0)
                self.assertEqual(missing["app_total"], 0)
                self.assertIsNone(missing["demo_avg_total_s"])

                demo.write_bytes(b"\xff\xfe\x00\x00corrupt")
                app_log.write_text("not,valid\x00csv\nbinary", encoding="utf-8")
                corrupt = app.manager_summary({})
                self.assertTrue(corrupt["ok"])
                self.assertEqual(corrupt["demo_total"], 0)
                self.assertEqual(corrupt["app_total"], 0)
            finally:
                app.close()

    def test_unlocked_stop_and_status_while_app_lock_held_and_running(self) -> None:
        import json
        import threading
        import time
        import urllib.request

        robot_app = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp)
            app = robot_app.App(root, real=False)
            server = None
            srv_thread = None
            locked_by_test = False
            try:
                app.twin_obstacles({"action": "toggle", "id": "obs_auto_1", "enabled": False})
                orig_apply = app.sim.apply_waypoint

                def slow_apply(wp, joints_deg, *, all_obstacles=None):
                    time.sleep(0.08)
                    return orig_apply(wp, joints_deg, all_obstacles=all_obstacles)

                app.sim.apply_waypoint = slow_apply
                plan = app.twin_plan({
                    "action": "pick_place",
                    "object_id": "sim_cyl_1",
                    "place": {"x_mm": 350.0, "y_mm": -210.0, "z_surface_mm": 0.0},
                })
                self.assertTrue(plan["ok"], plan.get("reason"))
                app.twin_execute({"token": plan["token"], "confirm": True, "estop_ok": True})
                running = _wait_for_state(app, {"running", "done", "error"})
                self.assertEqual(running["state"], "running")

                server = robot_app.make_server(app, port=0)
                port = server.server_address[1]
                srv_thread = threading.Thread(target=server.serve_forever, daemon=True)
                srv_thread.start()

                # Explicitly hold app.lock to prove status & stop never block on it
                app.lock.acquire()
                locked_by_test = True

                t0 = time.monotonic()
                with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/twin/run_status", timeout=2.0) as r:
                    st = json.loads(r.read().decode("utf-8"))
                self.assertEqual(st["state"], "running")
                self.assertLess(time.monotonic() - t0, 0.5)

                req = urllib.request.Request(
                    f"http://127.0.0.1:{port}/api/twin/stop",
                    data=b"{}",
                    method="POST",
                    headers={"Content-Type": "application/json", "Origin": f"http://127.0.0.1:{port}"},
                )
                t1 = time.monotonic()
                with urllib.request.urlopen(req, timeout=2.0) as r:
                    stop_resp = json.loads(r.read().decode("utf-8"))
                self.assertTrue(stop_resp["ok"])
                self.assertLess(time.monotonic() - t1, 0.5)

                # twin_plan must reject with 409 BUSY while app.lock is held (even in sim mode)
                with self.assertRaises(robot_app.Reply) as plan_busy:
                    app.twin_plan({"action": "pick_place", "object_id": "sim_cyl_1", "place": {"x_mm": 350.0, "y_mm": -210.0}})
                self.assertEqual(plan_busy.exception.status, 409)

                stopped = _wait_for_state(app, {"stopped", "done", "error"})
                self.assertEqual(stopped["state"], "stopped")
            finally:
                if locked_by_test:
                    app.lock.release()
                if server is not None:
                    server.shutdown()
                    server.server_close()
                if srv_thread is not None:
                    srv_thread.join(timeout=2.0)
                app.close()

    def test_real_object_change_pauses_and_post_move_stop_and_plan_409(self) -> None:
        import threading
        import time
        from types import SimpleNamespace
        from unittest.mock import patch

        import robot_io
        import twin_obstacles

        robot_app = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp, camera_setup="eye_to_hand")
            limits = robot_io.load_limits(root / "config" / "robot.json")
            obj_v1 = {
                "id": "obj_1", "no": 1, "class": "원통", "score": 1.0,
                "x_mm": 110.0, "y_mm": -210.0, "z_top_mm": 40.0,
                "height_mm": 40.0, "long_mm": 40.0, "short_mm": 40.0,
                "size_mm": 40.0, "yaw_deg": 0.0, "round": True, "target": False,
            }
            # Shifted pickable object (no auto_obstacles change -> still clear path, but different path!)
            obj_v2 = {**obj_v1, "x_mm": 135.0, "y_mm": -240.0}

            events = []
            read_now_calls = {"n": 0}
            move_started = threading.Event()
            stop_on_close_leg = {"armed": False}
            fake_robot = SimpleNamespace(
                _pose=limits.home_pose,
                _joints=limits.home_joints_deg,
                tool_pose=lambda: fake_robot._pose,
                joints_deg=lambda: fake_robot._joints,
                close=lambda: None,
                estop_released=lambda: True,
                sees_safety=lambda: False,
            )
            app_ref = {"app": None}

            fake_gripper = SimpleNamespace(
                grip=lambda: events.append("grip"),
                release=lambda: events.append("release"),
                disconnect=lambda: None,
            )

            def spy_move_to(robot, lim, pose, speed, xy_free=False):
                self.assertFalse(xy_free)
                self.assertLessEqual(speed, lim.speed_max_mm_s)
                events.append(f"move:{round(pose.z_mm, 1)}")
                move_started.set()
                if stop_on_close_leg["armed"] and abs(pose.z_mm - 23.0) < 2.0:
                    app_ref["app"].twin_stop({})
                if not stop_on_close_leg["armed"]:
                    time.sleep(0.015)
                flange_next = robot_io.to_flange(lim, pose)
                fake_robot._pose = flange_next
                rv = __import__("twin_planner")._load_deps(CODE_ROOT)[0]
                dh = rv.load_dh()
                to_flange, _ = robot_app.pick_engine._flange_from_tip(rv, dh, not lim.practice, lim)
                solved = rv.solve(dh, fake_robot._joints, rv.pose_matrix(rv.pose6(pose)) @ to_flange)
                if solved is not None:
                    fake_robot._joints = tuple(float(v) for v in solved)

            scan_calls = {"n": 0}

            def fake_scan(*args, **kwargs):
                scan_calls["n"] += 1
                obj = obj_v1 if scan_calls["n"] == 1 else obj_v2
                return {"objects": [dict(obj)], "auto_obstacles": [], "table_z_mm": 0.0}

            def spy_read_now(real, lim):
                read_now_calls["n"] += 1
                return fake_robot._pose, fake_robot._joints

            fake_rio = SimpleNamespace(
                Pose=robot_io.Pose,
                SafetyError=robot_io.SafetyError,
                HOME_TOL_DEG=robot_io.HOME_TOL_DEG,
                to_tip=robot_io.to_tip,
                to_flange=robot_io.to_flange,
                load_limits=lambda p: limits,
                read_now=spy_read_now,
                connect=lambda real, lim: fake_robot,
                move_to=spy_move_to,
                move_home=lambda r, l: None,
            )
            fake_cam = SimpleNamespace(close=lambda: None, check=lambda reconnect=True: True)
            fake_mod = SimpleNamespace(
                FIND_BY_HEIGHT=False,
                CameraSession=lambda: fake_cam,
                STAGES=("촬영", "검출", "좌표변환", "모션+DO"),
            )
            with (
                patch.object(robot_app, "_load", return_value=fake_mod),
                patch.object(robot_app.App, "_failed_checks", return_value=""),
                patch.object(robot_app.pick_engine, "load_robot_io", return_value=fake_rio),
                patch.object(robot_app.pick_engine, "connect_gripper", return_value=fake_gripper),
                patch.object(robot_app.pick_engine, "gripper_wait_s", return_value=0.0),
                patch.object(twin_obstacles, "scan_real_scene", side_effect=fake_scan),
            ):
                app = robot_app.App(root, real=True)
                app_ref["app"] = app
                try:
                    app.twin_scan({})
                    plan = app.twin_plan({
                        "action": "macro",
                        "loop_mode": "fixed_sequence",
                        "steps": [{
                            "action": "pick_place",
                            "object_id": "obj_1",
                            "place": {"x_mm": 350.0, "y_mm": -210.0, "z_surface_mm": 0.0},
                        }],
                        "repeat_count": 2,
                    })
                    self.assertTrue(plan["ok"], plan.get("reason"))
                    self.assertEqual(plan["status"], "clear")

                    app.twin_execute({
                        "token": plan["token"], "confirm": True, "estop_ok": True,
                        "loop_mode": "fixed_sequence", "repeat_count": 2, "rescan_each_loop": True,
                    })
                    self.assertTrue(move_started.wait(timeout=2.0))
                    # twin_plan must return 409 BUSY while real runner is running without touching read_now
                    reads_before = read_now_calls["n"]
                    with self.assertRaises(robot_app.Reply) as ctx:
                        app.twin_plan({"action": "pick_place", "object_id": "obj_1", "place": {"x_mm": 350.0, "y_mm": -210.0}})
                    self.assertEqual(ctx.exception.status, 409)
                    self.assertEqual(read_now_calls["n"], reads_before)

                    paused = _wait_for_state(app, {"paused_for_confirm", "error", "done"})
                    self.assertEqual(paused["state"], "paused_for_confirm", paused.get("error"))
                    self.assertEqual(paused["pending_confirm"]["plan"]["status"], "clear")
                    # Initial open gripper happened before the first move!
                    self.assertEqual(events[0], "release")
                    self.assertIn("grip", events)
                    self.assertLess(events.index("release"), events.index("grip"))

                    app.twin_stop({})
                    _wait_for_state(app, {"stopped", "error", "done"})

                    # Now verify post-move stop prevents gripper.grip() from firing
                    events.clear()
                    fake_robot._pose = limits.home_pose
                    fake_robot._joints = limits.home_joints_deg
                    stop_on_close_leg["armed"] = True
                    plan2 = app.twin_plan({
                        "action": "pick_place",
                        "object_id": "obj_1",
                        "place": {"x_mm": 350.0, "y_mm": -210.0, "z_surface_mm": 0.0},
                    })
                    self.assertTrue(plan2["ok"], plan2.get("reason"))
                    app.twin_execute({"token": plan2["token"], "confirm": True, "estop_ok": True})
                    stopped = _wait_for_state(app, {"stopped", "error", "done"})
                    self.assertEqual(stopped["state"], "stopped")
                    self.assertNotIn("grip", events)
                finally:
                    app.close()

    def test_real_eye_in_hand_auto_home_and_fail_closed_and_toctou_epoch(self) -> None:
        from types import SimpleNamespace
        from unittest.mock import patch

        import robot_io
        import twin_obstacles
        import twin_planner

        robot_app = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            # 1) TOCTOU epoch rejection in twin_plan
            root_sim = _make_temp_root(tmp, camera_setup="eye_to_hand")
            app_sim = robot_app.App(root_sim, real=False)
            try:
                app_sim.twin_obstacles({"action": "toggle", "id": "obs_auto_1", "enabled": False})
                orig_plan_req = twin_planner.plan_request
                issued_holder = {"token": None}

                def racing_plan_request(*args, **kwargs):
                    res = orig_plan_req(*args, **kwargs)
                    issued_holder["token"] = res.get("token")
                    # Simulate concurrent obstacle mutation bumping _scene_epoch mid-plan
                    with app_sim.twin_state_lock:
                        app_sim._invalidate_vault_and_bump_epoch_unlocked()
                    return res

                with patch.object(twin_planner, "plan_request", side_effect=racing_plan_request):
                    with self.assertRaises(robot_app.Reply) as ctx:
                        app_sim.twin_plan({
                            "action": "pick_place",
                            "object_id": "sim_cyl_1",
                            "place": {"x_mm": 350.0, "y_mm": -210.0, "z_surface_mm": 0.0},
                        })
                    self.assertEqual(ctx.exception.status, 409)
                self.assertIsNotNone(issued_holder["token"])
                self.assertIsNone(app_sim.vault.peek(issued_holder["token"]))

                # Fail-closed when vault.consume returns None inside TwinRunner._run
                with app_sim.sim._lock:
                    app_sim.sim._objects = [
                        {**app_sim.sim._objects[0], "x_mm": 110.0, "y_mm": -210.0},
                        {**app_sim.sim._objects[1], "x_mm": 120.0, "y_mm": -360.0},
                    ]
                fc_plan = app_sim.twin_plan({
                    "action": "macro",
                    "loop_mode": "fixed_sequence",
                    "steps": [{
                        "action": "pick_place",
                        "object_id": "sim_cyl_1",
                        "pick_xy": [110.0, -210.0],
                        "place": {"x_mm": 350.0, "y_mm": -210.0, "z_surface_mm": 0.0},
                    }],
                    "repeat_count": 2,
                })
                self.assertTrue(fc_plan["ok"], fc_plan.get("reason"))
                orig_consume = app_sim._consume_token_checked_unlocked
                consume_calls = {"n": 0}

                def flaky_consume(tok):
                    consume_calls["n"] += 1
                    if consume_calls["n"] == 2:
                        return None
                    return orig_consume(tok)

                with patch.object(app_sim, "_consume_token_checked_unlocked", side_effect=flaky_consume):
                    app_sim.twin_execute({
                        "token": fc_plan["token"], "confirm": True, "estop_ok": True,
                        "loop_mode": "fixed_sequence", "repeat_count": 2,
                        "sim_respawn": True, "sim_auto_continue": True,
                    })
                    fc_status = _wait_for_state(app_sim, {"stopped", "error", "done"})
                    self.assertEqual(fc_status["state"], "stopped")
            finally:
                app_sim.close()

            # 2) eye_in_hand mid-loop auto-returns home before rescanning
            with tempfile.TemporaryDirectory() as tmp2:
                root_real = _make_temp_root(tmp2, camera_setup="eye_in_hand")
                limits = robot_io.load_limits(root_real / "config" / "robot.json")
                obj_1 = {
                    "id": "obj_1", "no": 1, "class": "원통", "score": 1.0,
                    "x_mm": 110.0, "y_mm": -210.0, "z_top_mm": 40.0,
                    "height_mm": 40.0, "long_mm": 40.0, "short_mm": 40.0,
                    "size_mm": 40.0, "yaw_deg": 0.0, "round": True, "target": False,
                }
                move_home_calls = {"n": 0}
                move_to_calls = []
                fake_robot = SimpleNamespace(
                    _pose=limits.home_pose,
                    _joints=limits.home_joints_deg,
                    tool_pose=lambda: fake_robot._pose,
                    joints_deg=lambda: fake_robot._joints,
                    close=lambda: None,
                    estop_released=lambda: True,
                    sees_safety=lambda: False,
                )
                fake_gripper = SimpleNamespace(grip=lambda: None, release=lambda: None, disconnect=lambda: None)

                def spy_move_to(robot, lim, pose, speed, xy_free=False):
                    move_to_calls.append(pose)
                    fake_robot._pose = robot_io.to_flange(lim, pose)
                    rv = __import__("twin_planner")._load_deps(CODE_ROOT)[0]
                    dh = rv.load_dh()
                    to_flange, _ = robot_app.pick_engine._flange_from_tip(rv, dh, not lim.practice, lim)
                    solved = rv.solve(dh, fake_robot._joints, rv.pose_matrix(rv.pose6(pose)) @ to_flange)
                    if solved is not None:
                        fake_robot._joints = tuple(float(v) for v in solved)

                def spy_move_home(robot, lim):
                    move_home_calls["n"] += 1
                    fake_robot._pose = lim.home_pose
                    fake_robot._joints = lim.home_joints_deg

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
                    move_home=spy_move_home,
                )
                fake_cam = SimpleNamespace(close=lambda: None, check=lambda reconnect=True: True)
                fake_mod = SimpleNamespace(
                FIND_BY_HEIGHT=False,
                CameraSession=lambda: fake_cam,
                STAGES=("촬영", "검출", "좌표변환", "모션+DO"),
            )
                with (
                    patch.object(robot_app, "_load", return_value=fake_mod),
                    patch.object(robot_app.App, "_failed_checks", return_value=""),
                    patch.object(robot_app.pick_engine, "load_robot_io", return_value=fake_rio),
                    patch.object(robot_app.pick_engine, "connect_gripper", return_value=fake_gripper),
                    patch.object(robot_app.pick_engine, "gripper_wait_s", return_value=0.0),
                    patch.object(twin_obstacles, "scan_real_scene", return_value={"objects": [dict(obj_1)], "auto_obstacles": [], "table_z_mm": 0.0}),
                ):
                    app_real = robot_app.App(root_real, real=True)
                    try:
                        app_real.twin_scan({})
                        plan = app_real.twin_plan({
                            "action": "macro",
                            "loop_mode": "fixed_sequence",
                            "steps": [{
                                "action": "pick_place",
                                "object_id": "obj_1",
                                "place": {"x_mm": 350.0, "y_mm": -210.0, "z_surface_mm": 0.0},
                            }],
                            "repeat_count": 2,
                        })
                        self.assertTrue(plan["ok"], plan.get("reason"))
                        app_real.twin_execute({
                            "token": plan["token"], "confirm": True, "estop_ok": True,
                            "loop_mode": "fixed_sequence", "repeat_count": 2, "rescan_each_loop": True,
                        })
                        final = _wait_for_state(app_real, {"paused_for_confirm", "done", "error", "stopped"})
                        self.assertNotEqual(final["state"], "error", final.get("error"))
                        # Returned home via collision-checked move_to waypoints (not blind move_home)
                        self.assertEqual(final["state"], "done", final.get("error"))
                        self.assertEqual(move_home_calls["n"], 0)
                        home_visits = [p for p in move_to_calls if abs(p.z_mm - 320.0) <= 1.0]
                        self.assertGreaterEqual(len(home_visits), 2)
                    finally:
                        app_real.close()

    def test_real_held_abort_start_pose_preflight_and_home_obstacle_guard(self) -> None:
        from types import SimpleNamespace
        from unittest.mock import patch

        import robot_io
        import twin_obstacles

        robot_app = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root_real = _make_temp_root(tmp, camera_setup="eye_in_hand")
            limits = robot_io.load_limits(root_real / "config" / "robot.json")
            obj_1 = {
                "id": "obj_1", "no": 1, "class": "원통", "score": 1.0,
                "x_mm": 110.0, "y_mm": -210.0, "z_top_mm": 40.0,
                "height_mm": 40.0, "long_mm": 40.0, "short_mm": 40.0,
                "size_mm": 40.0, "yaw_deg": 0.0, "round": True, "target": False,
            }
            events = []
            move_calls = []
            app_ref = {"app": None}
            abort_after_grip = {"armed": False}
            fake_robot = SimpleNamespace(
                _pose=limits.home_pose,
                _joints=limits.home_joints_deg,
                tool_pose=lambda: fake_robot._pose,
                joints_deg=lambda: fake_robot._joints,
                close=lambda: None,
                estop_released=lambda: True,
                sees_safety=lambda: False,
            )

            def spy_grip():
                events.append("grip")
                if abort_after_grip["armed"]:
                    app_ref["app"].twin_stop({})

            fake_gripper = SimpleNamespace(
                grip=spy_grip,
                release=lambda: events.append("release"),
                disconnect=lambda: None,
            )

            def spy_move_to(robot, lim, pose, speed, xy_free=False):
                move_calls.append(pose)
                fake_robot._pose = robot_io.to_flange(lim, pose)
                rv = __import__("twin_planner")._load_deps(CODE_ROOT)[0]
                dh = rv.load_dh()
                to_flange, _ = robot_app.pick_engine._flange_from_tip(rv, dh, not lim.practice, lim)
                solved = rv.solve(dh, fake_robot._joints, rv.pose_matrix(rv.pose6(pose)) @ to_flange)
                if solved is not None:
                    fake_robot._joints = tuple(float(v) for v in solved)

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
                move_home=lambda r, l: events.append("move_home"),
            )
            fake_cam = SimpleNamespace(close=lambda: None, check=lambda reconnect=True: True)
            fake_mod = SimpleNamespace(
                FIND_BY_HEIGHT=False,
                CameraSession=lambda: fake_cam,
                STAGES=("촬영", "검출", "좌표변환", "모션+DO"),
            )
            failed_state = {"val": ""}
            cam_err_state = {"val": ""}

            with (
                patch.object(robot_app, "_load", return_value=fake_mod),
                patch.object(robot_app.App, "_failed_checks", side_effect=lambda: failed_state["val"]),
                patch.object(robot_app.App, "_camera_before_motion", side_effect=lambda: cam_err_state["val"]),
                patch.object(robot_app.pick_engine, "load_robot_io", return_value=fake_rio),
                patch.object(robot_app.pick_engine, "connect_gripper", return_value=fake_gripper),
                patch.object(robot_app.pick_engine, "gripper_wait_s", return_value=0.0),
                patch.object(
                    twin_obstacles,
                    "scan_real_scene",
                    return_value={"objects": [dict(obj_1)], "auto_obstacles": [], "table_z_mm": 0.0},
                ),
            ):
                app = robot_app.App(root_real, real=True)
                app_ref["app"] = app
                try:
                    app.twin_scan({})

                    # 1) Abort after grip keeps _held_object_id, appends recovery guide, blocks next pick_place
                    abort_after_grip["armed"] = True
                    p1 = app.twin_plan({
                        "action": "pick_place",
                        "object_id": "obj_1",
                        "place": {"x_mm": 350.0, "y_mm": -210.0, "z_surface_mm": 0.0},
                    })
                    self.assertTrue(p1["ok"], p1.get("reason"))
                    app.twin_execute({"token": p1["token"], "confirm": True, "estop_ok": True})
                    st1 = _wait_for_state(app, {"stopped", "error", "done"})
                    self.assertEqual(st1["state"], "stopped")
                    self.assertEqual(st1["held_object_id"], "obj_1")
                    self.assertIn("펜던트로 안전 위치에서 그리퍼를 열어", st1["message"])

                    # Reset pose to home for next plan
                    fake_robot._pose = limits.home_pose
                    fake_robot._joints = limits.home_joints_deg
                    p2 = app.twin_plan({
                        "action": "pick_place",
                        "object_id": "obj_1",
                        "place": {"x_mm": 350.0, "y_mm": -210.0, "z_surface_mm": 0.0},
                    })
                    self.assertTrue(p2["ok"], p2.get("reason"))
                    with self.assertRaises(robot_app.Reply) as held_ctx:
                        app.twin_execute({"token": p2["token"], "confirm": True, "estop_ok": True})
                    self.assertEqual(held_ctx.exception.status, 409)

                    # Re-scan clears stale held state, invalidates p2, and re-planned pick_place runs release() before grip()
                    app.twin_scan({})
                    self.assertIsNone(app.twin_runner.status()["held_object_id"])
                    self.assertIsNone(app.vault.peek(p2["token"]))
                    p2b = app.twin_plan({
                        "action": "pick_place",
                        "object_id": "obj_1",
                        "place": {"x_mm": 350.0, "y_mm": -210.0, "z_surface_mm": 0.0},
                    })
                    self.assertTrue(p2b["ok"], p2b.get("reason"))
                    abort_after_grip["armed"] = False
                    events.clear()
                    move_calls.clear()
                    app.twin_execute({"token": p2b["token"], "confirm": True, "estop_ok": True})
                    st2 = _wait_for_state(app, {"done", "error", "stopped"})
                    self.assertEqual(st2["state"], "done", st2.get("error"))
                    self.assertIn("release", events)
                    self.assertLess(events.index("release"), events.index("grip"))

                    # 2) External robot move (> 5 deg) fails closed before any move_to
                    fake_robot._pose = limits.home_pose
                    fake_robot._joints = limits.home_joints_deg
                    p3 = app.twin_plan({
                        "action": "pick_place",
                        "object_id": "obj_1",
                        "place": {"x_mm": 350.0, "y_mm": -210.0, "z_surface_mm": 0.0},
                    })
                    self.assertTrue(p3["ok"], p3.get("reason"))
                    fake_robot._joints = (limits.home_joints_deg[0] + 10.0, *limits.home_joints_deg[1:])
                    move_calls.clear()
                    app.twin_execute({"token": p3["token"], "confirm": True, "estop_ok": True})
                    st3 = _wait_for_state(app, {"error", "done", "stopped"})
                    self.assertEqual(st3["state"], "error")
                    self.assertEqual(move_calls, [])

                    # 3) Failed readiness / camera check blocks start()
                    fake_robot._joints = limits.home_joints_deg
                    p4 = app.twin_plan({
                        "action": "pick_place",
                        "object_id": "obj_1",
                        "place": {"x_mm": 350.0, "y_mm": -210.0, "z_surface_mm": 0.0},
                    })
                    failed_state["val"] = "M6"
                    with self.assertRaises(robot_app.Reply) as chk_ctx:
                        app.twin_execute({"token": p4["token"], "confirm": True, "estop_ok": True})
                    self.assertEqual(chk_ctx.exception.status, 400)
                    failed_state["val"] = ""
                    cam_err_state["val"] = "카메라 연결 끊김"
                    with self.assertRaises(robot_app.Reply) as cam_ctx:
                        app.twin_execute({"token": p4["token"], "confirm": True, "estop_ok": True})
                    self.assertEqual(cam_ctx.exception.status, 400)
                    cam_err_state["val"] = ""

                    # 4) Engineer go_home invalidates twin vault tokens
                    self.assertIsNotNone(app.vault.peek(p4["token"]))
                    app.go_home({"confirm": True, "estop_ok": True})
                    self.assertIsNone(app.vault.peek(p4["token"]))

                    # 4b) Engineer execute invalidates twin vault tokens
                    p4b = app.twin_plan({
                        "action": "pick_place",
                        "object_id": "obj_1",
                        "place": {"x_mm": 350.0, "y_mm": -210.0, "z_surface_mm": 0.0},
                    })
                    self.assertIsNotNone(app.vault.peek(p4b["token"]))
                    with patch.object(
                        robot_app.pick_engine,
                        "execute",
                        return_value={"ok": False, "completed": False, "reason": "시뮬레이션 오류", "slot": {"name": "원통", "x_mm": 0.0, "y_mm": 0.0}},
                    ):
                        app.execute({"token": "eng_tok", "confirm": True, "estop_ok": True})
                    self.assertIsNone(app.vault.peek(p4b["token"]))

                    # 5) eye_in_hand mid-loop home detour pauses at paused_for_confirm
                    import threading
                    rv = __import__("twin_planner")._load_deps(CODE_ROOT)[0]
                    dh = rv.load_dh()
                    to_flange, _ = robot_app.pick_engine._flange_from_tip(rv, dh, not limits.practice, limits)
                    away_pose = robot_io.Pose(350.0, -210.0, 140.0, limits.tool_rotation_deg)
                    away_q = rv.solve(dh, limits.home_joints_deg, rv.pose_matrix(rv.pose6(away_pose)) @ to_flange)
                    fake_robot._pose = robot_io.to_flange(limits, away_pose)
                    fake_robot._joints = tuple(float(v) for v in away_q)
                    app.twin_obstacles({
                        "action": "upsert",
                        "obstacle": {
                            "id": "home_detour_wall",
                            "kind": "box",
                            "label": "홈 우회 벽",
                            "x_mm": 220.0,
                            "y_mm": -210.0,
                            "z_base_mm": 0.0,
                            "width_x_mm": 40.0,
                            "width_y_mm": 120.0,
                            "height_mm": 180.0,
                            "enabled": True,
                        },
                    })
                    events.clear()
                    detour_res = {"exc": None}

                    def run_read_loop():
                        try:
                            app.twin_runner._read_loop_scene(fake_rio, fake_robot, fake_gripper, limits, do_scan=True, loop_idx=2)
                        except BaseException as exc:
                            detour_res["exc"] = exc

                    app.twin_runner.reset_idle()
                    t = threading.Thread(target=run_read_loop, daemon=True)
                    t.start()
                    paused_home = _wait_for_state(app, {"paused_for_confirm", "error", "done"})
                    self.assertEqual(paused_home["state"], "paused_for_confirm", paused_home.get("error"))
                    self.assertEqual(paused_home["pending_confirm"]["plan"]["status"], "detour_proposed")
                    app.twin_stop({})
                    t.join(timeout=2.0)
                    self.assertIsNone(detour_res["exc"])
                    self.assertNotIn("move_home", events)

                    # 6) eye_in_hand mid-loop blocked home fails closed without calling move_home
                    app.twin_runner._finish("stopped")
                    app.twin_runner.reset_idle()
                    app.twin_obstacles({
                        "action": "upsert",
                        "obstacle": {
                            "id": "home_blocker",
                            "kind": "box",
                            "label": "홈 차단",
                            "x_mm": 220.0,
                            "y_mm": -240.0,
                            "z_base_mm": 0.0,
                            "width_x_mm": 60.0,
                            "width_y_mm": 520.0,
                            "height_mm": 350.0,
                            "enabled": True,
                        },
                    })
                    events.clear()
                    with self.assertRaises(RuntimeError):
                        app.twin_runner._read_loop_scene(fake_rio, fake_robot, fake_gripper, limits, do_scan=True, loop_idx=2)
                    self.assertNotIn("move_home", events)
                finally:
                    app.close()

    def test_sim_animate_paces_intermediate_frames_and_stops_immediately(self) -> None:
        import time
        from unittest.mock import patch

        robot_app = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp)
            app = robot_app.App(root, real=False)
            try:
                app.twin_obstacles({"action": "toggle", "id": "obs_auto_1", "enabled": False})
                plan = app.twin_plan({
                    "action": "pick_place",
                    "object_id": "sim_cyl_1",
                    "place": {"x_mm": 300.0, "y_mm": -180.0, "z_surface_mm": 0.0},
                })
                self.assertTrue(plan["ok"], plan.get("reason"))

                counts = {"wp": 0, "live": 0}
                orig_wp = app.sim.apply_waypoint
                orig_live = app.sim.set_live_joints
                app.sim.apply_waypoint = lambda *a, **kw: (counts.__setitem__("wp", counts["wp"] + 1), orig_wp(*a, **kw))[1]
                app.sim.set_live_joints = lambda *a, **kw: (counts.__setitem__("live", counts["live"] + 1), orig_live(*a, **kw))[1]

                with patch.multiple(
                    robot_app,
                    SIM_ANIMATE_SPEED_MM_S=800.0,
                    SIM_ANIMATE_TICK_S=0.05,
                    SIM_GRIPPER_PAUSE_S=0.01,
                ):
                    app.twin_execute({"token": plan["token"], "confirm": True, "estop_ok": True, "sim_animate": True})
                    final = _wait_for_state(app, {"done", "error", "stopped"}, timeout_s=15.0)
                self.assertEqual(final["state"], "done", final.get("error"))
                self.assertEqual(counts["wp"], len(plan["safe_path"]))
                self.assertGreater(counts["live"], len(plan["safe_path"]))
                self.assertIn("held_carry_dz_mm", final)

                # Mid-animation stop must abort in < 0.5 s (keep real unpatched pacing)
                plan2 = app.twin_plan({
                    "action": "pick_place",
                    "object_id": "sim_dice_1",
                    "place": {"x_mm": 320.0, "y_mm": -320.0, "z_surface_mm": 0.0},
                })
                self.assertTrue(plan2["ok"], plan2.get("reason"))
                app.twin_execute({"token": plan2["token"], "confirm": True, "estop_ok": True, "sim_animate": True})
                time.sleep(0.08)
                t0 = time.monotonic()
                app.twin_stop({})
                stopped = _wait_for_state(app, {"stopped", "done", "error"}, timeout_s=2.0)
                self.assertEqual(stopped["state"], "stopped")
                self.assertLess(time.monotonic() - t0, 0.5)

                # Default execute without sim_animate stays fast with 0 live frame steps
                counts["live"] = 0
                plan3 = app.twin_plan({"action": "home"})
                self.assertTrue(plan3["ok"], plan3.get("reason"))
                t1 = time.monotonic()
                app.twin_execute({"token": plan3["token"], "confirm": True, "estop_ok": True})
                fast = _wait_for_state(app, {"done", "error", "stopped"}, timeout_s=3.0)
                self.assertEqual(fast["state"], "done", fast.get("error"))
                self.assertEqual(counts["live"], 0)
                self.assertLess(time.monotonic() - t1, 0.5)
            finally:
                app.close()

    def test_split_path_joints_and_resume_sim_animate_preservation(self) -> None:
        from unittest.mock import patch

        robot_app = self._import_app()
        # Repeated XYZ waypoints: home -> pick_above -> pick -> pick_above -> place_above
        safe_path = [
            {"x_mm": 0.0, "y_mm": 0.0, "z_mm": 300.0},
            {"x_mm": 100.0, "y_mm": -180.0, "z_mm": 140.0},
            {"x_mm": 100.0, "y_mm": -180.0, "z_mm": 23.0},
            {"x_mm": 100.0, "y_mm": -180.0, "z_mm": 140.0},
            {"x_mm": 300.0, "y_mm": -180.0, "z_mm": 140.0},
        ]
        tips = [
            (0.0, 0.0, 300.0),
            (50.0, -90.0, 220.0),
            (100.0, -180.0, 140.0),
            (100.0, -180.0, 80.0),
            (100.0, -180.0, 23.0),
            (100.0, -180.0, 80.0),
            (100.0, -180.0, 140.0),
            (200.0, -180.0, 140.0),
            (300.0, -180.0, 140.0),
        ]
        joints = [[float(i)] * 6 for i in range(len(tips))]
        self.assertEqual(robot_app._split_path_joints_by_waypoints(safe_path, joints, tips), [0, 2, 4, 6, 8])
        self.assertEqual(robot_app._split_path_joints_by_waypoints(safe_path, [], []), [0, 0, 0, 0, 0])
        self.assertEqual(robot_app._split_path_joints_by_waypoints(safe_path, [[0.0] * 6], [(0.0, 0.0, 300.0)]), [0, 0, 0, 0, 0])

        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp)
            app = robot_app.App(root, real=False)
            try:
                app.twin_obstacles({"action": "toggle", "id": "obs_auto_1", "enabled": False})
                with app.sim._lock:
                    app.sim._objects = [
                        {**app.sim._objects[0], "x_mm": 100.0, "y_mm": -180.0},
                        {**app.sim._objects[1], "x_mm": 100.0, "y_mm": -305.0},
                        {**app.sim._objects[2], "x_mm": 100.0, "y_mm": -430.0},
                    ]
                counts = {"live": 0}
                orig_live = app.sim.set_live_joints
                app.sim.set_live_joints = lambda *a, **kw: (counts.__setitem__("live", counts["live"] + 1), orig_live(*a, **kw))[1]

                plan = app.twin_plan({
                    "action": "macro",
                    "loop_mode": "auto_remaining",
                    "place": {"x_mm": 360.0, "y_mm": -240.0, "z_surface_mm": 0.0},
                })
                self.assertTrue(plan["ok"], plan.get("reason"))
                with patch.multiple(
                    robot_app,
                    SIM_ANIMATE_SPEED_MM_S=800.0,
                    SIM_ANIMATE_TICK_S=0.05,
                    SIM_GRIPPER_PAUSE_S=0.01,
                ):
                    app.twin_execute({
                        "token": plan["token"],
                        "confirm": True,
                        "estop_ok": True,
                        "loop_mode": "auto_remaining",
                        "sim_auto_continue": False,
                        "sim_animate": True,
                    })
                    paused1 = _wait_for_state(app, {"paused_for_confirm", "error", "done"}, timeout_s=15.0)
                    self.assertEqual(paused1["state"], "paused_for_confirm", paused1.get("error"))
                    self.assertGreater(counts["live"], 0)

                    # Resume WITHOUT sim_animate preserves True
                    counts["live"] = 0
                    app.twin_resume({
                        "token": paused1["pending_confirm"]["token"],
                        "confirm": True,
                        "estop_ok": True,
                    })
                    paused2 = _wait_for_state(app, {"paused_for_confirm", "error", "done"}, timeout_s=15.0)
                    self.assertEqual(paused2["state"], "paused_for_confirm", paused2.get("error"))
                    self.assertGreater(counts["live"], 0)

                    # Resume WITH sim_animate=False switches to fast path
                    counts["live"] = 0
                    app.twin_resume({
                        "token": paused2["pending_confirm"]["token"],
                        "confirm": True,
                        "estop_ok": True,
                        "sim_animate": False,
                    })
                    done = _wait_for_state(app, {"done", "error", "stopped"}, timeout_s=15.0)
                    self.assertEqual(done["state"], "done", done.get("error"))
                    self.assertEqual(counts["live"], 0)
            finally:
                app.close()


class TestJogAndIkReachApi(unittest.TestCase):
    def _import_app(self):
        import importlib

        return importlib.import_module("app")

    def test_twin_includes_ik_reach_map_and_flange_pose(self) -> None:
        robot_app = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp)
            app = robot_app.App(root, real=False)
            try:
                snap = app.sim.snapshot()
                self.assertEqual(
                    set(snap.keys()),
                    {
                        "current_joints", "current_pose", "gripper_open", "held_object_id",
                        "objects", "auto_obstacles", "table_z_mm", "camera",
                    },
                )
                reply = app.twin({})
                self.assertTrue(reply["ok"])
                self.assertIn("ik_reach_map", reply)
                rmap = reply["ik_reach_map"]
                self.assertEqual(len(rmap["reachable"]), rmap["cols"] * rmap["rows"])
                self.assertIn("current_flange_pose", reply)
                self.assertEqual(len(reply["current_flange_pose"]), 6)
                self.assertGreater(reply["tool_offset_mm"], 0.0)
                st = app.twin_run_status({})
                self.assertIn("current_flange_pose", st)
                self.assertEqual(len(st["current_flange_pose"]), 6)
            finally:
                app.close()

    def test_sim_jog_flange_delta_and_absolute_updates_sim(self) -> None:
        import numpy as np
        import twin_planner as tp

        robot_app = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp)
            app = robot_app.App(root, real=False)
            try:
                # Move sim to an interior reachable pose first
                rv, rio, _, _, pe = tp._load_deps(CODE_ROOT)
                dh = rv.load_dh()
                to_flange, _ = pe._flange_from_tip(rv, dh, False, app.sim.limits)
                start_pose = rio.Pose(180.0, -260.0, 140.0, app.sim.limits.tool_rotation_deg)
                q0 = rv.solve(dh, np.asarray(app.sim.limits.home_joints_deg, dtype=float), rv.pose_matrix(rv.pose6(start_pose)) @ to_flange)
                self.assertIsNotNone(q0)
                app.sim.set_live_joints(q0.tolist())
                before_flange = app.sim.flange_pose_from_joints(q0.tolist())

                res = app.twin_jog({"mode": "flange", "delta": {"axis": "x", "step": 20.0}})
                self.assertTrue(res["ok"], res)
                self.assertTrue(res["applied"])
                self.assertGreaterEqual(len(res["path_joints"]), 2)
                self.assertAlmostEqual(res["current_flange_pose"][0], before_flange[0] + 20.0, delta=0.5)

                abs_target = list(res["current_flange_pose"])
                abs_target[1] += 15.0
                res2 = app.twin_jog({"mode": "flange", "target": abs_target})
                self.assertTrue(res2["ok"], res2)
                self.assertAlmostEqual(res2["current_flange_pose"][1], abs_target[1], delta=0.5)
            finally:
                app.close()

    def test_sim_jog_joint_and_collision_rejection(self) -> None:
        import numpy as np
        import twin_planner as tp

        robot_app = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp)
            app = robot_app.App(root, real=False)
            try:
                rv, rio, _, _, pe = tp._load_deps(CODE_ROOT)
                dh = rv.load_dh()
                to_flange, _ = pe._flange_from_tip(rv, dh, False, app.sim.limits)
                start_pose = rio.Pose(200.0, -260.0, 140.0, app.sim.limits.tool_rotation_deg)
                q0 = rv.solve(dh, np.asarray(app.sim.limits.home_joints_deg, dtype=float), rv.pose_matrix(rv.pose6(start_pose)) @ to_flange)
                app.sim.set_live_joints(q0.tolist())

                ok_res = app.twin_jog({"mode": "joint", "delta": {"axis": "j1", "step": 3.0}})
                self.assertTrue(ok_res["ok"], ok_res)
                self.assertAlmostEqual(ok_res["current_joints"][0], float(q0[0]) + 3.0, delta=0.1)

                # Dip below table z_min_mm -> rejected and joints unchanged
                low_pose = rio.Pose(200.0, -260.0, -5.0, app.sim.limits.tool_rotation_deg)
                q_low = rv.solve(dh, np.asarray(ok_res["current_joints"], dtype=float), rv.pose_matrix(rv.pose6(low_pose)) @ to_flange)
                before_q = list(app.sim.snapshot()["current_joints"])
                bad_res = app.twin_jog({"mode": "joint", "target": q_low.tolist()})
                self.assertFalse(bad_res["ok"])
                self.assertEqual(app.sim.snapshot()["current_joints"], before_q)
            finally:
                app.close()

    def test_sim_jog_gripper_open_close(self) -> None:
        robot_app = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp)
            app = robot_app.App(root, real=False)
            try:
                r1 = app.twin_jog({"mode": "gripper", "action": "close"})
                self.assertTrue(r1["ok"], r1)
                self.assertFalse(r1["gripper_open"])
                self.assertFalse(app.sim.snapshot()["gripper_open"])

                r2 = app.twin_jog({"mode": "gripper", "action": "open"})
                self.assertTrue(r2["ok"], r2)
                self.assertTrue(r2["gripper_open"])
                self.assertTrue(app.sim.snapshot()["gripper_open"])
            finally:
                app.close()

    def test_real_jog_never_moves_hardware_and_resolves_delta_from_live_read(self) -> None:
        from unittest.mock import MagicMock, patch
        import numpy as np
        import twin_planner as tp

        robot_app = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            root = _make_temp_root(tmp)
            app = robot_app.App(root, real=False)
            try:
                app.real = True
                app.sim = None
                limits = _load_limits()
                rv, rio, _, _, pe = tp._load_deps(CODE_ROOT)
                dh = rv.load_dh()
                to_flange, _ = pe._flange_from_tip(rv, dh, True, limits)
                live_tip = rio.Pose(200.0, -240.0, 140.0, limits.tool_rotation_deg)
                live_q = rv.solve(dh, np.asarray(limits.home_joints_deg, dtype=float), rv.pose_matrix(rv.pose6(live_tip)) @ to_flange)
                live_flange_vals = tp.flange_pose_from_joints(CODE_ROOT, live_q.tolist())
                live_flange = rio.Pose(live_flange_vals[0], live_flange_vals[1], live_flange_vals[2], tuple(live_flange_vals[3:6]))

                fake_rio = MagicMock(wraps=rio)
                fake_rio.read_now = MagicMock(return_value=(live_flange, tuple(live_q.tolist())))
                fake_rio.start_move = MagicMock(side_effect=AssertionError("real jog must never move hardware"))

                with patch.object(app, "_robot", return_value=(fake_rio, limits)):
                    with self.assertRaises(robot_app.Reply) as ctx:
                        app.twin_jog({"mode": "gripper", "action": "close"})
                    self.assertEqual(ctx.exception.status, 400)

                    res = app.twin_jog({"mode": "flange", "delta": {"axis": "x", "step": 10.0}})
                    self.assertTrue(res["ok"], res)
                    self.assertTrue(res["requires_confirm"])
                    self.assertIn("plan", res)
                    self.assertIn("target", res)
                    self.assertEqual(res["collision"], False)
                    self.assertEqual(res["colliding_obstacles"], [])
                    self.assertTrue(res["plan"]["ok"])
                    self.assertTrue(bool(res["plan"]["token"]))
                    end_wp = res["plan"]["safe_path"][-1]
                    self.assertAlmostEqual(end_wp["x_mm"], live_tip.x_mm + 10.0, delta=1.0)
                    self.assertAlmostEqual(res["target"]["x_mm"], live_tip.x_mm + 10.0, delta=1.0)
                    fake_rio.start_move.assert_not_called()

                    # Blocked real-mode jog must hoist collision metadata and keep live joints/flange pose
                    app.twin_obstacles({
                        "action": "upsert",
                        "obstacle": {
                            "id": "obs_real_block",
                            "kind": "box",
                            "label": "실장비 차단벽",
                            "x_mm": live_tip.x_mm + 20.0,
                            "y_mm": live_tip.y_mm,
                            "z_base_mm": 0.0,
                            "width_x_mm": 80.0,
                            "width_y_mm": 120.0,
                            "height_mm": 220.0,
                            "yaw_deg": 0.0,
                            "enabled": True,
                        },
                    })
                    blocked = app.twin_jog({"mode": "flange", "delta": {"axis": "x", "step": 20.0}})
                    self.assertFalse(blocked["ok"])
                    self.assertTrue(blocked["requires_confirm"])
                    self.assertTrue(blocked["collision"])
                    self.assertIn("obs_real_block", blocked["colliding_obstacles"])
                    self.assertIsNotNone(blocked["collision_point"])
                    self.assertEqual(len(blocked["current_joints"]), 6)
                    self.assertEqual(len(blocked["current_flange_pose"]), 6)
                    fake_rio.start_move.assert_not_called()
            finally:
                app.close()

    def test_real_twin_nonblocking_watch_pose(self) -> None:
        from unittest.mock import MagicMock, patch
        import numpy as np
        import twin_planner as tp

        robot_app = self._import_app()
        with tempfile.TemporaryDirectory() as tmp:
            import shutil

            root = _make_temp_root(tmp)
            shutil.copy2(CODE_ROOT / "robot" / "2_to_base.py", root / "robot" / "2_to_base.py")
            app = robot_app.App(root, real=False)
            try:
                app.real = True
                app.sim = None
                limits = _load_limits()
                rv, rio, _, _, pe = tp._load_deps(CODE_ROOT)
                dh = rv.load_dh()
                to_flange, _ = pe._flange_from_tip(rv, dh, True, limits)
                live_tip = rio.Pose(210.0, -250.0, 150.0, limits.tool_rotation_deg)
                live_q = rv.solve(dh, np.asarray(limits.home_joints_deg, dtype=float), rv.pose_matrix(rv.pose6(live_tip)) @ to_flange)

                # With watch=None, GET /api/twin never opens a socket and still returns ik_reach_map + current_flange_pose
                with patch.object(app, "_robot", return_value=(rio, limits)):
                    r_no_watch = app.twin({})
                    self.assertTrue(r_no_watch["ok"])
                    self.assertIn("ik_reach_map", r_no_watch)
                    self.assertEqual(len(r_no_watch["current_flange_pose"]), 6)

                    # With watch present, non-blockingly reads live joints/flange pose
                    joint_payload = dict(zip(rio.JOINT_NAMES, [float(v) for v in live_q]))
                    fake_watch = MagicMock()
                    fake_watch.status = MagicMock(side_effect=lambda key: (
                        joint_payload if "joint" in key else {}
                    ))
                    app.watch = fake_watch
                    r_watch = app.twin({})
                    self.assertTrue(r_watch["ok"])
                    self.assertAlmostEqual(r_watch["current_joints"][0], float(live_q[0]), delta=0.1)
                    expected_flange = tp.flange_pose_from_joints(CODE_ROOT, live_q.tolist())
                    self.assertAlmostEqual(r_watch["current_flange_pose"][0], expected_flange[0], delta=0.2)
                    app.watch = None
            finally:
                app.close()


if __name__ == "__main__":
    unittest.main()
