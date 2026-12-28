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


if __name__ == "__main__":
    unittest.main()
