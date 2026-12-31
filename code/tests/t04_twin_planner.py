"""Unit tests for D9 full-body collision checker, surface-aware placement, and detour planner."""

import sys
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parent.parent / folder) for folder in ("", "camera", "robot", "twin", "tools")]

import math
import unittest
from pathlib import Path

import numpy as np


CODE_ROOT = Path(__file__).resolve().parent.parent  # code/


def _load_env():
    import pick_engine
    import robot_io
    import robot_view

    limits = robot_io.load_limits(CODE_ROOT / "config" / "robot.json")
    dh = robot_view.load_dh()
    real = not limits.practice
    to_flange, home_joints = pick_engine._flange_from_tip(robot_view, dh, real, limits)
    gripper, err = pick_engine.gripper_shape(CODE_ROOT, real, limits)
    assert gripper is not None, f"gripper_shape failed: {err}"
    home_tip_mat = robot_view.link_frames(dh, home_joints)[6] @ np.linalg.inv(to_flange)
    home_xyz_rot = robot_view.matrix_pose(home_tip_mat)
    # Clamp tiny floating-point overshoot against workspace z upper bound
    z_hi = limits.workspace_mm[2][1]
    home_z = min(z_hi, float(home_xyz_rot[2]))
    home_pose = robot_io.Pose(
        float(home_xyz_rot[0]),
        float(home_xyz_rot[1]),
        home_z,
        tuple(float(a) for a in home_xyz_rot[3:6]),
    )
    return robot_io, robot_view, limits, dh, to_flange, home_joints, home_pose, gripper


def _make_cylinder(obj_id: str, x_mm: float, y_mm: float, height_mm: float = 40.0, diam_mm: float = 40.0, z_base_mm: float = 0.0) -> dict:
    return {
        "id": obj_id,
        "no": int(obj_id.split("_")[-1]) if obj_id.split("_")[-1].isdigit() else 1,
        "class": "원통",
        "score": 1.0,
        "x_mm": float(x_mm),
        "y_mm": float(y_mm),
        "z_top_mm": float(z_base_mm + height_mm),
        "height_mm": float(height_mm),
        "long_mm": float(diam_mm),
        "short_mm": float(diam_mm),
        "size_mm": float(diam_mm),
        "yaw_deg": 0.0,
        "round": True,
        "target": False,
    }


def _make_obs(
    obs_id: str,
    x_mm: float,
    y_mm: float,
    wx: float,
    wy: float,
    h: float,
    *,
    kind: str = "box",
    z_base_mm: float = 0.0,
    yaw_deg: float = 0.0,
    enabled: bool = True,
) -> dict:
    return {
        "id": obs_id,
        "source": "manual",
        "kind": kind,
        "label": obs_id,
        "x_mm": float(x_mm),
        "y_mm": float(y_mm),
        "z_base_mm": float(z_base_mm),
        "width_x_mm": float(wx),
        "width_y_mm": float(wy),
        "height_mm": float(h),
        "yaw_deg": float(yaw_deg),
        "enabled": enabled,
    }


def _solve_pose(robot_view, dh, to_flange, seed, pose):
    q = robot_view.solve(dh, seed, robot_view.pose_matrix(robot_view.pose6(pose)) @ to_flange)
    assert q is not None, f"IK failed for test pose {pose}"
    return q.tolist()


def _assert_inside_workspace(testcase: unittest.TestCase, limits, waypoints: list[dict]) -> None:
    (x_lo, x_hi), (y_lo, y_hi), (z_lo, z_hi) = limits.workspace_mm
    for wp in waypoints:
        testcase.assertGreaterEqual(wp["x_mm"], x_lo - 1e-6, f"x below min: {wp}")
        testcase.assertLessEqual(wp["x_mm"], x_hi + 1e-6, f"x above max: {wp}")
        testcase.assertGreaterEqual(wp["y_mm"], y_lo - 1e-6, f"y below min: {wp}")
        testcase.assertLessEqual(wp["y_mm"], y_hi + 1e-6, f"y above max: {wp}")
        testcase.assertGreaterEqual(wp["z_mm"], limits.z_min_mm - 1e-6, f"z below z_min: {wp}")
        testcase.assertGreaterEqual(wp["z_mm"], z_lo - 1e-6, f"z below ws min: {wp}")
        testcase.assertLessEqual(wp["z_mm"], z_hi + 1e-6, f"z above ws max: {wp}")
        testcase.assertGreater(wp["speed_mm_s"], 0.0)
        testcase.assertLessEqual(wp["speed_mm_s"], limits.speed_max_mm_s + 1e-6)


def _assert_joints_continuous(testcase: unittest.TestCase, jump_deg: float, joints_seq: list[list[float]]) -> None:
    for prev, curr in zip(joints_seq, joints_seq[1:]):
        diff = float(np.max(np.abs(np.asarray(curr) - np.asarray(prev))))
        testcase.assertLessEqual(diff, jump_deg + 1e-6, f"Joint jump {diff:.2f} > {jump_deg}")


class TestTwinPlanner(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        (
            cls.robot_io,
            cls.robot_view,
            cls.limits,
            cls.dh,
            cls.to_flange,
            cls.home_joints,
            cls.home_pose,
            cls.gripper,
        ) = _load_env()

    def test_geometry_box_cylinder_rotation_and_capsule(self) -> None:
        import twin_planner as tp

        box = _make_obs("b1", 200.0, -250.0, 100.0, 20.0, 80.0, yaw_deg=90.0)
        # Rotated 90 deg -> long axis lies along Y ([-300, -200]), short along X ([190, 210])
        pts = np.array([
            [200.0, -250.0, 40.0],  # inside center -> 0
            [200.0, -310.0, 40.0],  # 10 mm past -Y end
            [225.0, -250.0, 40.0],  # 15 mm past +X side
            [200.0, -250.0, 100.0], # 20 mm above top
        ])
        d_box = tp.point_obstacle_distance(pts, box)
        np.testing.assert_allclose(d_box, [0.0, 10.0, 15.0, 20.0], atol=1e-6)

        cyl = _make_obs("c1", 200.0, -250.0, 60.0, 60.0, 50.0, kind="cylinder")
        pts_c = np.array([
            [200.0, -250.0, 25.0],
            [240.0, -250.0, 25.0],  # 10 mm outside radius 30
            [200.0, -250.0, 70.0],  # 20 mm above top
        ])
        d_cyl = tp.point_obstacle_distance(pts_c, cyl)
        np.testing.assert_allclose(d_cyl, [0.0, 10.0, 20.0], atol=1e-6)

        # Diagonal segment cutting across rotated box corner must hit even with small radius
        self.assertTrue(tp.segment_hits_obstacle(
            np.array([150.0, -250.0, 40.0]),
            np.array([250.0, -250.0, 40.0]),
            radius_mm=5.0,
            obs=box,
            margin_mm=5.0,
        ))
        self.assertFalse(tp.segment_hits_obstacle(
            np.array([240.0, -320.0, 40.0]),
            np.array([240.0, -180.0, 40.0]),
            radius_mm=10.0,
            obs=box,
            margin_mm=15.0,
        ))
        self.assertTrue(tp.segment_hits_obstacle(
            np.array([150.0, -230.0, 25.0]),
            np.array([250.0, -230.0, 25.0]),
            radius_mm=5.0,
            obs=cyl,
            margin_mm=10.0,
        ))
        self.assertFalse(tp.segment_hits_obstacle(
            np.array([150.0, -180.0, 25.0]),
            np.array([250.0, -180.0, 25.0]),
            radius_mm=10.0,
            obs=cyl,
            margin_mm=15.0,
        ))

    def test_check_jaw_clearance_blocks_adjacent_obstacle(self) -> None:
        import twin_planner as tp

        obs = _make_obs("adj", 220.0, -200.0, 20.0, 20.0, 50.0)
        # Jaw 0 pointing +X (0 deg) lands around x = 160 + [55.95..63.95] = [215.95..223.95]
        reason = tp.check_jaw_clearance((160.0, -200.0), 23.0, 0.0, self.gripper, [obs])
        self.assertTrue(reason)
        self.assertIn("adj", reason)

        far_obs = _make_obs("far", 350.0, -200.0, 20.0, 20.0, 50.0)
        self.assertEqual(tp.check_jaw_clearance((160.0, -200.0), 23.0, 0.0, self.gripper, [far_obs]), "")

    def test_direct_clear_pick_place_on_floor(self) -> None:
        import twin_planner as tp

        obj1 = _make_cylinder("obj_1", 160.0, -200.0, height_mm=40.0, diam_mm=40.0)
        vault = tp.PlanVault()
        res = tp.plan_request(
            {
                "action": "pick_place",
                "object_id": "obj_1",
                "place": {"x_mm": 300.0, "y_mm": -340.0, "z_surface_mm": 0.0, "landing_obstacle_id": None},
            },
            root=CODE_ROOT,
            limits=self.limits,
            gripper=self.gripper,
            current_pose=self.home_pose,
            current_joints=self.home_joints.tolist(),
            objects=[obj1],
            obstacles=[],
            table_z_mm=0.0,
            vault=vault,
        )
        self.assertTrue(res["ok"], res)
        self.assertEqual(res["status"], "clear")
        self.assertIs(res["collision"], False)
        self.assertEqual(res["colliding_obstacles"], [])
        self.assertIsNone(res["detour_midpoint"])
        self.assertTrue(res["token"])
        self.assertGreater(res["estimated_s"], 0.0)
        _assert_inside_workspace(self, self.limits, res["safe_path"])
        _assert_joints_continuous(self, self.robot_view.JUMP_DEG, res["path_joints"])

        # Verify surface-aware release Z == 0 + 40 - 17 == 23.0 and vertical approach/descend/retreat
        close_wps = [wp for wp in res["safe_path"] if wp["gripper_action"] == "close"]
        open_wps = [wp for wp in res["safe_path"] if wp["gripper_action"] == "open"]
        self.assertEqual(len(close_wps), 1)
        self.assertEqual(len(open_wps), 1)
        self.assertAlmostEqual(close_wps[0]["z_mm"], 23.0, places=2)
        self.assertAlmostEqual(open_wps[0]["z_mm"], 23.0, places=2)
        self.assertAlmostEqual(res["step_results"][0]["place_z_mm"], 23.0, places=2)

        # Check vertical pick approach -> descend -> retreat & place approach -> descend -> retreat
        idx_close = res["safe_path"].index(close_wps[0])
        idx_open = res["safe_path"].index(open_wps[0])
        for neighbor in (idx_close - 1, idx_close + 1):
            wp = res["safe_path"][neighbor]
            self.assertAlmostEqual(wp["x_mm"], 160.0, places=1)
            self.assertAlmostEqual(wp["y_mm"], -200.0, places=1)
            self.assertGreater(wp["z_mm"], close_wps[0]["z_mm"])
        for neighbor in (idx_open - 1, idx_open + 1):
            wp = res["safe_path"][neighbor]
            self.assertAlmostEqual(wp["x_mm"], 300.0, places=1)
            self.assertAlmostEqual(wp["y_mm"], -340.0, places=1)
            self.assertGreater(wp["z_mm"], open_wps[0]["z_mm"])

    def test_short_obstacle_prefers_over_or_safe_detour(self) -> None:
        import twin_planner as tp

        # Wide low barrier (70 mm tall) perpendicular to transit -> over-the-top is shorter than going around
        obs = _make_obs("obs_short", 230.0, -270.0, 220.0, 50.0, 70.0, yaw_deg=45.0)
        obj1 = _make_cylinder("obj_1", 160.0, -200.0, height_mm=40.0, diam_mm=40.0)
        held = {**obj1, "grip_depth_mm": 17.0}

        # Direct low transit at Z=85 hits the 70 mm tall obstacle (held bottom Z=62 < 70 + 15)
        start_pose = self.robot_io.Pose(160.0, -200.0, 85.0, self.limits.tool_rotation_deg)
        end_pose = self.robot_io.Pose(300.0, -340.0, 85.0, self.limits.tool_rotation_deg)
        start_q = _solve_pose(self.robot_view, self.dh, self.to_flange, self.home_joints, start_pose)
        transit = tp.plan_transit(
            self.dh,
            self.to_flange,
            self.limits,
            start_pose,
            end_pose,
            start_q,
            [obs],
            gripper=self.gripper,
            held_obj=held,
        )
        self.assertEqual(transit["status"], "detour_proposed", transit)
        self.assertIs(transit["collision"], True)
        self.assertIn("obs_short", transit["colliding_obstacles"])
        self.assertEqual(transit["detour_type"], "over")
        self.assertNotEqual(transit["direct_waypoints"], transit["safe_waypoints"])
        _assert_joints_continuous(self, self.robot_view.JUMP_DEG, transit["joints_seq"])

        # Validate every leg of safe_waypoints against workspace and full-body collision
        q_cur = start_q
        for p0, p1 in zip(transit["safe_waypoints"], transit["safe_waypoints"][1:]):
            chk = tp.check_linear_segment(
                self.dh,
                self.to_flange,
                self.limits,
                p0,
                p1,
                q_cur,
                [obs],
                gripper=self.gripper,
                held_obj=held,
            )
            self.assertTrue(chk["ok"], chk)
            q_cur = chk["end_joints"]

        # Also check plan_request pick_place with a 115 mm obstacle (hits travel_z=140 transit,
        # while pick (140, -180) and place (320, -360) remain clear of open gripper radius + margin = 79 mm)
        obj_far_pick = _make_cylinder("obj_1", 140.0, -180.0, height_mm=40.0, diam_mm=40.0)
        obs_115 = _make_obs("obs_mid", 230.0, -270.0, 50.0, 50.0, 115.0)
        vault = tp.PlanVault()
        res = tp.plan_request(
            {
                "action": "pick_place",
                "object_id": "obj_1",
                "place": {"x_mm": 320.0, "y_mm": -360.0, "z_surface_mm": 0.0},
            },
            root=CODE_ROOT,
            limits=self.limits,
            gripper=self.gripper,
            current_pose=self.home_pose,
            current_joints=self.home_joints.tolist(),
            objects=[obj_far_pick],
            obstacles=[obs_115],
            table_z_mm=0.0,
            vault=vault,
        )
        self.assertTrue(res["ok"], res)
        self.assertEqual(res["status"], "detour_proposed")
        self.assertIs(res["collision"], True)
        self.assertIn("obs_mid", res["colliding_obstacles"])
        self.assertNotEqual(res["direct_path"], res["safe_path"])
        self.assertIsNotNone(res["detour_midpoint"])
        self.assertTrue(res["token"])
        _assert_inside_workspace(self, self.limits, res["safe_path"])
        _assert_joints_continuous(self, self.robot_view.JUMP_DEG, res["path_joints"])

    def test_tall_obstacle_uses_xy_detour_inside_workspace(self) -> None:
        import twin_planner as tp

        obs_tall = _make_obs("obs_tall", 240.0, -220.0, 50.0, 50.0, 240.0)
        start_pose = self.robot_io.Pose(150.0, -220.0, 140.0, self.limits.tool_rotation_deg)
        start_q = _solve_pose(self.robot_view, self.dh, self.to_flange, self.home_joints, start_pose)
        obj1 = _make_cylinder("obj_1", 150.0, -220.0, height_mm=40.0, diam_mm=40.0)
        held = {**obj1, "grip_depth_mm": 17.0}

        vault = tp.PlanVault()
        res = tp.plan_request(
            {
                "action": "direct_move",
                "target": {"x_mm": 330.0, "y_mm": -220.0, "z_mm": 140.0},
                "held_obj": held,
            },
            root=CODE_ROOT,
            limits=self.limits,
            gripper=self.gripper,
            current_pose=start_pose,
            current_joints=start_q,
            objects=[],
            obstacles=[obs_tall],
            table_z_mm=0.0,
            vault=vault,
        )
        self.assertTrue(res["ok"], res)
        self.assertEqual(res["status"], "detour_proposed")
        self.assertIs(res["collision"], True)
        self.assertIn("obs_tall", res["colliding_obstacles"])
        self.assertIn(res["detour_type"], ("xy_astar", "3d_astar"))
        self.assertIsNotNone(res["detour_midpoint"])
        self.assertTrue(res["token"])
        _assert_inside_workspace(self, self.limits, res["safe_path"])
        _assert_joints_continuous(self, self.robot_view.JUMP_DEG, res["path_joints"])

        # Confirm every segment of safe_path passes full-body link + gripper collision check
        q_cur = start_q
        for w0, w1 in zip(res["safe_path"], res["safe_path"][1:]):
            p0 = self.robot_io.Pose(w0["x_mm"], w0["y_mm"], w0["z_mm"], (w0["rx_deg"], w0["ry_deg"], w0["rz_deg"]))
            p1 = self.robot_io.Pose(w1["x_mm"], w1["y_mm"], w1["z_mm"], (w1["rx_deg"], w1["ry_deg"], w1["rz_deg"]))
            chk = tp.check_linear_segment(
                self.dh,
                self.to_flange,
                self.limits,
                p0,
                p1,
                q_cur,
                [obs_tall],
                gripper=self.gripper,
                held_obj=held,
            )
            self.assertTrue(chk["ok"], chk)
            q_cur = chk["end_joints"]

    def test_outer_boundary_obstacle_projects_into_workspace_without_leaving_cage(self) -> None:
        import twin_planner as tp

        # Centered 15 mm outside workspace X max (450): left face sits at x = 445 mm
        outer_obs = _make_obs("obs_outer", 465.0, -220.0, 40.0, 40.0, 200.0)
        start_pose = self.robot_io.Pose(410.0, -120.0, 140.0, self.limits.tool_rotation_deg)
        start_q = _solve_pose(self.robot_view, self.dh, self.to_flange, self.home_joints, start_pose)
        held = {**_make_cylinder("obj_1", 410.0, -120.0, height_mm=40.0, diam_mm=40.0), "grip_depth_mm": 17.0}

        vault = tp.PlanVault()
        res = tp.plan_request(
            {
                "action": "direct_move",
                "target": {"x_mm": 410.0, "y_mm": -320.0, "z_mm": 140.0},
                "held_obj": held,
            },
            root=CODE_ROOT,
            limits=self.limits,
            gripper=self.gripper,
            current_pose=start_pose,
            current_joints=start_q,
            objects=[],
            obstacles=[outer_obs],
            table_z_mm=0.0,
            vault=vault,
        )
        self.assertTrue(res["ok"], res)
        self.assertEqual(res["status"], "detour_proposed")
        self.assertIs(res["collision"], True)
        self.assertIn("obs_outer", res["colliding_obstacles"])
        self.assertTrue(any(wp["x_mm"] < 410.0 for wp in res["safe_path"]))
        _assert_inside_workspace(self, self.limits, res["safe_path"])
        _assert_joints_continuous(self, self.robot_view.JUMP_DEG, res["path_joints"])

        q_cur = start_q
        for w0, w1 in zip(res["safe_path"], res["safe_path"][1:]):
            p0 = self.robot_io.Pose(w0["x_mm"], w0["y_mm"], w0["z_mm"], (w0["rx_deg"], w0["ry_deg"], w0["rz_deg"]))
            p1 = self.robot_io.Pose(w1["x_mm"], w1["y_mm"], w1["z_mm"], (w1["rx_deg"], w1["ry_deg"], w1["rz_deg"]))
            chk = tp.check_linear_segment(
                self.dh,
                self.to_flange,
                self.limits,
                p0,
                p1,
                q_cur,
                [outer_obs],
                gripper=self.gripper,
                held_obj=held,
            )
            self.assertTrue(chk["ok"], chk)
            q_cur = chk["end_joints"]

    def test_obstacle_top_landing_valid_and_narrow_or_too_tall_blocked(self) -> None:
        import twin_planner as tp

        # Pick well clear of the 120x120 platform centered at (200, -220) (open gripper radius + margin = 79 mm)
        obj1 = _make_cylinder("obj_1", 100.0, -360.0, height_mm=40.0, diam_mm=40.0)
        vault = tp.PlanVault()

        # 1) Valid wide platform (120 x 120 x H 50 mm)
        wide_plat = _make_obs("plat_ok", 200.0, -220.0, 120.0, 120.0, 50.0)
        res_ok = tp.plan_request(
            {
                "action": "pick_place",
                "object_id": "obj_1",
                "place": {"x_mm": 200.0, "y_mm": -220.0, "z_surface_mm": 50.0, "landing_obstacle_id": "plat_ok"},
            },
            root=CODE_ROOT,
            limits=self.limits,
            gripper=self.gripper,
            current_pose=self.home_pose,
            current_joints=self.home_joints.tolist(),
            objects=[obj1],
            obstacles=[wide_plat],
            table_z_mm=0.0,
            vault=vault,
        )
        self.assertTrue(res_ok["ok"], res_ok)
        self.assertIn(res_ok["status"], ("clear", "detour_proposed"))
        open_wps = [wp for wp in res_ok["safe_path"] if wp["gripper_action"] == "open"]
        self.assertEqual(len(open_wps), 1)
        self.assertAlmostEqual(open_wps[0]["z_mm"], 73.0, places=2)
        self.assertAlmostEqual(res_ok["step_results"][0]["place_z_mm"], 73.0, places=2)
        self.assertTrue(res_ok["token"])
        _assert_inside_workspace(self, self.limits, res_ok["safe_path"])
        _assert_joints_continuous(self, self.robot_view.JUMP_DEG, res_ok["path_joints"])

        # 2) Narrow pole (25 x 25 x H 50 mm < 40 mm cylinder)
        narrow_pole = _make_obs("pole_narrow", 200.0, -220.0, 25.0, 25.0, 50.0)
        res_narrow = tp.plan_request(
            {
                "action": "pick_place",
                "object_id": "obj_1",
                "place": {"x_mm": 200.0, "y_mm": -220.0, "z_surface_mm": 50.0, "landing_obstacle_id": "pole_narrow"},
            },
            root=CODE_ROOT,
            limits=self.limits,
            gripper=self.gripper,
            current_pose=self.home_pose,
            current_joints=self.home_joints.tolist(),
            objects=[obj1],
            obstacles=[narrow_pole],
            table_z_mm=0.0,
            vault=vault,
        )
        self.assertFalse(res_narrow["ok"])
        self.assertEqual(res_narrow["status"], "blocked")
        self.assertIsNone(res_narrow["token"])
        self.assertIn("안착 면적", res_narrow["reason"])

        # 3) Very tall tower (120 x 120 x H 295 mm -> place_z 318 mm exceeds HCR-3A reach)
        tall_tower = _make_obs("tower_tall", 200.0, -220.0, 120.0, 120.0, 295.0)
        res_tall = tp.plan_request(
            {
                "action": "pick_place",
                "object_id": "obj_1",
                "place": {"x_mm": 200.0, "y_mm": -220.0, "z_surface_mm": 295.0, "landing_obstacle_id": "tower_tall"},
            },
            root=CODE_ROOT,
            limits=self.limits,
            gripper=self.gripper,
            current_pose=self.home_pose,
            current_joints=self.home_joints.tolist(),
            objects=[obj1],
            obstacles=[tall_tower],
            table_z_mm=0.0,
            vault=vault,
        )
        self.assertFalse(res_tall["ok"])
        self.assertEqual(res_tall["status"], "blocked")
        self.assertIsNone(res_tall["token"])

    def test_chained_multi_object_macro_preserves_order(self) -> None:
        import twin_planner as tp

        obj1 = _make_cylinder("obj_1", 160.0, -200.0, height_mm=40.0, diam_mm=40.0)
        obj2 = _make_cylinder("obj_2", 160.0, -340.0, height_mm=40.0, diam_mm=40.0)
        vault = tp.PlanVault()

        res = tp.plan_request(
            {
                "action": "macro",
                "loop_mode": "fixed_sequence",
                "steps": [
                    {
                        "action": "pick_place",
                        "object_id": "obj_1",
                        "place": {"x_mm": 240.0, "y_mm": -270.0, "z_surface_mm": 0.0},
                    },
                    {
                        "action": "pick_place",
                        "object_id": "obj_2",
                        "place": {"x_mm": 320.0, "y_mm": -200.0, "z_surface_mm": 0.0},
                    },
                ],
            },
            root=CODE_ROOT,
            limits=self.limits,
            gripper=self.gripper,
            current_pose=self.home_pose,
            current_joints=self.home_joints.tolist(),
            objects=[obj1, obj2],
            obstacles=[],
            table_z_mm=0.0,
            vault=vault,
        )
        self.assertTrue(res["ok"], res)
        self.assertEqual([sr["object_id"] for sr in res["step_results"]], ["obj_1", "obj_2"])
        step0_wps = [wp for wp in res["safe_path"] if wp["step_index"] == 0]
        step1_wps = [wp for wp in res["safe_path"] if wp["step_index"] == 1]
        self.assertTrue(step0_wps and step1_wps)
        self.assertAlmostEqual(step0_wps[-1]["x_mm"], 240.0, places=1)
        self.assertAlmostEqual(step0_wps[-1]["y_mm"], -270.0, places=1)
        self.assertAlmostEqual(step1_wps[0]["x_mm"], step0_wps[-1]["x_mm"], places=1)
        self.assertAlmostEqual(step1_wps[0]["y_mm"], step0_wps[-1]["y_mm"], places=1)
        self.assertAlmostEqual(step1_wps[0]["z_mm"], step0_wps[-1]["z_mm"], places=1)
        _assert_inside_workspace(self, self.limits, res["safe_path"])
        _assert_joints_continuous(self, self.robot_view.JUMP_DEG, res["path_joints"])

        # Now verify Object 1 at its new Dest 1 (240, -270) is treated as an obstacle during Step 2:
        # putting Object 2 right beside Dest 1 (260, -270) must be blocked by obj_1!
        res_collide = tp.plan_request(
            {
                "action": "macro",
                "loop_mode": "fixed_sequence",
                "steps": [
                    {
                        "action": "pick_place",
                        "object_id": "obj_1",
                        "place": {"x_mm": 240.0, "y_mm": -270.0, "z_surface_mm": 0.0},
                    },
                    {
                        "action": "pick_place",
                        "object_id": "obj_2",
                        "place": {"x_mm": 260.0, "y_mm": -270.0, "z_surface_mm": 0.0},
                    },
                ],
            },
            root=CODE_ROOT,
            limits=self.limits,
            gripper=self.gripper,
            current_pose=self.home_pose,
            current_joints=self.home_joints.tolist(),
            objects=[obj1, obj2],
            obstacles=[],
            table_z_mm=0.0,
            vault=vault,
        )
        self.assertFalse(res_collide["ok"])
        self.assertEqual(res_collide["status"], "blocked")
        self.assertIn("obj_1", res_collide["reason"])

    def test_auto_remaining_preview_selects_closest_outside_place_radius(self) -> None:
        import twin_planner as tp

        vault = tp.PlanVault()

        # 1) Only an object within 50 mm of destination (300, -340) -> no remaining objects
        obj_already = _make_cylinder("obj_1", 310.0, -330.0)
        res_done = tp.plan_request(
            {
                "action": "macro",
                "loop_mode": "auto_remaining",
                "place": {"x_mm": 300.0, "y_mm": -340.0, "z_surface_mm": 0.0},
            },
            root=CODE_ROOT,
            limits=self.limits,
            gripper=self.gripper,
            current_pose=self.home_pose,
            current_joints=self.home_joints.tolist(),
            objects=[obj_already],
            obstacles=[],
            table_z_mm=0.0,
            vault=vault,
        )
        self.assertTrue(res_done["ok"])
        self.assertEqual(res_done["safe_path"], [])
        self.assertIsNone(res_done["token"])

        # 2) Two remaining objects outside 50 mm -> selects closest to robot base (obj_3)
        obj_far = _make_cylinder("obj_2", 340.0, -200.0)
        obj_near = _make_cylinder("obj_3", 160.0, -200.0)
        res = tp.plan_request(
            {
                "action": "macro",
                "loop_mode": "auto_remaining",
                "place": {"x_mm": 300.0, "y_mm": -340.0, "z_surface_mm": 0.0},
            },
            root=CODE_ROOT,
            limits=self.limits,
            gripper=self.gripper,
            current_pose=self.home_pose,
            current_joints=self.home_joints.tolist(),
            objects=[obj_far, obj_near],
            obstacles=[],
            table_z_mm=0.0,
            vault=vault,
        )
        self.assertTrue(res["ok"], res)
        self.assertEqual(len(res["step_results"]), 1)
        self.assertEqual(res["step_results"][0]["object_id"], "obj_3")
        self.assertTrue(res["token"])

        # 3) If obj_1 is already inside the 50 mm destination radius, it is skipped as target
        #    yet still blocks dropping obj_3 directly onto it (physical safety)
        res_blocked = tp.plan_request(
            {
                "action": "macro",
                "loop_mode": "auto_remaining",
                "place": {"x_mm": 300.0, "y_mm": -340.0, "z_surface_mm": 0.0},
            },
            root=CODE_ROOT,
            limits=self.limits,
            gripper=self.gripper,
            current_pose=self.home_pose,
            current_joints=self.home_joints.tolist(),
            objects=[obj_already, obj_far, obj_near],
            obstacles=[],
            table_z_mm=0.0,
            vault=vault,
        )
        self.assertFalse(res_blocked["ok"])
        self.assertEqual(res_blocked["step_results"][0]["object_id"], "obj_3")
        self.assertIn("obj_1", res_blocked["reason"])

    def test_plan_vault_single_use_and_invalidation(self) -> None:
        import twin_planner as tp

        vault = tp.PlanVault()
        t1 = vault.issue({"id": 1})
        self.assertTrue(isinstance(t1, str) and len(t1) >= 8)
        self.assertEqual(vault.peek(t1), {"id": 1})
        self.assertEqual(vault.consume(t1), {"id": 1})
        self.assertIsNone(vault.consume(t1))
        self.assertIsNone(vault.peek(t1))

        t2 = vault.issue({"id": 2})
        t3 = vault.issue({"id": 3})
        vault.invalidate_all()
        self.assertIsNone(vault.consume(t2))
        self.assertIsNone(vault.consume(t3))
        self.assertIsNone(vault.consume(""))

    def test_home_action_and_json_contract(self) -> None:
        import json
        import twin_planner as tp

        start_pose = self.robot_io.Pose(160.0, -200.0, 140.0, self.limits.tool_rotation_deg)
        start_q = _solve_pose(self.robot_view, self.dh, self.to_flange, self.home_joints, start_pose)
        vault = tp.PlanVault()
        res = tp.plan_request(
            {"action": "home"},
            root=CODE_ROOT,
            limits=self.limits,
            gripper=self.gripper,
            current_pose=start_pose,
            current_joints=start_q,
            objects=[],
            obstacles=[],
            table_z_mm=0.0,
            vault=vault,
        )
        self.assertTrue(res["ok"], res)
        self.assertEqual(res["status"], "clear")
        expected_keys = {
            "ok", "status", "collision", "colliding_obstacles", "collision_point",
            "warning", "detour_summary", "detour_type", "direct_path", "safe_path",
            "path_joints", "detour_midpoint", "step_results", "estimated_s", "token", "reason",
        }
        self.assertEqual(set(res.keys()), expected_keys)
        encoded = json.dumps(res, ensure_ascii=False)
        self.assertTrue(encoded)
        _assert_inside_workspace(self, self.limits, res["safe_path"])
        _assert_joints_continuous(self, self.robot_view.JUMP_DEG, res["path_joints"])

    def test_3d_astar_fallback_over_stepped_wall(self) -> None:
        import twin_planner as tp

        # Wall spanning entire workspace width blocks fixed-Z XY detour at Z=140,
        # while a tall pillar prevents pure Candidate A over-the-top (Z_over=303 unreachable).
        # Candidate C (4-layer 3D A*) climbs to Z=230 and routes around the pillar.
        wall = _make_obs("wall_full", 225.0, -260.0, 460.0, 30.0, 125.0)
        pillar = _make_obs("pillar_tall", 180.0, -260.0, 40.0, 40.0, 240.0)
        start_pose = self.robot_io.Pose(150.0, -160.0, 140.0, self.limits.tool_rotation_deg)
        start_q = _solve_pose(self.robot_view, self.dh, self.to_flange, self.home_joints, start_pose)
        held = {**_make_cylinder("obj_1", 150.0, -160.0, height_mm=40.0, diam_mm=40.0), "grip_depth_mm": 17.0}

        transit = tp.plan_transit(
            self.dh,
            self.to_flange,
            self.limits,
            start_pose,
            self.robot_io.Pose(260.0, -330.0, 140.0, self.limits.tool_rotation_deg),
            start_q,
            [wall, pillar],
            gripper=self.gripper,
            held_obj=held,
        )
        self.assertEqual(transit["status"], "detour_proposed", transit)
        self.assertEqual(transit["detour_type"], "3d_astar")
        _assert_joints_continuous(self, self.robot_view.JUMP_DEG, transit["joints_seq"])
        q_cur = start_q
        for p0, p1 in zip(transit["safe_waypoints"], transit["safe_waypoints"][1:]):
            chk = tp.check_linear_segment(
                self.dh, self.to_flange, self.limits, p0, p1, q_cur, [wall, pillar],
                gripper=self.gripper, held_obj=held,
            )
            self.assertTrue(chk["ok"], chk)
            q_cur = chk["end_joints"]

    def test_landing_footprint_checks_long_axis_rotation_and_circle_top(self) -> None:
        import twin_planner as tp

        rect = {
            "id": "rect_1",
            "class": "직사각",
            "long_mm": 80.0,
            "short_mm": 30.0,
            "size_mm": 49.0,
            "height_mm": 40.0,
            "yaw_deg": 0.0,
            "round": False,
        }
        small_plat = _make_obs("plat_40", 200.0, -220.0, 40.0, 40.0, 50.0)
        wide_plat = _make_obs("plat_120", 200.0, -220.0, 120.0, 120.0, 50.0)
        narrow_y_plat = _make_obs("plat_100x60", 200.0, -220.0, 100.0, 60.0, 50.0)
        cyl_80 = _make_obs("cyl_80", 200.0, -220.0, 80.0, 80.0, 50.0, kind="cylinder")
        cyl_90 = _make_obs("cyl_90", 200.0, -220.0, 90.0, 90.0, 50.0, kind="cylinder")

        # 80x30 centered on 40x40 overhangs 20 mm each side -> blocked
        self.assertIn("안착 면적", tp._check_landing_footprint(rect, 200.0, -220.0, small_plat))
        # 80x30 at x=240 on 120x120 centered at x=200 overhangs 20 mm past +X edge -> blocked
        self.assertIn("안착 면적", tp._check_landing_footprint(rect, 240.0, -220.0, wide_plat))
        # 80x30 centered on 120x120 -> fits cleanly
        self.assertEqual(tp._check_landing_footprint(rect, 200.0, -220.0, wide_plat), "")
        # Unaligned rectangle (yaw 90 deg) on 100x60 box overhangs +/-40 past +/-30 -> blocked
        rect_rot = {**rect, "yaw_deg": 90.0}
        self.assertIn("안착 면적", tp._check_landing_footprint(rect_rot, 200.0, -220.0, narrow_y_plat))
        # 80x30 aligned on 100x60 box -> fits cleanly
        self.assertEqual(tp._check_landing_footprint(rect, 200.0, -220.0, narrow_y_plat), "")
        # 80x30 on diameter-80 circle has corner radius 42.72 > 40 + 1 -> blocked
        self.assertIn("안착 면적", tp._check_landing_footprint(rect, 200.0, -220.0, cyl_80))
        # 80x30 centered on diameter-90 circle -> fits cleanly; shifted off-center -> blocked
        self.assertEqual(tp._check_landing_footprint(rect, 200.0, -220.0, cyl_90), "")
        self.assertIn("안착 면적", tp._check_landing_footprint(rect, 207.0, -220.0, cyl_90))

    def test_string_pull_xy_respects_blocked_zones(self) -> None:
        import twin_planner as tp

        (x_lo, x_hi), (y_lo, y_hi), _ = self.limits.workspace_mm
        xs = tp._grid_axis(x_lo, x_hi, tp.GRID_STEP_MM)
        ys = tp._grid_axis(y_lo, y_hi, tp.GRID_STEP_MM)
        blocked_zones = [(200.0, -250.0, 30.0)]

        occ = tp._xy_occupancy(xs, ys, 140.0, [], 25.5, 23.0, 172.0, {}, blocked_zones)
        start_ix = int(np.argmin(np.abs(xs - 150.0)))
        start_iy = int(np.argmin(np.abs(ys - (-246.15))))
        goal_ix = int(np.argmin(np.abs(xs - 255.0)))
        goal_iy = int(np.argmin(np.abs(ys - (-246.15))))
        grid_path = tp._astar_2d(occ, xs, ys, (start_iy, start_ix), (goal_iy, goal_ix))
        self.assertIsNotNone(grid_path)
        self.assertGreater(len(grid_path), 2)

        raw_xy = [(float(xs[ix]), float(ys[iy])) for iy, ix in grid_path]
        self.assertFalse(tp._xy_segment_clear(raw_xy[0], raw_xy[-1], 140.0, [], 25.5, 23.0, 172.0, {}, blocked_zones))
        simp_xy = tp._string_pull_xy(raw_xy, 140.0, [], 25.5, 23.0, 172.0, {}, blocked_zones)
        self.assertGreater(len(simp_xy), 2)

        center = np.array([200.0, -250.0], dtype=float)
        for p0, p1 in zip(simp_xy, simp_xy[1:]):
            dist = tp._point_to_segment_dist_2d(center, np.array(p0, dtype=float), np.array(p1, dtype=float))
            self.assertGreater(dist, 30.0 - 1e-6, f"segment {p0}->{p1} cuts through blocked zone (dist={dist:.2f})")

    def test_tilted_gripper_side_collision_detected(self) -> None:
        import twin_planner as tp

        length = 172.0
        tilt_rad = math.radians(8.0)
        top_pt = np.array([100.0, -250.0, 200.0], dtype=float)
        bottom_pt = np.array(
            [100.0 + length * math.sin(tilt_rad), -250.0, 200.0 - length * math.cos(tilt_rad)],
            dtype=float,
        )
        mid_x = 0.5 * (top_pt[0] + bottom_pt[0])
        radius_mm = 40.0
        margin_mm = tp.SAFETY_MARGIN_MM
        # Box left face sits 3 mm past the midline cylinder threshold (so old 0.98 shortcut missed it),
        # while the lower tilted edge penetrates radius + margin.
        box_left = mid_x + radius_mm + margin_mm + 3.0
        obs = _make_obs("tilt_hit", box_left + 30.0, -250.0, 60.0, 60.0, 100.0)
        self.assertTrue(tp._tool_cylinder_hits_obstacle(top_pt, bottom_pt, radius_mm, obs, margin_mm=margin_mm))

    def test_find_free_drop_slot_offsets_and_blocks_when_full(self) -> None:
        import twin_planner as tp

        obj1 = _make_cylinder("obj_1", 360.0, -240.0, height_mm=40.0, diam_mm=40.0)
        obj2 = _make_cylinder("obj_2", 100.0, -300.0, height_mm=40.0, diam_mm=40.0)
        min_spacing = 0.5 * float(self.gripper["open_mm"]) + float(self.gripper["thick_mm"]) + tp.SAFETY_MARGIN_MM + 20.0

        # Occupied preferred slot -> finds nearby free slot strictly spaced >= min_spacing
        slot, err = tp.find_free_drop_slot(
            obj2, 360.0, -240.0, 0.0, None, [obj1, obj2], [],
            root=CODE_ROOT, gripper=self.gripper, limits=self.limits,
            used_drop_slots=[(360.0, -240.0)],
        )
        self.assertIsNotNone(slot, err)
        self.assertEqual(err, "")
        self.assertGreaterEqual(math.hypot(slot[0] - 360.0, slot[1] - (-240.0)), min_spacing - 1e-6)

        # Small landing obstacle top already occupied -> returns (None, clear Korean error)
        small_plat = _make_obs("plat_one", 300.0, -240.0, 90.0, 90.0, 50.0)
        obj_on_plat = _make_cylinder("obj_top", 300.0, -240.0, height_mm=40.0, diam_mm=40.0, z_base_mm=50.0)
        slot_full, err_full = tp.find_free_drop_slot(
            obj2, 300.0, -240.0, 50.0, "plat_one", [obj_on_plat, obj2], [small_plat],
            root=CODE_ROOT, gripper=self.gripper, limits=self.limits,
            used_drop_slots=[(300.0, -240.0)],
        )
        self.assertIsNone(slot_full)
        self.assertIn("적재 공간", err_full)

    def test_tilted_flat_cylinder_no_false_bottom_hemisphere_and_real_hits(self) -> None:
        import twin_planner as tp

        # 12 deg tilted open-jaw cylinder (R=63.95) 35 mm above box top (135 mm) -> rim min Z ~156.7, clearance 21.7 > 15 -> NO hit
        tilt = math.radians(12.0)
        L = 172.0
        bot = np.array([200.0, -250.0, 170.0], dtype=float)
        top = np.array([200.0 - L * math.sin(tilt), -250.0, 170.0 + L * math.cos(tilt)], dtype=float)
        obs_box = _make_obs("below_box", 200.0, -250.0, 120.0, 120.0, 135.0)
        obs_cyl = _make_obs("below_cyl", 200.0, -250.0, 120.0, 120.0, 135.0, kind="cylinder")
        self.assertFalse(tp._tool_cylinder_hits_obstacle(top, bot, 63.95, obs_box, margin_mm=15.0))
        self.assertFalse(tp._tool_cylinder_hits_obstacle(top, bot, 63.95, obs_cyl, margin_mm=15.0))

        # Raise box top to 145 mm -> rim min Z ~156.7, clearance 11.7 < 15 -> MUST hit
        obs_box_close = _make_obs("below_close", 200.0, -250.0, 120.0, 120.0, 145.0)
        self.assertTrue(tp._tool_cylinder_hits_obstacle(top, bot, 63.95, obs_box_close, margin_mm=15.0))

        # Shallow-tilt overhanging-rim regression cases (obstacle x in [0,100], y in [-50,50], z in [-50,0])
        r = 63.95
        obs_edge_box = _make_obs("edge_box", 50.0, 0.0, 100.0, 100.0, 50.0, z_base_mm=-50.0)
        obs_edge_cyl = _make_obs("edge_cyl", 50.0, 0.0, 100.0, 100.0, 50.0, z_base_mm=-50.0, kind="cylinder")

        def make_overhang(tilt_deg: float, z_lr: float):
            t = math.radians(tilt_deg)
            u = np.array([math.sin(t), 0.0, -math.cos(t)], dtype=float)
            b = np.array([60.0, 0.0, z_lr + r * math.sin(t)], dtype=float)
            return b - L * u, b

        hit_cases = [
            (obs_edge_box, 1.0, -1.0, 0.0),
            (obs_edge_box, 2.0, 14.0, 15.0),
            (obs_edge_box, 5.0, -1.0, 0.0),
            (obs_edge_box, 8.0, -0.5, 0.0),
            (obs_edge_cyl, 1.0, -1.0, 0.0),
            (obs_edge_cyl, 2.0, -1.0, 0.0),
            (obs_edge_cyl, 2.0, 14.0, 15.0),
        ]
        for obs, tilt_deg, z_lr, margin in hit_cases:
            t_pt, b_pt = make_overhang(tilt_deg, z_lr)
            self.assertTrue(
                tp._tool_cylinder_hits_obstacle(t_pt, b_pt, r, obs, margin_mm=margin),
                f"Expected hit: {obs['id']} tilt={tilt_deg} z_lr={z_lr} margin={margin}",
            )

        # Clear counterparts just outside the threshold (z at edge x=0 sits strictly past margin / cos(tilt))
        for obs in (obs_edge_box, obs_edge_cyl):
            for tilt_deg in (1.0, 2.0, 5.0, 8.0):
                t = math.radians(tilt_deg)
                for margin in (0.0, 15.0):
                    z_edge_clear = margin / math.cos(t) + 0.25
                    z_lr_clear = z_edge_clear - r * math.sin(t) + 60.0 * math.tan(t)
                    t_pt, b_pt = make_overhang(tilt_deg, z_lr_clear)
                    self.assertFalse(
                        tp._tool_cylinder_hits_obstacle(t_pt, b_pt, r, obs, margin_mm=margin),
                        f"Expected clear: {obs['id']} tilt={tilt_deg} margin={margin}",
                    )

        # Case where best separating screen axis is along -u (axial separation past bottom cap)
        u_ax = np.array([math.sin(math.radians(30.0)), 0.0, -math.cos(math.radians(30.0))], dtype=float)
        bot_ax = np.array([-20.0, 0.0, 20.0], dtype=float)  # exact axial distance 27.32 mm from box corner (0,0,0)
        top_ax = bot_ax - L * u_ax
        self.assertFalse(tp._tool_cylinder_hits_obstacle(top_ax, bot_ax, r, obs_edge_box, margin_mm=15.0))
        # Shift 15 mm along +u -> exact axial distance 12.32 mm -> clear at margin=0, hit at margin=15
        bot_ax_hit = bot_ax + 15.0 * u_ax
        top_ax_hit = bot_ax_hit - L * u_ax
        self.assertFalse(tp._tool_cylinder_hits_obstacle(top_ax_hit, bot_ax_hit, r, obs_edge_box, margin_mm=0.0))
        self.assertTrue(tp._tool_cylinder_hits_obstacle(top_ax_hit, bot_ax_hit, r, obs_edge_box, margin_mm=15.0))

    def test_open_gripper_two_tier_body_vs_jaw_clearance(self) -> None:
        import twin_planner as tp

        # Vertical open gripper at (200, -250, z=100): jaw zone z=[100..128] R=63.95, body zone z=[128..272] R=25.5.
        # Obstacle floating at z=[150..230] with left face at x=250 (50 mm from axis):
        # clears body (25.5 + 15 = 40.5 < 50) and is above jaw zone (150 >= 128 + 15) -> must PASS.
        gripper = {k: v for k, v in self.gripper.items() if k != "body_length_mm"}
        pose = self.robot_io.Pose(200.0, -250.0, 100.0, self.limits.tool_rotation_deg)
        q = _solve_pose(self.robot_view, self.dh, self.to_flange, self.home_joints, pose)
        obs_body_clear = _make_obs("high_side", 280.0, -250.0, 60.0, 40.0, 80.0, z_base_mm=150.0)
        chk_ok = tp.check_linear_segment(
            self.dh, self.to_flange, self.limits, pose, pose, q, [obs_body_clear],
            gripper=gripper, held_obj=None,
        )
        self.assertTrue(chk_ok["ok"], chk_ok)

        # Move same obstacle left face to x=235 (35 mm from axis < 25.5 + 15 = 40.5) -> upper body MUST hit.
        obs_body_hit = _make_obs("high_hit", 265.0, -250.0, 60.0, 40.0, 80.0, z_base_mm=150.0)
        chk_hit = tp.check_linear_segment(
            self.dh, self.to_flange, self.limits, pose, pose, q, [obs_body_hit],
            gripper=gripper, held_obj=None,
        )
        self.assertFalse(chk_hit["ok"])
        self.assertIn("high_hit", chk_hit["colliding_ids"])

        # Lower jaw-zone obstacle at z=[100..125] with left face at x=250 (50 mm from axis < 63.95 + 15 = 78.95) MUST hit.
        obs_jaw_hit = _make_obs("low_jaw_hit", 280.0, -250.0, 60.0, 40.0, 25.0, z_base_mm=100.0)
        chk_jaw_hit = tp.check_linear_segment(
            self.dh, self.to_flange, self.limits, pose, pose, q, [obs_jaw_hit],
            gripper=gripper, held_obj=None,
        )
        self.assertFalse(chk_jaw_hit["ok"])
        self.assertIn("low_jaw_hit", chk_jaw_hit["colliding_ids"])

        # Explicit jaw_length_mm=None falls back to 28.0 mm default.
        self.assertEqual(tp._open_gripper_tiers({"jaw_length_mm": None}, self.limits)[0], 28.0)

    def test_gripper_body_size_blocks_side_obstacles(self) -> None:
        import twin_planner as tp

        gripper = {
            **self.gripper, "length_mm": 172.0, "jaw_length_mm": 28.0, "body_length_mm": 125.0,
            "body_diameter_mm": 99.0,
        }
        held = {"id": "held", "long_mm": 40.0, "short_mm": 40.0, "height_mm": 40.0, "grip_depth_mm": 17.0}
        pose = self.robot_io.Pose(200.0, -250.0, 100.0, self.limits.tool_rotation_deg)
        q = _solve_pose(self.robot_view, self.dh, self.to_flange, self.home_joints, pose)
        cases = (
            (None, 165.0, 60.0, False), (None, 165.0, 68.0, True),
            (None, 146.0, 75.0, False), (None, 146.0, 82.0, True),
            (held, 165.0, 60.0, False), (held, 165.0, 68.0, True),
        )
        for held_obj, z_base, gap, ok in cases:
            obs = _make_obs("side", 200.0 + gap + 30.0, -250.0, 60.0, 40.0, 60.0, z_base_mm=z_base)
            chk = tp.check_linear_segment(
                self.dh, self.to_flange, self.limits, pose, pose, q, [obs], gripper=gripper, held_obj=held_obj,
            )
            self.assertEqual(chk["ok"], ok, (held_obj is not None, z_base, gap, chk))

    def test_repick_object_from_obstacle_top_and_home_after_stack(self) -> None:
        import twin_planner as tp

        plat = _make_obs("obs_auto_1", 245.0, -290.0, 60.0, 90.0, 110.0)
        obj_on_top = _make_cylinder("sim_cyl_1", 245.0, -290.0, height_mm=40.0, diam_mm=40.0, z_base_mm=110.0)
        vault = tp.PlanVault()

        # 1) Home return from place_above_pose (z = 150 + 55 = 205) right above obstacle-top object must be clear (no false collision)
        place_above = self.robot_io.Pose(245.0, -290.0, 205.0, self.limits.tool_rotation_deg)
        q_above = _solve_pose(self.robot_view, self.dh, self.to_flange, self.home_joints, place_above)
        res_home = tp.plan_request(
            {"action": "home"},
            root=CODE_ROOT, limits=self.limits, gripper=self.gripper,
            current_pose=place_above, current_joints=q_above,
            objects=[obj_on_top], obstacles=[plat], table_z_mm=0.0, vault=vault,
        )
        self.assertTrue(res_home["ok"], res_home)
        self.assertEqual(res_home["status"], "clear")
        self.assertEqual(res_home["colliding_obstacles"], [])

        # 2) Re-pick obj_on_top from obs_auto_1 top and place back onto table floor (100, -180)
        res_repick = tp.plan_request(
            {
                "action": "pick_place",
                "object_id": "sim_cyl_1",
                "place": {"x_mm": 100.0, "y_mm": -180.0, "z_surface_mm": 0.0, "landing_obstacle_id": None},
            },
            root=CODE_ROOT, limits=self.limits, gripper=self.gripper,
            current_pose=self.home_pose, current_joints=self.home_joints.tolist(),
            objects=[obj_on_top], obstacles=[plat], table_z_mm=0.0, vault=vault,
        )
        self.assertTrue(res_repick["ok"], res_repick)
        self.assertIn(res_repick["status"], ("clear", "detour_proposed"))
        close_wp = next(wp for wp in res_repick["safe_path"] if wp["gripper_action"] == "close")
        self.assertAlmostEqual(close_wp["z_mm"], 133.0, places=2)
        _assert_inside_workspace(self, self.limits, res_repick["safe_path"])

        # 3) Non-supporting obstacle intruding along jaw 0 ray beside the obstacle-top object must still block jaw clearance
        jaw0_deg = self.limits.tool_rotation_deg[2] + float(self.gripper.get("jaw_offset_deg", 0.0))
        rad = math.radians(jaw0_deg)
        intruder = _make_obs(
            "side_intruder",
            245.0 + 60.0 * math.cos(rad),
            -290.0 + 60.0 * math.sin(rad),
            20.0,
            20.0,
            160.0,
        )
        res_blocked = tp.plan_request(
            {
                "action": "pick_place",
                "object_id": "sim_cyl_1",
                "place": {"x_mm": 100.0, "y_mm": -180.0, "z_surface_mm": 0.0},
            },
            root=CODE_ROOT, limits=self.limits, gripper=self.gripper,
            current_pose=self.home_pose, current_joints=self.home_joints.tolist(),
            objects=[obj_on_top], obstacles=[plat, intruder], table_z_mm=0.0, vault=vault,
        )
        self.assertFalse(res_blocked["ok"])
        self.assertEqual(res_blocked["status"], "blocked")
        self.assertIs(res_blocked["collision"], True)
        self.assertIn("side_intruder", res_blocked["colliding_obstacles"])
        self.assertIn("턱 간섭", res_blocked["reason"])
        self.assertIn("side_intruder", res_blocked["reason"])


class TestReachMapAndJog(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        (
            cls.robot_io,
            cls.robot_view,
            cls.limits,
            cls.dh,
            cls.to_flange,
            cls.home_joints,
            cls.home_pose,
            cls.gripper,
        ) = _load_env()

    def test_flange_pose_from_joints_matches_fk(self) -> None:
        import twin_planner as tp

        got = tp.flange_pose_from_joints(CODE_ROOT, self.home_joints.tolist())
        self.assertEqual(len(got), 6)
        expected = self.robot_view.matrix_pose(self.robot_view.link_frames(self.dh, self.home_joints)[6])
        for a, b in zip(got, expected):
            self.assertAlmostEqual(a, b, delta=0.05)

    def test_compute_ik_reach_map_shape_and_cache(self) -> None:
        import time
        import twin_planner as tp

        rmap = tp.compute_ik_reach_map(CODE_ROOT, self.limits, table_z_mm=0.0, step_mm=15.0)
        for key in (
            "x_min", "x_max", "y_min", "y_max", "step_mm",
            "cols", "rows", "reachable", "z_floor_mm", "z_travel_mm",
        ):
            self.assertIn(key, rmap)
        cols, rows = rmap["cols"], rmap["rows"]
        grid = rmap["reachable"]
        self.assertEqual(len(grid), cols * rows)
        self.assertTrue(set(grid).issubset({0, 1}))
        self.assertGreater(sum(grid), cols * rows * 0.7)
        self.assertLess(sum(grid), cols * rows)

        def cell_at(x_mm: float, y_mm: float) -> int:
            c = max(0, min(cols - 1, int((x_mm - rmap["x_min"]) / rmap["step_mm"])))
            r = max(0, min(rows - 1, int((y_mm - rmap["y_min"]) / rmap["step_mm"])))
            return grid[r * cols + c]

        # Base-adjacent dead zone and far outer corner must be unreachable (0)
        self.assertEqual(cell_at(10.0, -105.0), 0)
        self.assertEqual(cell_at(440.0, -470.0), 0)
        # Workspace center must be reachable (1)
        self.assertEqual(cell_at(200.0, -260.0), 1)

        # Cached call must be near-instant
        t0 = time.perf_counter()
        rmap2 = tp.compute_ik_reach_map(CODE_ROOT, self.limits, table_z_mm=0.0, step_mm=15.0)
        dt = time.perf_counter() - t0
        self.assertEqual(rmap2, rmap)
        self.assertLess(dt, 0.05)

    def test_path_is_blocked_before_gripper_touches_robot_body(self) -> None:
        import twin_planner as tp

        rot = self.limits.tool_rotation_deg
        far = self.robot_io.Pose(0.0, -260.0, 140.0, rot)
        near = self.robot_io.Pose(0.0, -180.0, 140.0, rot)
        far_q = _solve_pose(self.robot_view, self.dh, self.to_flange, self.home_joints, far)
        near_q = _solve_pose(self.robot_view, self.dh, self.to_flange, far_q, near)
        inward = tp.check_linear_segment(self.dh, self.to_flange, self.limits, far, near, far_q, [], gripper={})
        self.assertFalse(inward["ok"])
        self.assertIn("로봇 몸", inward["reason"])
        outward = tp.check_linear_segment(self.dh, self.to_flange, self.limits, near, far, near_q, [], gripper={})
        self.assertTrue(outward["ok"], outward["reason"])

    def _plan_from_home(self, request, objects=(), obstacles=()):
        import twin_planner as tp

        return tp.plan_request(
            request, root=CODE_ROOT, limits=self.limits, gripper=self.gripper,
            current_pose=self.home_pose, current_joints=list(self.home_joints),
            objects=list(objects), obstacles=list(obstacles), table_z_mm=0.0, vault=tp.PlanVault(),
        )

    def _tilt_deg(self, joints) -> float:
        down = -float(self.robot_view.link_frames(self.dh, np.asarray(joints, dtype=float))[6][2, 2])
        return math.degrees(math.acos(max(-1.0, min(1.0, down))))

    def test_wrist_leans_only_when_vertical_move_is_blocked(self) -> None:
        near = self._plan_from_home({"action": "direct_move", "target": {"x_mm": 230.0, "y_mm": -260.0, "z_mm": 140.0}})
        self.assertNotEqual(near["status"], "blocked", near.get("reason"))
        self.assertLess(self._tilt_deg(near["path_joints"][-1]), 1.0)

        target = {"x_mm": 440.0, "y_mm": -287.0, "z_mm": 250.0}
        far = self._plan_from_home({"action": "direct_move", "target": target})
        self.assertNotEqual(far["status"], "blocked", far.get("reason"))
        self.assertGreater(self._tilt_deg(far["path_joints"][-1]), 10.0)
        self.assertLessEqual(self._tilt_deg(far["path_joints"][-1]), 46.0)
        for axis in ("x_mm", "y_mm", "z_mm"):
            self.assertAlmostEqual(far["safe_path"][-1][axis], target[axis], delta=0.1)

        for action in ("open", "close"):
            upright = self._plan_from_home({"action": "direct_move", "target": target, "gripper_action": action})
            self.assertEqual(upright["status"], "blocked")

    def test_pick_and_place_stay_vertical_at_gripper_actions(self) -> None:
        obj = _make_cylinder("obj_1", 100.0, -430.0)
        plan = self._plan_from_home(
            {"action": "pick_place", "object_id": "obj_1", "place": {"x_mm": 350.0, "y_mm": -210.0, "z_surface_mm": 0.0}},
            objects=[obj],
        )
        self.assertNotEqual(plan["status"], "blocked", plan.get("reason"))
        grips = [wp for wp in plan["safe_path"] if wp["gripper_action"] in ("open", "close")]
        self.assertGreaterEqual(len(grips), 2)
        for wp in grips:
            mat = self.robot_view.pose_matrix((0.0, 0.0, 0.0, wp["rx_deg"], wp["ry_deg"], wp["rz_deg"]))
            self.assertLess(float(mat[2, 2]), -0.9999)

    def test_wrist_leans_to_pass_tall_obstacle(self) -> None:
        wall = _make_obs("wall", 200.0, -330.0, 60.0, 60.0, 230.0)
        plan = self._plan_from_home(
            {"action": "direct_move", "target": {"x_mm": 350.0, "y_mm": -250.0, "z_mm": 150.0}}, obstacles=[wall],
        )
        self.assertEqual(plan["status"], "detour_proposed", plan.get("reason"))
        self.assertGreater(max(self._tilt_deg(q) for q in plan["path_joints"]), 10.0)
        self.assertLess(self._tilt_deg(plan["path_joints"][-1]), 1.0)
        joints = np.asarray(plan["path_joints"], dtype=float)
        self.assertGreater(float(np.ptp(joints[:, 4])), 5.0)

    def test_leaned_wrist_camera_is_checked_against_obstacles(self) -> None:
        import twin_planner as tp

        rv, rio = self.robot_view, self.robot_io
        pose = rio.Pose(300.0, -300.0, 200.0, self.limits.tool_rotation_deg)
        leaned = tp._lean_pose(rv, rio, pose, 45.0)
        flange = rv.pose_matrix(rv.pose6(leaned)) @ self.to_flange
        camera = flange[:3, 3] - flange[:3, 2] * 125.0
        side = np.cross(flange[:3, 2], (0.0, 0.0, 1.0))
        spot = camera + side / np.linalg.norm(side) * 140.0
        block = _make_obs("cam", spot[0], spot[1], 20.0, 20.0, 20.0, z_base_mm=spot[2] - 10.0)
        q = _solve_pose(rv, self.dh, self.to_flange, self.home_joints, leaned)
        kwargs = dict(gripper_len=172.0, gripper_r=20.0, held_r=0.0, grip_d=0.0, protrude=0.0, is_vertical=False, landing_obs_id=None, landing_z_mm=None, margin_mm=15.0)
        hits, _ = tp._check_sample_collisions(rv, self.dh, np.linalg.inv(self.to_flange), q, [block], **kwargs)
        self.assertEqual(hits, ["cam"])

    def test_plan_jog_flange_valid_and_collision_rejected(self) -> None:
        import twin_planner as tp

        start_pose = self.robot_io.Pose(180.0, -260.0, 140.0, self.limits.tool_rotation_deg)
        start_q = _solve_pose(self.robot_view, self.dh, self.to_flange, self.home_joints, start_pose)
        start_flange = tp.flange_pose_from_joints(CODE_ROOT, start_q)
        target_flange = list(start_flange)
        target_flange[0] += 25.0

        ok_res = tp.plan_jog(
            "flange",
            target_flange,
            root=CODE_ROOT,
            limits=self.limits,
            gripper=self.gripper,
            current_pose=start_pose,
            current_joints=start_q,
            objects=[],
            obstacles=[],
            table_z_mm=0.0,
        )
        self.assertTrue(ok_res["ok"], ok_res)
        self.assertFalse(ok_res["collision"])
        self.assertGreaterEqual(len(ok_res["path_joints"]), 2)
        self.assertAlmostEqual(ok_res["end_flange_pose"][0], target_flange[0], delta=0.5)

        blocker = _make_obs("obs_block", 200.0, -260.0, 40.0, 40.0, 260.0)
        bad_res = tp.plan_jog(
            "flange",
            target_flange,
            root=CODE_ROOT,
            limits=self.limits,
            gripper=self.gripper,
            current_pose=start_pose,
            current_joints=start_q,
            objects=[],
            obstacles=[blocker],
            table_z_mm=0.0,
        )
        self.assertFalse(bad_res["ok"])
        self.assertTrue(bad_res["collision"])
        self.assertIn("obs_block", bad_res["colliding_obstacles"])

    def test_plan_jog_joint_valid_and_zmin_or_obstacle_rejected(self) -> None:
        import twin_planner as tp

        start_pose = self.robot_io.Pose(200.0, -260.0, 140.0, self.limits.tool_rotation_deg)
        start_q = _solve_pose(self.robot_view, self.dh, self.to_flange, self.home_joints, start_pose)

        # Small valid J1 jog
        q_ok = list(start_q)
        q_ok[0] += 3.0
        ok_res = tp.plan_jog(
            "joint",
            q_ok,
            root=CODE_ROOT,
            limits=self.limits,
            gripper=self.gripper,
            current_pose=start_pose,
            current_joints=start_q,
            objects=[],
            obstacles=[],
            table_z_mm=0.0,
        )
        self.assertTrue(ok_res["ok"], ok_res)
        self.assertGreaterEqual(len(ok_res["path_joints"]), 2)
        self.assertAlmostEqual(ok_res["end_joints"][0], q_ok[0], delta=0.05)

        # Dip below table z_min_mm via large J2/J3 shift -> rejected
        low_pose = self.robot_io.Pose(200.0, -260.0, -5.0, self.limits.tool_rotation_deg)
        q_low = _solve_pose(self.robot_view, self.dh, self.to_flange, start_q, low_pose)
        low_res = tp.plan_jog(
            "joint",
            q_low,
            root=CODE_ROOT,
            limits=self.limits,
            gripper=self.gripper,
            current_pose=start_pose,
            current_joints=start_q,
            objects=[],
            obstacles=[],
            table_z_mm=0.0,
        )
        self.assertFalse(low_res["ok"])
        self.assertTrue(bool(low_res["reason"]))

        # Joint jog colliding with obstacle right at endpoint -> rejected
        end_tip = ok_res["end_tip_pose"]
        blocker = _make_obs("obs_joint_hit", end_tip[0], end_tip[1], 60.0, 60.0, 260.0)
        hit_res = tp.plan_jog(
            "joint",
            q_ok,
            root=CODE_ROOT,
            limits=self.limits,
            gripper=self.gripper,
            current_pose=start_pose,
            current_joints=start_q,
            objects=[],
            obstacles=[blocker],
            table_z_mm=0.0,
        )
        self.assertFalse(hit_res["ok"])
        self.assertTrue(hit_res["collision"])
        self.assertIn("obs_joint_hit", hit_res["colliding_obstacles"])


if __name__ == "__main__":
    unittest.main()
