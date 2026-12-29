"""Unit tests for D9 independent depth obstacle extraction and persistence."""

import sys
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parent.parent / folder) for folder in ("", "camera", "robot", "twin", "tools")]

import importlib.util
import json
import math
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np


ROOT = Path(__file__).resolve().parent.parent  # code/
WORKSPACE_MM = ((0.0, 450.0), (-480.0, -100.0), (15.0, 320.0))


def _load_robot_view():
    path = ROOT / "robot" / "robot_view.py"
    spec = importlib.util.spec_from_file_location("_test_d3_robot_view", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _make_table_grid(nx: int = 120, ny: int = 120) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    xs = np.linspace(-80.0, 530.0, nx)
    ys = np.linspace(-560.0, -20.0, ny)
    xg, yg = np.meshgrid(xs, ys)
    zg = np.zeros_like(xg)
    points = np.stack([xg, yg, zg], axis=-1)
    valid = np.ones((ny, nx), dtype=bool)
    plane = np.array([0.0, 0.0, 0.0], dtype=float)
    return points, valid, plane


class TestTwinObstacles(unittest.TestCase):
    def test_segment_multiple_objects_and_auto_obstacles(self) -> None:
        import twin_obstacles as tobs

        points, valid, plane = _make_table_grid()
        xg, yg = points[..., 0], points[..., 1]

        # Two cylinder-sized clusters (H 40 mm, diameter 40 mm) inside workspace
        c1 = ((xg - 110.0) ** 2 + (yg - (-200.0)) ** 2) <= 20.0 ** 2
        c2 = ((xg - 260.0) ** 2 + (yg - (-380.0)) ** 2) <= 20.0 ** 2
        points[c1, 2] = 40.0
        points[c2, 2] = 40.0

        # One tall wall obstacle (80x60x110 mm) inside workspace
        wall = (xg >= 180.0) & (xg <= 260.0) & (yg >= -310.0) & (yg <= -250.0)
        points[wall, 2] = 110.0

        # One outer-band obstacle centered 25 mm outside workspace X max (x = 475)
        outer = (xg >= 455.0) & (xg <= 495.0) & (yg >= -270.0) & (yg <= -230.0)
        points[outer, 2] = 90.0

        objects, auto_obstacles, table_z_mm = tobs.segment_point_cloud(
            points, valid, plane, WORKSPACE_MM
        )

        self.assertAlmostEqual(table_z_mm, 0.0, places=1)
        self.assertEqual(len(objects), 2)
        ids = [obj["id"] for obj in objects]
        self.assertEqual(len(set(ids)), 2)
        expected_keys = {
            "id", "no", "class", "score", "x_mm", "y_mm", "z_top_mm",
            "height_mm", "long_mm", "short_mm", "size_mm", "yaw_deg", "round", "target",
        }
        for idx, obj in enumerate(objects, 1):
            self.assertEqual(set(obj.keys()), expected_keys)
            self.assertEqual(obj["no"], idx)
            self.assertEqual(obj["class"], "원통")
            self.assertEqual(obj["score"], 1.0)
            self.assertTrue(obj["round"])
            self.assertFalse(obj["target"])
            self.assertAlmostEqual(
                obj["size_mm"],
                round(math.sqrt(obj["long_mm"] * obj["short_mm"]), 1),
                places=1,
            )

        self.assertEqual(len(auto_obstacles), 2)
        for obs in auto_obstacles:
            self.assertEqual(obs["source"], "auto")
            self.assertTrue(obs["enabled"])
        self.assertTrue(any(obs["x_mm"] > WORKSPACE_MM[0][1] for obs in auto_obstacles))

    def test_segment_zero_objects_and_small_clutter(self) -> None:
        import twin_obstacles as tobs

        # Empty table -> 0 objects, 0 obstacles, no exception
        points_empty, valid_empty, plane_empty = _make_table_grid()
        objects, auto_obstacles, table_z = tobs.segment_point_cloud(
            points_empty, valid_empty, plane_empty, WORKSPACE_MM
        )
        self.assertEqual(objects, [])
        self.assertEqual(auto_obstacles, [])
        self.assertAlmostEqual(table_z, 0.0, places=1)

        # Table with only a 15x15x18 mm clutter block (area >= 150 mm^2, h > 10 mm)
        points, valid, plane = _make_table_grid()
        xg, yg = points[..., 0], points[..., 1]
        clutter = (xg >= 200.0) & (xg <= 215.0) & (yg >= -280.0) & (yg <= -265.0)
        points[clutter, 2] = 18.0

        objects, auto_obstacles, _ = tobs.segment_point_cloud(
            points, valid, plane, WORKSPACE_MM
        )
        self.assertEqual(objects, [])
        self.assertEqual(len(auto_obstacles), 1)
        self.assertEqual(auto_obstacles[0]["source"], "auto")
        self.assertAlmostEqual(auto_obstacles[0]["height_mm"], 18.0, places=1)

    def test_filter_arm_points_excludes_robot_links(self) -> None:
        import twin_obstacles as tobs

        rv = _load_robot_view()
        dh = rv.load_dh()
        joints_deg = (-65.0, -70.0, -60.0, -115.0, 100.0, -80.0)
        frames = rv.link_frames(dh, joints_deg)
        p2 = frames[2, :3, 3]
        p3 = frames[3, :3, 3]
        mid_link23 = 0.5 * (p2 + p3)
        near_link23 = mid_link23 + np.array([20.0, 0.0, 0.0])
        distant = mid_link23 + np.array([0.0, -350.0, 0.0])

        pts = np.vstack([p2, mid_link23, near_link23, p3, distant])
        keep = tobs.filter_arm_points(pts, dh, joints_deg, radius_mm=45.0)

        self.assertEqual(keep.dtype, bool)
        self.assertEqual(keep.shape, (5,))
        self.assertFalse(keep[0])
        self.assertFalse(keep[1])
        self.assertFalse(keep[2])
        self.assertFalse(keep[3])
        self.assertTrue(keep[4])

    def test_manual_obstacle_store_crud_and_corrupt_json(self) -> None:
        import twin_obstacles as tobs

        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "manual_obstacles.json"
            path.write_text("{corrupt json!!!", encoding="utf-8")

            store = tobs.ManualObstacleStore(path)
            self.assertEqual(store.load(), [])

            after_box = store.upsert({
                "id": "obs_box_1",
                "kind": "box",
                "label": "벽 1",
                "x_mm": 210.0,
                "y_mm": -270.0,
                "z_base_mm": 0.0,
                "width_x_mm": 80.0,
                "width_y_mm": 50.0,
                "height_mm": 500.0,  # should clamp to 350.0
                "yaw_deg": 15.0,
            })
            self.assertEqual(len(after_box), 1)
            self.assertEqual(after_box[0]["source"], "manual")
            self.assertEqual(after_box[0]["height_mm"], 350.0)

            after_cyl = store.upsert({
                "id": "obs_cyl_1",
                "kind": "cylinder",
                "label": "기둥 1",
                "x_mm": 150.0,
                "y_mm": -200.0,
                "z_base_mm": 0.0,
                "width_x_mm": 64.0,
                "width_y_mm": 20.0,  # cylinder must force width_y_mm == width_x_mm
                "height_mm": 3.0,    # should clamp to 10.0
            })
            self.assertEqual(len(after_cyl), 2)
            cyl = next(item for item in after_cyl if item["id"] == "obs_cyl_1")
            self.assertEqual(cyl["width_y_mm"], 64.0)
            self.assertEqual(cyl["height_mm"], 10.0)
            self.assertTrue(cyl["enabled"])

            toggled = store.toggle("obs_cyl_1", False)
            self.assertFalse(next(item for item in toggled if item["id"] == "obs_cyl_1")["enabled"])

            reloaded = tobs.ManualObstacleStore(path).load()
            self.assertEqual(len(reloaded), 2)
            self.assertFalse(next(item for item in reloaded if item["id"] == "obs_cyl_1")["enabled"])

            after_del = store.delete("obs_box_1")
            self.assertEqual([item["id"] for item in after_del], ["obs_cyl_1"])

            cleared = store.clear()
            self.assertEqual(cleared, [])
            self.assertEqual(json.loads(path.read_text(encoding="utf-8")), [])

    def test_macro_store_crud_and_corrupt_json(self) -> None:
        import twin_obstacles as tobs

        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "macros.json"
            path.write_text("[invalid json", encoding="utf-8")

            store = tobs.MacroStore(path)
            self.assertEqual(store.load(), [])

            saved = store.save({"id": "m1", "name": "작업 1", "steps": [{"action": "pick_place"}]})
            self.assertEqual(len(saved), 1)

            updated = store.save({"id": "m1", "name": "작업 1 수정", "steps": [{"action": "direct_move"}]})
            self.assertEqual(len(updated), 1)
            self.assertEqual(updated[0]["name"], "작업 1 수정")

            reloaded = tobs.MacroStore(path).load()
            self.assertEqual(len(reloaded), 1)
            self.assertEqual(reloaded[0]["steps"][0]["action"], "direct_move")

            after_del = store.delete("m1")
            self.assertEqual(after_del, [])

    def test_scan_real_scene_with_mock_camera(self) -> None:
        import twin_obstacles as tobs

        # Build a temporary root with T_base_cam.json and real dice_pick refs
        with tempfile.TemporaryDirectory() as tmp:
            tmp_root = Path(tmp)
            for folder in ("config", "captures"):
                (tmp_root / folder).mkdir(parents=True, exist_ok=True)
            (tmp_root / "config" / "T_base_cam.json").write_text(
                json.dumps({
                    "practice": False,
                    "setup": "eye_to_hand",
                    "T_base_cam": [
                        [1.0, 0.0, 0.0, 225.0],
                        [0.0, -1.0, 0.0, -290.0],
                        [0.0, 0.0, -1.0, 600.0],
                        [0.0, 0.0, 0.0, 1.0],
                    ],
                }),
                encoding="utf-8",
            )
            # Symlink/copy isn't needed if we test against a helper or point to ROOT's dice_pick?
            # Actually, scan_real_scene receives root: Path, so let's copy minimal dice_pick or point dice_pick?
            # Wait: let's check how scan_real_scene loads dice_pick when root is temp vs ROOT!
            # Better: in real usage root is code/. Here let's test with a mock camera on a small depth map
            # where dice_pick.fit_table works (>= 2000 table points).
            depth = np.full((160, 160), 600.0, dtype=np.float32)
            # Put a 40 mm tall cylinder around center (u=80, v=80) -> radius ~5.3 px at z=600, fx=160 -> 3.75 mm/px
            yy, xx = np.mgrid[0:160, 0:160]
            cyl = ((xx - 80) ** 2 + (yy - 80) ** 2) <= 5.5 ** 2
            depth[cyl] = 560.0
            color = np.zeros((160, 160, 3), dtype=np.uint8)
            intrinsics = (160.0, 160.0, 80.0, 80.0)

            cam_session = Mock()
            cam_session.capture.return_value = (color, depth, intrinsics)
            limits = SimpleNamespace(workspace_mm=WORKSPACE_MM)

            result = tobs.scan_real_scene(
                tmp_root,
                cam_session,
                limits,
                joints_deg=(-65.0, -70.0, -60.0, -115.0, 100.0, -80.0),
                camera_setup="eye_to_hand",
            )
            self.assertIn("objects", result)
            self.assertIn("auto_obstacles", result)
            self.assertIn("table_z_mm", result)
            self.assertIn("color", result)
            self.assertIn("depth", result)
            self.assertEqual(result["intrinsics"], {"fx": 160.0, "fy": 160.0, "cx": 80.0, "cy": 80.0})
            self.assertEqual(len(result["objects"]), 1)
            self.assertEqual(result["objects"][0]["class"], "원통")

    def test_scan_real_scene_fallback_csv_when_no_height_match(self) -> None:
        import twin_obstacles as tobs

        with tempfile.TemporaryDirectory() as tmp:
            tmp_root = Path(tmp)
            for folder in ("config", "captures"):
                (tmp_root / folder).mkdir(parents=True, exist_ok=True)
            (tmp_root / "config" / "T_base_cam.json").write_text(
                json.dumps({
                    "practice": False,
                    "setup": "eye_in_hand",
                    "T_base_cam": [
                        [1.0, 0.0, 0.0, 225.0],
                        [0.0, -1.0, 0.0, -290.0],
                        [0.0, 0.0, -1.0, 600.0],
                        [0.0, 0.0, 0.0, 1.0],
                    ],
                }),
                encoding="utf-8",
            )
            csv_path = tmp_root / "captures" / "objects.csv"
            csv_path.write_text(
                "no,class,score,u,v,z_mm,z_top_mm,angle_deg,area_px,nan_pct\n"
                "1,커스텀물체,0.95,80,80,575,575,15,100,0\n",
                encoding="utf-8",
            )
            depth = np.full((160, 160), 600.0, dtype=np.float32)
            # Only a 25 mm tall object (outside DEFAULT_CLASSES height 35..49)
            yy, xx = np.mgrid[0:160, 0:160]
            depth[((xx - 80) ** 2 + (yy - 80) ** 2) <= 5 ** 2] = 575.0
            cam_session = Mock()
            cam_session.capture.return_value = (
                np.zeros((160, 160, 3), dtype=np.uint8),
                depth,
                (160.0, 160.0, 80.0, 80.0),
            )
            limits = SimpleNamespace(workspace_mm=WORKSPACE_MM)
            result = tobs.scan_real_scene(
                tmp_root,
                cam_session,
                limits,
                joints_deg=None,
                camera_setup="eye_in_hand",
                fallback_objects_csv=csv_path,
            )
            self.assertEqual(len(result["objects"]), 1)
            self.assertEqual(result["objects"][0]["class"], "커스텀물체")
            self.assertEqual(result["auto_obstacles"], [])


if __name__ == "__main__":
    unittest.main()
