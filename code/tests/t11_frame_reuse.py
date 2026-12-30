"""합성 depth로 D9 메모리 경로와 D8 파일 경로의 그리퍼 입력을 비교한다."""

import sys
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parent.parent / folder) for folder in ("", "camera", "robot", "twin", "tools")]

from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

import find_cylinder as finder
import gripper_tools as grasp_check


def main() -> None:
    with TemporaryDirectory() as temp:
        root = Path(temp)
        cap = root / "captures"
        cap.mkdir(parents=True)
        paths = dict(
            CODE=root, PLACE=root / "config" / "place.json",
            COLOR=cap / "scene_color.png", DEPTH=cap / "scene_depth.tiff",
            MASK=cap / "target_mask.png", VIEW=cap / "target.png",
            TARGET=root / "captures" / "target.json", OBJECTS=root / "captures" / "objects.csv",
            INTRINSICS=root / "config" / "intrinsics.json", EXTRINSIC=root / "config" / "T_base_cam.json", BASE=root / "captures" / "base_target.json",
        )
        finder.write_json(root / "config" / "robot.json", {"practice": False})
        transform = np.diag([1.0, 1.0, -1.0, 1.0])
        transform[2, 3] = 1000.0
        finder.write_json(paths["EXTRINSIC"], {"practice": False, "T_base_cam": transform.tolist()})
        color = np.zeros((360, 400, 3), np.uint8)
        depth = np.full(color.shape[:2], 1000, np.float32)
        depth[148:213, 168:233] = 960
        depth[0, :2] = [0, np.nan]
        frame, images, timings = {}, {}, {}
        limits = SimpleNamespace(home_pose=object(), ip="offline")
        capture = lambda: (color, depth, (1500.0, 1500.0, 200.0, 180.0))
        with (
            patch.multiple(finder, **paths),
            patch.object(finder.robot_io, "load_limits", return_value=limits),
            patch.object(finder.robot_io, "RealRobot", return_value=Mock()),
            patch.object(finder, "require_photo_pose") as pose_check,
            patch.object(finder, "read_image", side_effect=AssertionError("TIFF/PNG read in memory pipeline")),
            patch.object(finder.dice_pick, "base_points", wraps=finder.dice_pick.base_points) as points,
            patch.object(finder.dice_pick, "fit_table", wraps=finder.dice_pick.fit_table) as plane,
        ):
            for name in ("촬영", "검출", "좌표변환"):
                assert not finder.run_step(name, frame=frame, capture_camera=capture, save_image=images.__setitem__, timings=timings)
            assert pose_check.call_count == 2
            points.assert_called_once()
            plane.assert_called_once()

        assert frame["base_target"]["height_mm"] == 40.0
        physical = (root, frame["base_target"]["x_mm"], frame["base_target"]["y_mm"], 20.0, 0.0, 60.0, 3.0, 5.0, 10.0)
        with patch.object(grasp_check, "scene_points", side_effect=AssertionError("disk read in memory grasp check")):
            grasp_check.check(*physical, scene=frame["scene"], save_image=images.__setitem__, timings=timings)
            points, mask = frame["scene"]
            obstacle = [physical[1] + 31, physical[2], 35]
            blocked = np.column_stack([points, obstacle]), np.append(mask, False)
            try:
                grasp_check.check(*physical, scene=blocked, save_image=images.__setitem__)
            except SystemExit as error:
                assert "옆에 다른 것이 있습니다" in str(error)
            else:
                raise AssertionError("장애물이 있는 경로를 허용했습니다.")
        assert not paths["DEPTH"].exists()
        assert "captures/grasp_check.png" in {path.relative_to(root).as_posix() for path in images}
        assert {"depth_transform", "table_fit", "grasp_check", "grasp_render"} <= timings.keys()

        for path, image in images.items():
            finder.write_image(path, image)
        disk_points, disk_mask = grasp_check.scene_points(root)
        np.testing.assert_allclose(frame["scene"][0], disk_points)
        np.testing.assert_array_equal(frame["scene"][1], disk_mask)
        grasp_check.check(*physical)

    print("한 번 투영·평면 맞춤, 메모리 그리퍼 검사와 D8 파일 결과 일치")


if __name__ == "__main__":
    main()
