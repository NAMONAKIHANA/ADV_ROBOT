"""카메라를 구동하지 않고 연결 점검의 상태와 연결 해제를 확인한다."""

import sys
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parent.parent / folder) for folder in ("", "camera", "robot", "twin", "tools")]

import importlib
import sys
from types import SimpleNamespace
from unittest.mock import Mock, patch


def main() -> None:
    sdk = SimpleNamespace(Camera=Mock())
    with patch.dict(sys.modules, {
        "cv2": Mock(),
        "numpy": SimpleNamespace(ndarray=object),
        "mecheye.area_scan_3d_camera": sdk,
    }):
        robot_app = importlib.import_module("app")
        app = robot_app.App(robot_app.ROOT)
        probe = robot_app.POST_ROUTES["/api/camera/check"]
        connection = sdk.Camera.return_value
        ok = SimpleNamespace(is_ok=lambda: True)
        refused = SimpleNamespace(is_ok=lambda: False, error_description="test: connection refused")

        connection.connect.return_value = ok
        assert probe(app, {})["state"] == "connected"
        sdk.Camera.discover_cameras.assert_not_called()
        connection.disconnect.assert_called_once()

        connection.connect.return_value = refused
        sdk.Camera.discover_cameras.return_value = []
        assert probe(app, {})["state"] == "disconnected"

        sdk.Camera.discover_cameras.return_value = [object()]
        result = probe(app, {})
        assert result["state"] == "error" and refused.error_description in result["reason"]
        connection.disconnect.assert_called_once()

        connection.connect.side_effect = [refused, ok]
        assert probe(app, {})["state"] == "connected"
        assert connection.disconnect.call_count == 2

        with patch.dict(sys.modules, {"mecheye.area_scan_3d_camera": None}):
            result = probe(app, {})
        assert result["state"] == "error" and "Mech-Eye SDK" in result["reason"]

    print("카메라 연결 상태와 연결 해제 확인")


if __name__ == "__main__":
    main()
