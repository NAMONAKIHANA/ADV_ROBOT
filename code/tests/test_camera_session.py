"""Mech-Eye SDK 없이 연결 재사용과 장비 일련번호 검증을 확인한다."""

import sys
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parent.parent / folder) for folder in ("", "camera", "robot", "twin", "tools")]

import importlib
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch


OK = SimpleNamespace(is_ok=lambda: True)
FAILED = SimpleNamespace(is_ok=lambda: False, error_description="no response")


def camera(serial):
    device = Mock()
    device.connect.return_value = OK
    device.get_camera_intrinsics.return_value = OK
    device.capture_2d_and_3d.return_value = OK

    def identify(info):
        info.serial_number = serial
        return OK

    device.get_camera_info.side_effect = identify
    return device


class CameraSessionTest(unittest.TestCase):
    def setUp(self):
        self.sdk = SimpleNamespace(
            Camera=Mock(), CameraInfo=SimpleNamespace, Frame2DAnd3D=Mock,
            CameraIntrinsics=lambda: SimpleNamespace(depth=SimpleNamespace(
                camera_matrix=SimpleNamespace(fx=1, fy=2, cx=3, cy=4),
            )),
        )
        flash = type("Flash", (), {"name": "flash", "Value_Fast": 1})
        mode = type("Mode", (), {"name": "mode", "Value_Flash": 1})
        fringe = type("Fringe", (), {"name": "fringe", "Value_Accurate": 1})
        self.sdk.Scanning2DFlashAcquisitionMode = flash
        self.sdk.Scanning2DExposureMode = mode
        self.sdk.ProjectorFringeCodingMode = fringe
        self.sdk.Scanning3DExposureSequence = SimpleNamespace(name="exposure")
        modules = patch.dict(sys.modules, {
            "cv2": Mock(), "numpy": Mock(), "mecheye.area_scan_3d_camera": self.sdk,
        })
        modules.start()
        self.addCleanup(modules.stop)
        self.module = importlib.import_module("dice_pick")
        self.session = self.module.CameraSession()

    def test_check_opens_temporary_connection_and_capture_reuses_its_own(self):
        probe, active = camera("same"), camera("same")
        active.current_user_set.return_value.get_enum_value.return_value = OK, 1
        active.current_user_set.return_value.get_float_array_value.return_value = OK, [8.0]
        self.sdk.Camera.side_effect = [probe, active]
        self.session.check()
        probe.disconnect.assert_called_once()
        probe.capture_2d_and_3d.assert_not_called()

        first, again = {}, {}
        self.assertEqual(self.session.capture(first)[2], (1, 2, 3, 4))
        self.session.capture(again)
        self.session.check()
        self.assertIn("camera_connect", first)
        self.assertNotIn("camera_connect", again)
        self.assertEqual(active.capture_2d_and_3d.call_count, 2)
        self.assertEqual(self.session.settings, {
            "fringe_coding_mode": "Accurate", "exposure_3d_ms": [8.0],
            "exposure_2d_mode": "Flash", "flash_acquisition_mode": "Fast",
        })
        self.session.close()
        self.session.close()
        active.disconnect.assert_called_once()

    def test_retry_uses_original_discovered_device_and_acquires_a_new_frame(self):
        first, second = camera("same"), camera("same")
        first.connect.side_effect = [FAILED, OK]
        descriptor = object()
        self.sdk.Camera.discover_cameras.return_value = [descriptor]
        self.sdk.Camera.side_effect = [first, second]
        first.capture_2d_and_3d.return_value = FAILED
        for device in (first, second):
            params = device.current_user_set.return_value
            params.get_enum_value.return_value = FAILED, None
            params.get_float_array_value.return_value = FAILED, []

        timings = {}
        self.assertEqual(self.session.capture(timings)[2], (1, 2, 3, 4))
        self.sdk.Camera.discover_cameras.assert_called_once()
        second.connect.assert_called_once_with(descriptor)
        self.assertIsNot(first.capture_2d_and_3d.call_args.args[0], second.capture_2d_and_3d.call_args.args[0])
        first.disconnect.assert_called_once()
        for key in ("camera_connect", "camera_discover", "camera_capture", "camera_capture_failed",
                    "camera_intrinsics", "camera_copy", "camera_disconnect"):
            self.assertIsInstance(timings[key], int)
        self.session.close()

    def test_retry_refuses_replacement_camera_at_the_same_address(self):
        first, replacement = camera("original"), camera("replacement")
        self.sdk.Camera.side_effect = [first, replacement]
        first.capture_2d_and_3d.side_effect = OSError("connection lost")
        params = first.current_user_set.return_value
        params.get_enum_value.return_value = FAILED, None
        params.get_float_array_value.return_value = FAILED, []

        with self.assertRaisesRegex(self.module.SafetyError, "일련번호"):
            self.session.capture({})
        replacement.capture_2d_and_3d.assert_not_called()
        replacement.disconnect.assert_called_once()
        self.assertEqual(self.session.settings, {})

    def test_before_motion_probe_does_not_reconnect_when_camera_is_lost(self):
        active = camera("original")
        self.sdk.Camera.return_value = active
        params = active.current_user_set.return_value
        params.get_enum_value.return_value = FAILED, None
        params.get_float_array_value.return_value = FAILED, []
        self.session.capture({})
        active.get_camera_intrinsics.return_value = FAILED

        with self.assertRaises(self.module.SafetyError):
            self.session.check(reconnect=False)
        active.disconnect.assert_called_once()
        self.sdk.Camera.assert_called_once()
        self.assertFalse(self.session.check(reconnect=False))


if __name__ == "__main__":
    unittest.main()
