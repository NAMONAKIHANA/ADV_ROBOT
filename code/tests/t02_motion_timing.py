"""실장비 없이 D9 동작의 시간 기록과 중단 경로를 확인한다."""

import sys
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parent.parent / folder) for folder in ("", "camera", "robot", "twin", "tools")]

import sys
from dataclasses import dataclass
from types import SimpleNamespace
from unittest.mock import Mock, patch


@dataclass
class Limits:
    speed_max_mm_s: float = 20.0


class SafetyError(Exception):
    pass


def main() -> None:
    with patch.dict(sys.modules, {"numpy": SimpleNamespace(ndarray=object)}):
        import pick_engine as engine

    io, gripper = Mock(SafetyError=SafetyError), Mock()
    io.connect.return_value.sees_safety.return_value = False
    move_path = SimpleNamespace(robot_io=io, PLACE_FROM=5)
    pose = SimpleNamespace(z_mm=100.0)
    plan = {
        "used": False, "token": "test", "real": True, "root": None, "slot": {"key": "test"},
        "cls": "test", "target": {"x_mm": 1, "y_mm": 2}, "limits": Limits(),
        "path": [("test", pose, 20.0)] * 6,
    }
    with (
        patch.object(engine, "_load_move_path", return_value=move_path),
        patch.object(engine, "_load_gripper_io", return_value=SimpleNamespace(GRIP_WAIT_S=3)),
        patch.object(engine, "connect_gripper", return_value=gripper),
        patch.object(engine, "_inputs_changed", return_value=""),
        patch.object(engine, "read_used", return_value=[]),
        patch.object(engine, "_write_used"),
        patch.object(engine, "_write_log"),
        patch.object(engine.time, "sleep") as wait,
    ):
        with patch.object(engine, "_latest", plan.copy()):
            refused = engine.execute("test", True, before_motion=lambda: "camera unavailable")
        assert not refused["completed"] and refused["reason"] == "camera unavailable"
        assert "camera_before_motion" in refused["timings_ns"]
        io.connect.assert_not_called()

        with patch.object(engine, "_latest", plan.copy()):
            completed = engine.execute("test", True)
        assert completed["completed"] and len(completed["legs_s"]) == 6
        timings = completed["timings_ns"]
        phases = {
            "motion_load_modules", "motion_validate_inputs", "robot_connect", "gripper_connect",
            "home_check", "gripper_open", "gripper_grip", "gripper_release",
            "gripper_grip_fallback_wait", "gripper_release_fallback_wait", "return_home",
            *(f"waypoint_{n}" for n in range(1, 7)),
        }
        assert phases <= timings.keys()
        assert timings["engine_request_to_home"] >= sum(timings[key] for key in phases)
        assert wait.call_count == 2

        io.move_to.side_effect = SafetyError("offline test stop")
        io.move_home.reset_mock()
        with patch.object(engine, "_latest", plan.copy()):
            stopped = engine.execute("test", True)
        assert not stopped["completed"] and not stopped["legs_s"]
        assert "waypoint_1" in stopped["timings_ns"] and "return_home" not in stopped["timings_ns"]
        io.move_home.assert_not_called()
        assert gripper.disconnect.call_count == 2
        assert io.connect.return_value.close.call_count == 2

    print("D9 motion timings and stop path verified")


if __name__ == "__main__":
    main()
