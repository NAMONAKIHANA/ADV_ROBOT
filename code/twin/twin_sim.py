"""D9 디지털 트윈 — 오프라인 시뮬레이션 월드(SimWorld).

- robot_view, robot_io, pick_engine을 읽기 전용으로 사용하여 가상 로봇의 초기 자세·관절값을 계산한다.
- 가상 작업대의 물체 3개와 자동 장애물 1개를 유지하며, 경로 경유점(apply_waypoint)에 따라 집기·운반·장애물 위 적재를 모사한다.
- fixed_sequence 반복 시 출발 위치가 비었으면 부품을 다시 공급한다(respawn_for_fixed_loop).
- 스레드 안전을 위해 모든 상태 조회와 변경은 RLock으로 보호한다.
"""

from __future__ import annotations

import copy
import importlib.util
import json
import math
import sys
import threading
from pathlib import Path
from types import ModuleType

import numpy as np

CODE_ROOT = Path(__file__).resolve().parent.parent

TABLE_Z_MM = 0.0
GRIP_PICK_RADIUS_MM = 25.0
RESPAWN_CLEAR_RADIUS_MM = 30.0
DEFAULT_CAMERA_Z_MM = 620.0
DEFAULT_CAMERA_FOV_DEG = 45.0
DEFAULT_CAMERA_ASPECT = 1.333

_INITIAL_OBJECTS: tuple[dict, ...] = (
    {
        "id": "sim_cyl_1",
        "no": 1,
        "class": "원통",
        "score": 1.0,
        "x_mm": 100.0,
        "y_mm": -180.0,
        "z_top_mm": 40.0,
        "height_mm": 40.0,
        "long_mm": 40.0,
        "short_mm": 40.0,
        "size_mm": 40.0,
        "yaw_deg": 0.0,
        "round": True,
        "target": False,
    },
    {
        "id": "sim_dice_1",
        "no": 2,
        "class": "주사위",
        "score": 1.0,
        "x_mm": 90.0,
        "y_mm": -305.0,
        "z_top_mm": 44.0,
        "height_mm": 44.0,
        "long_mm": 45.0,
        "short_mm": 45.0,
        "size_mm": 45.0,
        "yaw_deg": 0.0,
        "round": False,
        "target": False,
    },
    {
        "id": "sim_cyl_2",
        "no": 3,
        "class": "원통",
        "score": 1.0,
        "x_mm": 100.0,
        "y_mm": -430.0,
        "z_top_mm": 40.0,
        "height_mm": 40.0,
        "long_mm": 40.0,
        "short_mm": 40.0,
        "size_mm": 40.0,
        "yaw_deg": 0.0,
        "round": True,
        "target": False,
    },
)

_INITIAL_AUTO_OBSTACLES: tuple[dict, ...] = (
    {
        "id": "obs_auto_1",
        "source": "auto",
        "kind": "box",
        "label": "감지 장애물 1",
        "x_mm": 245.0,
        "y_mm": -290.0,
        "z_base_mm": 0.0,
        "width_x_mm": 60.0,
        "width_y_mm": 90.0,
        "height_mm": 110.0,
        "yaw_deg": 0.0,
        "enabled": True,
    },
)

_INITIAL_OBJECT_BY_ID: dict[str, dict] = {obj["id"]: obj for obj in _INITIAL_OBJECTS}
_MOD_CACHE: dict[Path, ModuleType] = {}


def _resolve_file(root: Path, rel: str) -> Path:
    cand = Path(root) / rel
    if cand.exists():
        return cand
    fallback = CODE_ROOT / rel
    if fallback.exists():
        return fallback
    raise FileNotFoundError(f"필수 파일을 찾을 수 없습니다: {rel}")


def _load_mod(path: Path, tag: str, extra_sys_paths: tuple[Path, ...] = ()) -> ModuleType:
    key = path.resolve()
    if key in _MOD_CACHE:
        return _MOD_CACHE[key]
    for p in extra_sys_paths:
        ps = str(p.resolve())
        if ps not in sys.path:
            sys.path.insert(0, ps)
    name = f"_d9_tsim_{tag}_{abs(hash(key))}"
    spec = importlib.util.spec_from_file_location(name, key)
    if spec is None or spec.loader is None:
        raise ImportError(f"모듈을 불러올 수 없습니다: {key}")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    _MOD_CACHE[key] = mod
    return mod


def _load_deps(root: Path):
    rv = _load_mod(_resolve_file(root, "robot/robot_view.py"), "robot_view")
    rio_path = _resolve_file(root, "robot/robot_io.py")
    rio = _load_mod(rio_path, "robot_io", (rio_path.parent,))
    pe = _load_mod(_resolve_file(root, "robot/pick_engine.py"), "pick_engine", (rio_path.parent,))
    return rv, rio, pe


def _fallback_limits(rio):
    return rio.Limits(
        practice=True,
        ip=None,
        z_min_mm=15.0,
        workspace_mm=((0.0, 450.0), (-480.0, -100.0), (15.0, 320.0)),
        speed_max_mm_s=20.0,
        timeout_s=60.0,
        tool_rotation_deg=(180.0, 0.0, -76.456),
        home_joints_deg=(-64.944, -68.737, -58.843, -118.825, 103.193, -78.942),
        home_pose=rio.Pose(20.976, -313.841, 473.433, (-162.458, -20.655, -76.456)),
        tool_offset_mm=172.0,
        travel_z_mm=140.0,
    )


def _read_json(path: Path) -> dict | None:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else None
    except (OSError, UnicodeDecodeError, ValueError):
        return None


def _load_camera(root: Path, limits) -> dict:
    """T_base_cam.json·intrinsics.json을 읽고, 없으면 작업 범위 상공 고정 카메라로 대체한다."""
    t_json = _read_json(root / "config" / "T_base_cam.json")
    k_json = _read_json(root / "config" / "intrinsics.json")
    if t_json is not None and k_json is not None:
        try:
            t = np.asarray(t_json["T_base_cam"], dtype=float)
            fx, fy = float(k_json["fx"]), float(k_json["fy"])
            cx, cy = float(k_json["cx"]), float(k_json["cy"])
            if t.shape == (4, 4) and fx > 0 and fy > 0 and cy > 0:
                return {
                    "position": [round(float(a), 1) + 0.0 for a in t[:3, 3]],
                    "look": [round(float(a), 4) + 0.0 for a in t[:3, 2]],
                    "up": [round(float(-a), 4) + 0.0 for a in t[:3, 1]],
                    "fov_deg": round(math.degrees(2.0 * math.atan(cy / fy)), 1),
                    "aspect": round(cx / cy, 3),
                    "on_wrist": t_json.get("setup") == "eye_in_hand",
                }
        except (KeyError, TypeError, ValueError):
            pass

    (x_lo, x_hi), (y_lo, y_hi), _ = limits.workspace_mm
    return {
        "position": [round(0.5 * (x_lo + x_hi), 1) + 0.0, round(0.5 * (y_lo + y_hi), 1) + 0.0, DEFAULT_CAMERA_Z_MM],
        "look": [0.0, 0.0, -1.0],
        "up": [0.0, 1.0, 0.0],
        "fov_deg": DEFAULT_CAMERA_FOV_DEG,
        "aspect": DEFAULT_CAMERA_ASPECT,
        "on_wrist": False,
    }


def _point_inside_obs_xy(x_mm: float, y_mm: float, obs: dict, tol_mm: float = 0.0) -> bool:
    cx = float(obs["x_mm"])
    cy = float(obs["y_mm"])
    kind = str(obs.get("kind") or "box")
    wx = float(obs["width_x_mm"])
    wy = wx if kind == "cylinder" else float(obs.get("width_y_mm", wx))
    hx = 0.5 * max(0.0, wx)
    hy = 0.5 * max(0.0, wy)
    yaw_deg = float(obs.get("yaw_deg", 0.0))
    dx = x_mm - cx
    dy = y_mm - cy
    if yaw_deg != 0.0:
        rad = math.radians(yaw_deg)
        c, s = math.cos(rad), math.sin(rad)
        lx = dx * c + dy * s
        ly = -dx * s + dy * c
    else:
        lx, ly = dx, dy
    if kind == "cylinder":
        return math.hypot(lx, ly) <= hx + tol_mm
    return abs(lx) <= hx + tol_mm and abs(ly) <= hy + tol_mm


class SimWorld:
    """오프라인 디지털 트윈 시뮬레이션 상태 머신."""

    def __init__(self, root: Path, limits=None) -> None:
        self.root = Path(root)
        self._lock = threading.RLock()
        self._rv, self._rio, self._pe = _load_deps(self.root)
        if limits is None:
            robot_json = self.root / "config" / "robot.json"
            try:
                limits = self._rio.load_limits(robot_json) if robot_json.exists() else _fallback_limits(self._rio)
            except SystemExit:
                limits = _fallback_limits(self._rio)
        self.limits = limits
        self._dh = self._rv.load_dh()
        self._to_flange, home_joints = self._pe._flange_from_tip(
            self._rv, self._dh, not self.limits.practice, self.limits
        )
        if home_joints is None:
            if getattr(self.limits, "home_joints_deg", None) is not None:
                home_joints = np.asarray(self.limits.home_joints_deg, dtype=float)
            else:
                home_joints = np.asarray(
                    getattr(self._rio, "PRACTICE_HOME_JOINTS", (0.0, -90.0, 90.0, -90.0, -90.0, 0.0)),
                    dtype=float,
                )
        self._home_joints = [round(float(j), 3) + 0.0 for j in home_joints]
        self._inv_to_flange = np.linalg.inv(self._to_flange)
        self._camera = _load_camera(self.root, self.limits)

        self._table_z_mm = TABLE_Z_MM
        self._current_joints: list[float] = []
        self._current_pose: list[float] = []
        self._gripper_open = True
        self._held_object_id: str | None = None
        self._carry_dz_mm = 0.0
        self._objects: list[dict] = []
        self._auto_obstacles: list[dict] = []
        self._respawn_seq = 0
        self.reset()

    def _pose_from_joints(self, joints_deg: list[float] | tuple[float, ...]) -> list[float]:
        tip_mat = self._rv.link_frames(self._dh, joints_deg)[6] @ self._inv_to_flange
        return [round(float(v), 2) + 0.0 for v in self._rv.matrix_pose(tip_mat)]

    def _landing_surface_z(self, x_mm: float, y_mm: float, obstacles: list[dict]) -> float:
        z_surface = self._table_z_mm
        for obs in obstacles:
            if not isinstance(obs, dict) or not obs.get("enabled", True):
                continue
            if _point_inside_obs_xy(x_mm, y_mm, obs):
                obs_top = float(obs["z_base_mm"]) + float(obs["height_mm"])
                if obs_top > z_surface:
                    z_surface = obs_top
        return z_surface

    def _snapshot_unlocked(self) -> dict:
        return {
            "current_joints": list(self._current_joints),
            "current_pose": list(self._current_pose),
            "gripper_open": self._gripper_open,
            "held_object_id": self._held_object_id,
            "objects": [dict(obj) for obj in self._objects],
            "auto_obstacles": [dict(obs) for obs in self._auto_obstacles],
            "table_z_mm": self._table_z_mm,
            "camera": copy.deepcopy(self._camera),
        }

    def reset(self) -> dict:
        with self._lock:
            self._table_z_mm = TABLE_Z_MM
            self._current_joints = list(self._home_joints)
            self._current_pose = self._pose_from_joints(self._current_joints)
            self._gripper_open = True
            self._held_object_id = None
            self._carry_dz_mm = 0.0
            self._objects = [dict(obj) for obj in _INITIAL_OBJECTS]
            self._auto_obstacles = [dict(obs) for obs in _INITIAL_AUTO_OBSTACLES]
            self._respawn_seq = 0
            return self._snapshot_unlocked()

    def snapshot(self) -> dict:
        with self._lock:
            return self._snapshot_unlocked()

    def held_carry_dz_mm(self) -> float:
        with self._lock:
            return round(float(self._carry_dz_mm), 2) + 0.0

    def set_live_joints(self, joints_deg: list[float] | tuple[float, ...]) -> dict:
        with self._lock:
            self._current_joints = [round(float(j), 3) + 0.0 for j in joints_deg]
            self._current_pose = self._pose_from_joints(self._current_joints)
            if self._held_object_id is not None:
                held_obj = next((o for o in self._objects if o["id"] == self._held_object_id), None)
                if held_obj is not None:
                    wx, wy, wz = self._current_pose[0], self._current_pose[1], self._current_pose[2]
                    held_obj["x_mm"] = round(wx, 2) + 0.0
                    held_obj["y_mm"] = round(wy, 2) + 0.0
                    min_top = self._table_z_mm + float(held_obj["height_mm"])
                    held_obj["z_top_mm"] = round(max(min_top, wz + self._carry_dz_mm), 2) + 0.0
            return self._snapshot_unlocked()

    def tip_positions_for_joints(self, joints_list: list[list[float]]) -> list[tuple[float, float, float]]:
        positions: list[tuple[float, float, float]] = []
        for q in joints_list:
            tip_mat = self._rv.link_frames(self._dh, q)[6] @ self._inv_to_flange
            p = tip_mat[:3, 3]
            positions.append((float(p[0]), float(p[1]), float(p[2])))
        return positions

    def flange_pose_from_joints(self, joints_deg: list[float] | tuple[float, ...]) -> list[float]:
        flange_mat = self._rv.link_frames(self._dh, joints_deg)[6]
        return [round(float(v), 2) + 0.0 for v in self._rv.matrix_pose(flange_mat)]

    def set_gripper_state(self, action: str, *, all_obstacles: list[dict] | None = None) -> dict:
        norm = str(action or "").strip().lower()
        if norm not in ("open", "close"):
            raise ValueError(f"지원하지 않는 그리퍼 동작입니다: {action}")
        with self._lock:
            pose = list(self._current_pose)
            joints = list(self._current_joints)
        wp = {
            "name": f"그리퍼 {norm}",
            "x_mm": pose[0],
            "y_mm": pose[1],
            "z_mm": pose[2],
            "rx_deg": pose[3],
            "ry_deg": pose[4],
            "rz_deg": pose[5],
            "gripper_action": norm,
        }
        self.apply_waypoint(wp, joints, all_obstacles=all_obstacles)
        return self.snapshot()

    def apply_waypoint(
        self,
        wp: dict,
        joints_deg: list[float] | tuple[float, ...],
        *,
        all_obstacles: list[dict] | None = None,
    ) -> None:
        with self._lock:
            self._current_joints = [round(float(j), 3) + 0.0 for j in joints_deg]
            fk_pose = self._pose_from_joints(self._current_joints)
            pose_keys = ("x_mm", "y_mm", "z_mm", "rx_deg", "ry_deg", "rz_deg")
            self._current_pose = [
                round(float(wp[k]), 2) + 0.0 if k in wp and wp[k] is not None else fk_pose[i]
                for i, k in enumerate(pose_keys)
            ]
            wx, wy, wz = self._current_pose[0], self._current_pose[1], self._current_pose[2]
            action = str(wp.get("gripper_action") or "").strip().lower()

            if action == "close":
                self._gripper_open = False
                if self._held_object_id is None:
                    best_obj = None
                    best_key = None
                    pref_id = wp.get("object_id")
                    for obj in self._objects:
                        xy_dist = math.hypot(float(obj["x_mm"]) - wx, float(obj["y_mm"]) - wy)
                        z_top = float(obj["z_top_mm"])
                        z_base = z_top - float(obj["height_mm"])
                        if xy_dist <= GRIP_PICK_RADIUS_MM and (z_base - GRIP_PICK_RADIUS_MM <= wz <= z_top + GRIP_PICK_RADIUS_MM):
                            key = (xy_dist, 0 if obj["id"] == pref_id else 1, abs(wz - z_top))
                            if best_key is None or key < best_key:
                                best_key = key
                                best_obj = obj
                    if best_obj is not None:
                        self._held_object_id = str(best_obj["id"])
                        self._carry_dz_mm = float(best_obj["z_top_mm"]) - wz
            elif action == "open":
                self._gripper_open = True
                if self._held_object_id is not None:
                    held_obj = next((o for o in self._objects if o["id"] == self._held_object_id), None)
                    if held_obj is not None:
                        obstacles = self._auto_obstacles if all_obstacles is None else all_obstacles
                        z_surface = self._landing_surface_z(wx, wy, obstacles)
                        held_obj["x_mm"] = round(wx, 2) + 0.0
                        held_obj["y_mm"] = round(wy, 2) + 0.0
                        held_obj["z_top_mm"] = round(z_surface + float(held_obj["height_mm"]), 2) + 0.0
                    self._held_object_id = None
                    self._carry_dz_mm = 0.0
            elif self._held_object_id is not None:
                held_obj = next((o for o in self._objects if o["id"] == self._held_object_id), None)
                if held_obj is not None:
                    held_obj["x_mm"] = round(wx, 2) + 0.0
                    held_obj["y_mm"] = round(wy, 2) + 0.0
                    min_top = self._table_z_mm + float(held_obj["height_mm"])
                    held_obj["z_top_mm"] = round(max(min_top, wz + self._carry_dz_mm), 2) + 0.0

    def _resolve_respawn_source(self, step: dict) -> tuple[float, float, dict | None, str | None] | None:
        obj_id = str(step.get("object_id") or "").strip() or None
        step_obj = step.get("object") if isinstance(step.get("object"), dict) else None
        if obj_id is None and step_obj is not None and step_obj.get("id"):
            obj_id = str(step_obj["id"])
        template = step_obj or (_INITIAL_OBJECT_BY_ID.get(obj_id) if obj_id else None)

        pick_xy = step.get("pick_xy")
        if isinstance(pick_xy, (list, tuple)) and len(pick_xy) >= 2:
            return float(pick_xy[0]), float(pick_xy[1]), template, obj_id
        if step_obj is not None and "x_mm" in step_obj and "y_mm" in step_obj:
            return float(step_obj["x_mm"]), float(step_obj["y_mm"]), template, obj_id
        if "pick_x_mm" in step and "pick_y_mm" in step:
            return float(step["pick_x_mm"]), float(step["pick_y_mm"]), template, obj_id
        if template is not None and "x_mm" in template and "y_mm" in template:
            return float(template["x_mm"]), float(template["y_mm"]), template, obj_id
        return None

    def respawn_for_fixed_loop(self, steps: list[dict]) -> None:
        with self._lock:
            for step in steps:
                if not isinstance(step, dict):
                    continue
                if str(step.get("action") or "pick_place") != "pick_place":
                    continue
                resolved = self._resolve_respawn_source(step)
                if resolved is None:
                    continue
                src_x, src_y, template, obj_id = resolved

                already_present = any(
                    o["id"] != self._held_object_id
                    and math.hypot(float(o["x_mm"]) - src_x, float(o["y_mm"]) - src_y) <= RESPAWN_CLEAR_RADIUS_MM
                    for o in self._objects
                )
                if already_present:
                    continue

                default_tpl = {
                    "id": obj_id or f"sim_respawn_{self._respawn_seq + 1}",
                    "no": len(self._objects) + 1,
                    "class": "원통",
                    "score": 1.0,
                    "height_mm": 40.0,
                    "long_mm": 40.0,
                    "short_mm": 40.0,
                    "size_mm": 40.0,
                    "yaw_deg": 0.0,
                    "round": True,
                    "target": False,
                }
                base = {**default_tpl, **template} if template is not None else default_tpl
                height_mm = float(base.get("height_mm", 40.0))
                base["x_mm"] = round(src_x, 2) + 0.0
                base["y_mm"] = round(src_y, 2) + 0.0
                base["z_top_mm"] = round(self._table_z_mm + height_mm, 2) + 0.0
                base["target"] = False

                # 같은 id의 비파지 물체가 목적지에 놓여 있으면 원위치로 되돌려 다음 루프가 막히지 않게 한다.
                existing_idx = next(
                    (i for i, o in enumerate(self._objects) if o["id"] == obj_id and o["id"] != self._held_object_id),
                    None,
                )
                if existing_idx is not None:
                    base["id"] = self._objects[existing_idx]["id"]
                    base["no"] = self._objects[existing_idx].get("no", existing_idx + 1)
                    self._objects[existing_idx] = base
                else:
                    existing_ids = {o["id"] for o in self._objects}
                    if obj_id and obj_id not in existing_ids:
                        base["id"] = obj_id
                    else:
                        self._respawn_seq += 1
                        base["id"] = f"sim_respawn_{self._respawn_seq}"
                    base["no"] = len(self._objects) + 1
                    self._objects.append(base)
