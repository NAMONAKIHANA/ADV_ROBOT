"""ADV_ROBOT 시연 앱 — 설정 파일을 읽어 점검하고, 촬영 → 검출 → 경로 → 확인 → 동작으로 물체를 집어 옮긴다.

실행: python app.py real       (카메라, HCR-3A, 그리퍼. 조가 스스로 실행한다)
- 이 컴퓨터(127.0.0.1)에서만 열린다. 화면은 app/ 폴더, API는 /api/ 아래다
- 로봇은 화면의 「동작」(경로 검사 통과 + 비상정지 확인 + 확인 번호)과 「촬영 대기 자세로 보내기」에서만 움직인다
- 한 번에 한 요청만 실행한다. 실행 중 다른 요청은 「실행 중」으로 거절한다
- 놓을 곳은 클래스마다 place.json의 한 자리다. 앱은 그 파일을 고치지 않는다
- 「동작」 한 번마다 demo_log.csv에 한 줄을 더한다
"""

import argparse
import base64
import copy
import csv
import importlib
import importlib.util
import json
import math
import socket
import subprocess
import sys
import threading
import time
import traceback
import webbrowser
from concurrent.futures import ThreadPoolExecutor
from contextlib import suppress
from datetime import datetime
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from types import ModuleType
from typing import ClassVar
from urllib.parse import parse_qs, urlparse
from uuid import uuid4

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE / folder) for folder in ("camera", "robot", "twin", "tools")]
import gripper_tools
import operations
import pick_engine
import readiness

ROOT = HERE
APP_DIR = HERE / "app"
HOST = "127.0.0.1"
PORT = 8765
CAMERA_IP = "192.168.23.203"
GRIPPER_QUIET_S = 5.0
BODY_MAX = 64 * 1024
STEP_BODY_MAX = 41 * 1024 * 1024
BUSY = "실행 중입니다. 지금 실행이 끝난 뒤 다시 누르세요."
NOT_CONFIRMED = "확인이 빠졌습니다. 비상정지 버튼 옆에 사람이 있는지 확인하고 다시 누르세요. 로봇은 움직이지 않았습니다."
SIM_WAYPOINT_S = 0.01
SIM_ANIMATE_SPEED_MM_S = 160.0
SIM_ANIMATE_TICK_S = 0.03
SIM_GRIPPER_PAUSE_S = 0.25
AUTO_REMAINING_RADIUS_MM = 50.0
START_POSE_TOL_DEG = 5.0
HELD_ABORT_GUIDE = "물체를 잡은 채 중단되었습니다. 펜던트로 안전 위치에서 그리퍼를 열어 물체를 치운 뒤 장면 촬영으로 상태를 갱신하세요."
DEFAULT_GRIPPER = {
    "tip": [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 172.0], [0.0, 0.0, 0.0, 1.0]],
    "length_mm": 172.0,
    "jaw_offset_deg": 0.0,
    "open_mm": 111.9,
    "closed_mm": 35.0,
    "thick_mm": 8.0,
    "width_mm": 14.0,
    "jaw_length_mm": 28.0,
    "body_length_mm": 125.0,
    "body_diameter_mm": 99.0,
    "base_length_mm": 69.0,
    "base_diameter_mm": 80.0,
    "arm_overhang_mm": 12.0,
}


def _twin_obstacles_mod() -> ModuleType:
    return importlib.import_module("twin_obstacles")


def _twin_planner_mod() -> ModuleType:
    return importlib.import_module("twin_planner")


def _twin_sim_mod() -> ModuleType:
    return importlib.import_module("twin_sim")


def _obstacles_signature(obstacles: list[dict]) -> tuple:
    sig = []
    for obs in obstacles:
        if not isinstance(obs, dict):
            continue
        sig.append((
            str(obs.get("id") or ""),
            str(obs.get("source") or ""),
            str(obs.get("kind") or "box"),
            round(float(obs.get("x_mm", 0.0)), 1),
            round(float(obs.get("y_mm", 0.0)), 1),
            round(float(obs.get("z_base_mm", 0.0)), 1),
            round(float(obs.get("width_x_mm", 0.0)), 1),
            round(float(obs.get("width_y_mm", 0.0)), 1),
            round(float(obs.get("height_mm", 0.0)), 1),
            round(float(obs.get("yaw_deg", 0.0)), 1),
            bool(obs.get("enabled", True)),
        ))
    sig.sort()
    return tuple(sig)


def _objects_signature(objects: list[dict]) -> tuple:
    sig = []
    for obj in objects:
        if not isinstance(obj, dict):
            continue
        sig.append((
            str(obj.get("id") or ""),
            str(obj.get("class") or ""),
            round(float(obj.get("x_mm", 0.0)), 1),
            round(float(obj.get("y_mm", 0.0)), 1),
            round(float(obj.get("z_top_mm", 0.0)), 1),
            round(float(obj.get("height_mm", 0.0)), 1),
            round(float(obj.get("long_mm", obj.get("size_mm", 0.0))), 1),
            round(float(obj.get("short_mm", obj.get("size_mm", 0.0))), 1),
            round(float(obj.get("yaw_deg", 0.0)), 1),
            bool(obj.get("round", False)),
        ))
    sig.sort()
    return tuple(sig)


def _path_signature(safe_path: list[dict]) -> tuple:
    return tuple(
        (
            str(wp.get("name") or ""),
            round(float(wp.get("x_mm", 0.0)), 2),
            round(float(wp.get("y_mm", 0.0)), 2),
            round(float(wp.get("z_mm", 0.0)), 2),
            round(float(wp.get("rx_deg", 0.0)), 2),
            round(float(wp.get("ry_deg", 0.0)), 2),
            round(float(wp.get("rz_deg", 0.0)), 2),
            round(float(wp.get("speed_mm_s", 0.0)), 3),
            str(wp.get("gripper_action") or "").strip().lower(),
            int(wp.get("step_index", 0)),
            str(wp.get("object_id") or ""),
            bool(wp.get("is_detour", False)),
        )
        for wp in (safe_path or [])
        if isinstance(wp, dict)
    )


def _place_from_req(req: dict, table_z_mm: float) -> tuple[float, float, float, str | None]:
    place = req.get("place") if isinstance(req.get("place"), dict) else {}
    px = float(place.get("x_mm", req.get("place_x_mm", req.get("x_mm"))))
    py = float(place.get("y_mm", req.get("place_y_mm", req.get("y_mm"))))
    z_surface = float(place.get("z_surface_mm", place.get("z_mm", req.get("z_surface_mm", req.get("place_z_mm", table_z_mm)))))
    landing_id = place.get("landing_obstacle_id", req.get("landing_obstacle_id"))
    return px, py, z_surface, (str(landing_id) if landing_id else None)


def _compact_plan_for_confirm(plan: dict) -> dict:
    return {k: v for k, v in plan.items() if k != "token"}


def _match_wp_joints(idx: int, wp_count: int, path_joints: list[list[float]], fallback: list[float]) -> list[float]:
    if not path_joints:
        return list(fallback)
    if wp_count <= 1 or idx <= 0:
        return list(path_joints[0])
    if idx >= wp_count - 1:
        return list(path_joints[-1])
    pos = int(round(idx * (len(path_joints) - 1) / (wp_count - 1)))
    pos = max(0, min(len(path_joints) - 1, pos))
    return list(path_joints[pos])


def _split_path_joints_by_waypoints(
    safe_path: list[dict],
    path_joints: list[list[float]],
    tip_positions: list[tuple[float, float, float]],
) -> list[int]:
    wp_count = len(safe_path)
    if wp_count == 0:
        return []
    n = min(len(path_joints), len(tip_positions))
    if n <= 1:
        return [0] * wp_count
    indices: list[int] = [0]
    cursor = 0
    for idx in range(1, wp_count):
        wp = safe_path[idx]
        tx = float(wp["x_mm"])
        ty = float(wp["y_mm"])
        tz = float(wp["z_mm"])
        best_f = cursor
        best_d = math.inf
        for f in range(cursor, n):
            px, py, pz = tip_positions[f]
            d = math.sqrt((px - tx) ** 2 + (py - ty) ** 2 + (pz - tz) ** 2)
            if d < best_d:
                best_d = d
                best_f = f
            elif best_d <= 2.0 and d > best_d + 0.5:
                break
        if idx == wp_count - 1:
            best_f = n - 1
        indices.append(best_f)
        cursor = best_f
    return indices


def _safe_float(raw) -> float | None:
    try:
        val = float(raw)
    except (TypeError, ValueError):
        return None
    return val if math.isfinite(val) else None


def _summarize_csv_logs(root: Path, moved: int, real: bool) -> dict:
    demo_path = Path(root) / "logs" / "demo_log.csv"
    app_path = Path(root) / "logs" / "app_log.csv"

    demo_total = 0
    demo_completed = 0
    demo_by_class: dict[str, int] = {}
    demo_times: list[float] = []
    demo_recent: list[dict] = []
    if demo_path.exists():
        try:
            with demo_path.open(encoding="utf-8-sig", newline="") as f:
                reader = csv.DictReader(f)
                fields = set(reader.fieldnames or ())
                rows = list(reader) if "결과" in fields else []
            demo_total = len(rows)
            for row in rows:
                done = (row.get("결과") or "").strip() == "완주"
                if done:
                    demo_completed += 1
                    cls = (row.get("물체") or "").strip() or "기타"
                    demo_by_class[cls] = demo_by_class.get(cls, 0) + 1
                    t_val = _safe_float(row.get("전체_s"))
                    if t_val is None:
                        parts = [_safe_float(row.get(col)) for col in ("촬영_s", "검출_s", "좌표변환_s", "모션+DO_s")]
                        if all(p is not None for p in parts):
                            t_val = sum(parts)
                    if t_val is not None:
                        demo_times.append(t_val)
            demo_recent = []
            for row in rows[-5:]:
                total_raw = (row.get("전체_s") or "").strip()
                if not total_raw:
                    parts = [_safe_float(row.get(col)) for col in ("촬영_s", "검출_s", "좌표변환_s", "모션+DO_s")]
                    if all(p is not None for p in parts):
                        total_raw = f"{sum(parts):.1f}"
                demo_recent.append({
                    "time": row.get("시각") or "",
                    "mode": row.get("모드") or "",
                    "result": row.get("결과") or "",
                    "object": row.get("물체") or "",
                    "total_s": total_raw,
                })
        except (OSError, UnicodeDecodeError, csv.Error):
            pass

    app_total = 0
    app_completed = 0
    app_times: list[float] = []
    if app_path.exists():
        try:
            with app_path.open(encoding="utf-8-sig", newline="") as f:
                reader = csv.DictReader(f)
                fields = set(reader.fieldnames or ())
                rows = list(reader) if "completed" in fields else []
            app_total = len(rows)
            for row in rows:
                done = (row.get("completed") or "").strip().lower() == "true"
                if done:
                    app_completed += 1
                    t_val = _safe_float(row.get("actual_total_s"))
                    if t_val is not None:
                        app_times.append(t_val)
        except (OSError, UnicodeDecodeError, csv.Error):
            pass

    return {
        "ok": True,
        "mode": "real" if real else "sim",
        "moved": moved,
        "demo_total": demo_total,
        "demo_completed": demo_completed,
        "demo_failed": demo_total - demo_completed,
        "demo_by_class": demo_by_class,
        "demo_avg_total_s": round(sum(demo_times) / len(demo_times), 2) if demo_times else None,
        "demo_recent": demo_recent,
        "app_total": app_total,
        "app_completed": app_completed,
        "app_failed": app_total - app_completed,
        "app_avg_actual_s": round(sum(app_times) / len(app_times), 2) if app_times else None,
    }


class TwinRunner:
    """디지털 트윈 실행·반복·일시정지(확인 대기)·즉시 중단 백그라운드 워커."""

    def __init__(self, app: "App") -> None:
        self.app = app
        self._motion_lock = threading.Lock()
        self._cond = threading.Condition()
        self._worker: threading.Thread | None = None
        self._state = "idle"
        self._stop_requested = False
        self._loop_mode = "single"
        self._loop_current = 0
        self._loop_total = 0
        self._step_index = 0
        self._step_total = 0
        self._waypoint_index = 0
        self._current_joints: list[float] | None = None
        self._held_object_id: str | None = None
        self._held_carry_dz_mm: float | None = None
        self._sim_animate = False
        self._gripper_known_open = False
        self._pending_confirm: dict | None = None
        self._paused_scene: dict | None = None
        self._resume_payload: dict | None = None
        self._cycle: dict | None = None
        self._message = ""
        self._error = ""

    def is_active(self) -> bool:
        with self._cond:
            return self._state in ("running", "paused_for_confirm")

    def is_paused(self) -> bool:
        with self._cond:
            return self._state == "paused_for_confirm"

    def is_running(self) -> bool:
        with self._cond:
            return self._state == "running"

    def paused_scene(self) -> dict | None:
        with self._cond:
            if self._state != "paused_for_confirm" or self._paused_scene is None:
                return None
            return copy.deepcopy(self._paused_scene)

    def status(self) -> dict:
        with self._cond:
            cur_joints = list(self._current_joints) if self._current_joints is not None else None
            out = {
                "ok": True,
                "state": self._state,
                "stop_requested": self._stop_requested,
                "loop_mode": self._loop_mode,
                "loop_current": self._loop_current,
                "loop_total": self._loop_total,
                "step_index": self._step_index,
                "step_total": self._step_total,
                "waypoint_index": self._waypoint_index,
                "current_joints": cur_joints,
                "current_flange_pose": None,
                "held_object_id": self._held_object_id,
                "held_carry_dz_mm": self._held_carry_dz_mm,
                "pending_confirm": copy.deepcopy(self._pending_confirm) if self._pending_confirm is not None else None,
                "message": self._message,
                "error": self._error,
            }
        flange_joints = cur_joints
        if flange_joints is None and not self.app.real and self.app.sim is not None:
            flange_joints = list(self.app.sim.snapshot()["current_joints"])
        if flange_joints is not None:
            try:
                out["current_flange_pose"] = (
                    self.app.sim.flange_pose_from_joints(flange_joints)
                    if (not self.app.real and self.app.sim is not None)
                    else _twin_planner_mod().flange_pose_from_joints(self.app.root, flange_joints)
                )
            except Exception:
                out["current_flange_pose"] = None
        return out

    def clear_held_state(self) -> None:
        with self._cond:
            if self._state in ("running", "paused_for_confirm"):
                return
            self._held_object_id = None
            self._held_carry_dz_mm = None
            self._gripper_known_open = False

    def reset_idle(self) -> None:
        with self._cond:
            if self._state in ("running", "paused_for_confirm"):
                return
            self._state = "idle"
            self._stop_requested = False
            self._loop_mode = "single"
            self._loop_current = 0
            self._loop_total = 0
            self._step_index = 0
            self._step_total = 0
            self._waypoint_index = 0
            self._current_joints = None
            self._held_object_id = None
            self._held_carry_dz_mm = None
            self._sim_animate = False
            self._pending_confirm = None
            self._paused_scene = None
            self._resume_payload = None
            self._message = ""
            self._error = ""

    def _is_stop_requested(self) -> bool:
        with self._cond:
            return self._stop_requested

    def _interruptible_wait(self, seconds: float) -> bool:
        if seconds <= 0:
            return not self._is_stop_requested()
        deadline = time.monotonic() + seconds
        with self._cond:
            while not self._stop_requested:
                left = deadline - time.monotonic()
                if left <= 0:
                    return True
                self._cond.wait(timeout=min(left, 0.1))
            return False

    def start(self, token: str, body: dict) -> dict:
        if not self._motion_lock.acquire(blocking=False):
            raise Reply(BUSY, 409)
        try:
            self.app._check_real_motion_preflight()
            with self.app.twin_state_lock:
                plan_record = self.app.vault.peek(token)
                if plan_record is None:
                    raise Reply("확인 번호가 없거나 만료·사용되었거나 장애물이 변경되었습니다. 경로를 다시 계획하세요.", 400)
                has_pick = any(
                    str(w.get("gripper_action") or "").strip().lower() == "close"
                    for w in (plan_record.get("safe_path") or [])
                )
                with self._cond:
                    if self.app.real and self._held_object_id is not None and has_pick:
                        raise Reply(HELD_ABORT_GUIDE, 409)
                plan_record = self.app._consume_token_checked_unlocked(token)
                if plan_record is None:
                    raise Reply("확인 번호가 없거나 만료·사용되었거나 장애물이 변경되었습니다. 경로를 다시 계획하세요.", 400)
                initial_obs_sig = _obstacles_signature(self.app._combined_obstacles_unlocked())
                initial_obj_sig = _objects_signature(self.app._current_objects_unlocked())
            req = dict(plan_record.get("req") or {})
            loop_mode = str(body.get("loop_mode") or req.get("loop_mode") or (
                "fixed_sequence" if req.get("action") == "macro" else "single"
            ))
            raw_repeat = body.get("repeat_count", req.get("repeat_count", 1))
            try:
                repeat_count = max(1, int(raw_repeat))
            except (TypeError, ValueError):
                raise Reply("반복 횟수는 1 이상의 정수여야 합니다.", 400) from None

            if loop_mode == "auto_remaining":
                default_rescan = True
            else:
                default_rescan = bool(self.app.real and repeat_count > 1)
            rescan_each_loop = bool(body.get("rescan_each_loop", req.get("rescan_each_loop", default_rescan)))
            sim_respawn = bool(body.get("sim_respawn", req.get("sim_respawn", False)))
            sim_auto_continue = bool(body.get("sim_auto_continue", req.get("sim_auto_continue", False)))
            sim_animate = bool(body.get("sim_animate", req.get("sim_animate", False)))
            step_total = len(req.get("steps") or [req]) if req.get("action") == "macro" and loop_mode != "auto_remaining" else 1

            with self._cond:
                self._state = "running"
                self._stop_requested = False
                self._loop_mode = loop_mode
                self._loop_current = 1
                self._loop_total = 0 if loop_mode == "auto_remaining" else repeat_count
                self._step_index = 0
                self._step_total = step_total
                self._waypoint_index = 0
                self._sim_animate = sim_animate
                self._gripper_known_open = False
                self._pending_confirm = None
                self._paused_scene = None
                self._resume_payload = None
                self._message = "실행을 시작합니다."
                self._error = ""
                worker = threading.Thread(
                    target=self._run,
                    args=(
                        plan_record,
                        loop_mode,
                        repeat_count,
                        rescan_each_loop,
                        sim_respawn,
                        sim_auto_continue,
                        initial_obs_sig,
                        initial_obj_sig,
                    ),
                    daemon=True,
                    name="twin-runner",
                )
                self._worker = worker
                worker.start()
        except BaseException:
            self._motion_lock.release()
            raise
        return {"ok": True, "started": True}

    def resume(self, token: str, override_plan_token: str | None = None, sim_animate: bool | None = None) -> dict:
        with self._cond:
            if self._state != "paused_for_confirm" or self._pending_confirm is None:
                raise Reply("재개 대기 중인 작업이 없습니다.", 409)
            expected_token = self._pending_confirm["token"]
            if not token or token != expected_token:
                raise Reply("확인 번호가 맞지 않습니다. 현재 대기 중인 작업의 확인 번호로 다시 시도하세요.", 400)

        override_tok = (override_plan_token or "").strip() or None
        self.app._check_real_motion_preflight()
        with self.app.twin_state_lock:
            if override_tok is not None:
                chosen = self.app._consume_token_checked_unlocked(override_tok)
                if chosen is None:
                    raise Reply("수정된 우회 경로 확인 번호가 유효하지 않거나 만료되었습니다. 경로를 다시 계획하세요.", 400)
                self.app._discard_token_unlocked(expected_token)
            else:
                chosen = self.app._consume_token_checked_unlocked(expected_token)
                if chosen is None:
                    raise Reply("장애물 변경 등으로 확인 번호가 만료되었습니다. 경로를 다시 계획하세요.", 400)

            with self._cond:
                if self._state != "paused_for_confirm" or self._pending_confirm is None or self._pending_confirm["token"] != expected_token:
                    raise Reply("작업 상태가 변경되어 재개할 수 없습니다.", 409)
                if sim_animate is not None:
                    self._sim_animate = bool(sim_animate)
                self._pending_confirm = None
                self._paused_scene = None
                self._resume_payload = {"action": "resume", "plan": chosen}
                self._state = "running"
                self._message = "작업을 재개합니다."
                self._cond.notify_all()
        return {"ok": True, "resumed": True}

    def request_stop(self) -> dict:
        stale_token = None
        with self._cond:
            self._stop_requested = True
            state = self._state
            if state == "paused_for_confirm":
                if self._pending_confirm is not None:
                    stale_token = self._pending_confirm.get("token")
                    self._pending_confirm = None
                self._paused_scene = None
                self._resume_payload = {"action": "stop"}
                self._message = "중단을 요청했습니다."
                self._cond.notify_all()
            elif state == "running":
                self._message = "현재 구간이 끝나면 정지합니다..."
                self._cond.notify_all()
        if stale_token:
            self.app.vault.consume(stale_token)
        return {"ok": True, "stopping": True, "state": state}

    def stop_and_join(self, timeout: float = 2.0) -> None:
        self.request_stop()
        with self._cond:
            worker = self._worker
        if worker is not None and worker.is_alive() and worker is not threading.current_thread():
            worker.join(timeout=timeout)

    def _finish(self, state: str, message: str = "", error: str = "") -> None:
        stale_token = None
        if state == "error":
            self._log_cycle("실패", error or message)
        elif state == "stopped":
            self._log_cycle("중단", message)
        with self._cond:
            if self.app.real and state in ("stopped", "error") and self._held_object_id is not None:
                if HELD_ABORT_GUIDE not in message:
                    message = f"{message} {HELD_ABORT_GUIDE}".strip()
                if state == "error" and HELD_ABORT_GUIDE not in error:
                    error = f"{error} {HELD_ABORT_GUIDE}".strip()
            if self._pending_confirm is not None:
                stale_token = self._pending_confirm.get("token")
            self._pending_confirm = None
            self._paused_scene = None
            self._resume_payload = None
            self._state = state
            self._message = message
            self._error = error
            self._cond.notify_all()
        if stale_token:
            self.app.vault.consume(stale_token)

    def _wait_for_confirm(
        self,
        reason: str,
        token: str,
        plan_result: dict,
        *,
        next_object: dict | None,
        loop_idx: int,
        step_idx: int,
        paused_scene: dict,
        place: dict | None = None,
    ) -> dict | None:
        pending = {
            "token": token,
            "reason": reason,
            "plan": _compact_plan_for_confirm(plan_result),
            "next_object": next_object,
            "place": copy.deepcopy(place) if place is not None else None,
            "loop_index": loop_idx,
            "step_index": step_idx,
        }
        with self._cond:
            if self._stop_requested:
                discard_tok = token
            else:
                discard_tok = None
                self._state = "paused_for_confirm"
                self._pending_confirm = pending
                self._paused_scene = paused_scene
                self._resume_payload = None
                self._message = reason
                self._cond.notify_all()
                while not self._stop_requested and self._resume_payload is None:
                    self._cond.wait(timeout=0.2)
                self._paused_scene = None
                if self._stop_requested or (self._resume_payload and self._resume_payload.get("action") == "stop"):
                    if self._pending_confirm is not None:
                        discard_tok = self._pending_confirm.get("token")
                    self._pending_confirm = None
                    self._resume_payload = None
                else:
                    payload = self._resume_payload
                    self._resume_payload = None
                    self._state = "running"
                    return payload.get("plan")
        if discard_tok:
            self.app.vault.consume(discard_tok)
        return None

    def _known_objects(self) -> list[dict]:
        if not self.app.real and self.app.sim is not None:
            return [dict(o) for o in self.app.sim.snapshot()["objects"]]
        with self.app.twin_state_lock:
            return [dict(o) for o in self.app._twin_objects_cache]

    def _cycle_name(self, plan_record: dict, objects: list[dict]) -> str:
        path = plan_record.get("safe_path") or []
        ids = [str(w.get("object_id")) for w in path if str(w.get("gripper_action") or "").strip().lower() == "close"]
        known = {str(o.get("id")): str(o.get("class") or "") for o in objects}
        return "·".join(dict.fromkeys(known.get(i) or "미확인" for i in ids))

    def _exec_cycle(self, plan_record: dict, robot_io, robot, gripper, limits) -> bool:
        objects = self._known_objects()
        self._cycle = {
            "name": self._cycle_name(plan_record, objects), "began": time.monotonic(), "moved": self.app.moved, "reached": -1,
            "path": plan_record.get("safe_path") or [], "objects": objects, "obstacles": self.app._combined_obstacles(),
        }
        done = self._exec_plan(plan_record, robot_io, robot, gripper, limits)
        if done:
            self._log_cycle("완주", "")
        return done

    def _log_cycle(self, result: str, reason: str) -> None:
        cycle, self._cycle = self._cycle, None
        count = self.app.moved - cycle["moved"] if cycle else 0
        if (result == "완주" and not count) or (result == "중단" and cycle is None):
            return
        seconds, when = time.monotonic() - cycle["began"] if cycle else None, datetime.now()
        try:
            operations.log_run(self.app.root, self.app.real, cycle["name"] if cycle else "", result, reason, count, seconds, when)
        except (OSError, ValueError) as error:
            print(f"작업 기록을 저장하지 못했습니다: {error}", file=sys.stderr)
        if result != "실패":
            return
        with self._cond:
            held = self._held_object_id
        self.app.save_incident("operator", when, lambda: {
            "object": cycle["name"] if cycle else "", "reason": reason, "seconds": None if seconds is None else round(seconds, 1),
            "path": cycle["path"] if cycle else [], "reached": cycle["reached"] if cycle else -1, "holding": held is not None,
            "objects": cycle["objects"] if cycle else self._known_objects(),
            "obstacles": cycle["obstacles"] if cycle else self.app._combined_obstacles(),
        })

    def _exec_plan(self, plan_record: dict, robot_io, robot, gripper, limits) -> bool:
        safe_path = plan_record.get("safe_path") or []
        path_joints = plan_record.get("path_joints") or []
        if not safe_path:
            return True
        wp_count = len(safe_path)
        fallback_q = (
            list(self.app.sim.snapshot()["current_joints"])
            if not self.app.real and self.app.sim is not None
            else (list(self._current_joints) if self._current_joints is not None else list(limits.home_joints_deg or (0.0,) * 6))
        )
        wait_s = pick_engine.gripper_wait_s(self.app.root) if self.app.real else 0.0

        if self.app.real:
            self.app._check_real_motion_preflight(as_runtime=True)
            if path_joints:
                planned_start_q = path_joints[0]
                live_start_q = [float(j) for j in robot.joints_deg()]
                max_diff = max(abs(a - b) for a, b in zip(live_start_q, planned_start_q))
                if max_diff > START_POSE_TOL_DEG:
                    raise RuntimeError(
                        f"로봇 현재 자세가 계획 시작 자세와 다릅니다(관절 차이 최대 {max_diff:.1f}°, 허용 {START_POSE_TOL_DEG:.1f}°). "
                        "경로를 다시 계획하세요."
                    )

        # pick_place 하강 전 그리퍼가 닫혀 있을 수 있으므로 열림 상태를 보장한다(pick_engine.execute와 동일).
        if self.app.real and any(str(w.get("gripper_action") or "").strip().lower() == "close" for w in safe_path):
            with self._cond:
                need_open = (self._held_object_id is None) and (not self._gripper_known_open)
            if need_open:
                if self._is_stop_requested():
                    return False
                gripper.release()
                with self._cond:
                    self._gripper_known_open = True
                if not self._interruptible_wait(wait_s):
                    return False

        sim_animate = False
        tip_positions: list[tuple[float, float, float]] = []
        wp_frames: list[int] = []
        if not self.app.real:
            with self._cond:
                sim_animate = bool(self._sim_animate)
            if sim_animate and path_joints:
                tip_positions = self.app.sim.tip_positions_for_joints(path_joints)
                wp_frames = _split_path_joints_by_waypoints(safe_path, path_joints, tip_positions)

        for idx, wp in enumerate(safe_path):
            if self._is_stop_requested():
                return False
            if not self.app.real and sim_animate and wp_frames:
                wp_joints = list(path_joints[wp_frames[idx]])
            else:
                wp_joints = _match_wp_joints(idx, wp_count, path_joints, fallback_q)
            if self.app.real:
                pose = robot_io.Pose(
                    float(wp["x_mm"]),
                    float(wp["y_mm"]),
                    float(wp["z_mm"]),
                    (float(wp["rx_deg"]), float(wp["ry_deg"]), float(wp["rz_deg"])),
                )
                req_speed = _safe_float(wp.get("speed_mm_s"))
                cap = float(limits.speed_max_mm_s)
                speed = cap if req_speed is None or req_speed <= 0.0 else min(req_speed, cap)
                robot_io.move_to(robot, limits, pose, speed, xy_free=False)
                self._cycle["reached"] = idx
                if self._is_stop_requested():
                    return False
                try:
                    live_q = [round(float(j), 3) + 0.0 for j in robot.joints_deg()]
                except Exception:
                    live_q = wp_joints
                grip_act = str(wp.get("gripper_action") or "").strip().lower()
                if grip_act == "close":
                    gripper.grip()
                    with self._cond:
                        self._held_object_id = wp.get("object_id")
                        self._gripper_known_open = False
                    if not self._interruptible_wait(wait_s):
                        return False
                elif grip_act == "open":
                    with self._cond:
                        was_holding = self._held_object_id is not None
                    gripper.release()
                    with self._cond:
                        self._held_object_id = None
                        self._gripper_known_open = True
                    if was_holding:
                        with self.app.twin_state_lock:
                            self.app.moved += 1
                    if not self._interruptible_wait(wait_s):
                        return False
                with self._cond:
                    self._waypoint_index = idx
                    self._step_index = int(wp.get("step_index", 0))
                    self._current_joints = live_q
                    self._message = f"이동 중: {wp.get('name', idx + 1)}"
                fallback_q = live_q
            else:
                if sim_animate and wp_frames and idx >= 1:
                    prev_f = wp_frames[idx - 1]
                    cur_f = wp_frames[idx]
                    seg_q = path_joints[prev_f : cur_f + 1]
                    seg_p = tip_positions[prev_f : cur_f + 1]
                    if len(seg_q) >= 2:
                        cum_t = [0.0]
                        for k in range(1, len(seg_q)):
                            d_mm = math.dist(seg_p[k - 1], seg_p[k])
                            max_jdiff = max(abs(float(a) - float(b)) for a, b in zip(seg_q[k - 1], seg_q[k]))
                            dt = max(d_mm / SIM_ANIMATE_SPEED_MM_S, max_jdiff / 120.0)
                            cum_t.append(cum_t[-1] + dt)
                        total_t = cum_t[-1]
                        if total_t > 1e-6:
                            t_cur = 0.0
                            k_idx = 0
                            while t_cur < total_t - 1e-6:
                                if self._is_stop_requested():
                                    return False
                                step_dt = min(SIM_ANIMATE_TICK_S, total_t - t_cur)
                                t_next = t_cur + step_dt
                                while k_idx + 1 < len(cum_t) - 1 and cum_t[k_idx + 1] < t_next:
                                    k_idx += 1
                                t0 = cum_t[k_idx]
                                t1 = cum_t[k_idx + 1]
                                alpha = 1.0 if t1 <= t0 else max(0.0, min(1.0, (t_next - t0) / (t1 - t0)))
                                q0 = seg_q[k_idx]
                                q1 = seg_q[k_idx + 1]
                                q_interp = [float(a) + (float(b) - float(a)) * alpha for a, b in zip(q0, q1)]
                                snap = self.app.sim.set_live_joints(q_interp)
                                carry_dz = self.app.sim.held_carry_dz_mm()
                                with self._cond:
                                    self._current_joints = list(snap["current_joints"])
                                    self._held_object_id = snap["held_object_id"]
                                    self._held_carry_dz_mm = carry_dz
                                    self._message = f"시뮬레이션: {wp.get('name', idx + 1)}"
                                if not self._interruptible_wait(step_dt):
                                    return False
                                t_cur = t_next
                prev_held = self.app.sim.snapshot()["held_object_id"]
                all_obs = self.app._combined_obstacles()
                self.app.sim.apply_waypoint(wp, wp_joints, all_obstacles=all_obs)
                self._cycle["reached"] = idx
                snap = self.app.sim.snapshot()
                carry_dz = self.app.sim.held_carry_dz_mm()
                grip_act = str(wp.get("gripper_action") or "").strip().lower()
                if grip_act == "open" and prev_held is not None:
                    with self.app.twin_state_lock:
                        self.app.moved += 1
                with self._cond:
                    self._waypoint_index = idx
                    self._step_index = int(wp.get("step_index", 0))
                    self._current_joints = list(snap["current_joints"])
                    self._held_object_id = snap["held_object_id"]
                    self._held_carry_dz_mm = carry_dz
                    self._message = f"시뮬레이션: {wp.get('name', idx + 1)}"
                if sim_animate and wp_frames:
                    if grip_act in ("close", "open"):
                        if not self._interruptible_wait(SIM_GRIPPER_PAUSE_S):
                            return False
                elif not self._interruptible_wait(SIM_WAYPOINT_S):
                    return False
        return not self._is_stop_requested()

    def _read_loop_scene(
        self,
        robot_io,
        robot,
        gripper,
        limits,
        *,
        do_scan: bool,
        loop_idx: int = 1,
    ) -> tuple[object, list[float], list[dict], list[dict], float, int] | None:
        if not self.app.real:
            snap = self.app.sim.snapshot()
            with self.app.twin_state_lock:
                self.app._twin_objects_cache = [dict(o) for o in snap["objects"]]
                self.app._table_z_mm = snap["table_z_mm"]
                auto_obs = [dict(o) for o in (self.app._auto_obstacles or snap["auto_obstacles"])]
                all_obs = self.app._combined_obstacles_unlocked(auto_override=auto_obs)
                epoch = self.app._scene_epoch
            rio = _twin_planner_mod()._load_deps(self.app.root)[1]
            p = snap["current_pose"]
            cur_pose = rio.Pose(p[0], p[1], p[2], (p[3], p[4], p[5]))
            return cur_pose, list(snap["current_joints"]), list(snap["objects"]), all_obs, float(snap["table_z_mm"]), epoch

        flange_pose = robot.tool_pose()
        cur_pose = robot_io.to_tip(limits, flange_pose)
        cur_joints = [float(j) for j in robot.joints_deg()]
        if do_scan:
            setup = self.app.camera_setup()
            if setup == "eye_in_hand":
                if limits.home_joints_deg is None:
                    raise Reply("촬영 대기 자세가 저장되어 있지 않습니다. python tools/setup_tools.py home real을 먼저 실행하세요.")
                diff = max(abs(a - b) for a, b in zip(cur_joints, limits.home_joints_deg))
                if diff > robot_io.HOME_TOL_DEG:
                    if self._is_stop_requested():
                        return None
                    with self.app.twin_state_lock:
                        home_objects = [dict(o) for o in self.app._twin_objects_cache]
                        home_table_z = float(self.app._table_z_mm)
                        home_obs = self.app._combined_obstacles_unlocked()
                        home_epoch = self.app._scene_epoch
                    planner = _twin_planner_mod()
                    home_plan = planner.plan_request(
                        {"action": "home"},
                        root=self.app.root,
                        limits=limits,
                        gripper=self.app._gripper_shape_safe(limits),
                        current_pose=cur_pose,
                        current_joints=cur_joints,
                        objects=home_objects,
                        obstacles=home_obs,
                        table_z_mm=home_table_z,
                        vault=self.app.vault,
                    )
                    if not home_plan.get("ok") or home_plan.get("status") == "blocked":
                        raise RuntimeError(
                            f"손목 카메라 재촬영 전 홈 복귀 경로가 차단되었습니다: {home_plan.get('reason') or '장애물 충돌'}"
                        )
                    if not self.app._bind_or_reject_token(home_plan.get("token"), home_epoch):
                        return None
                    if home_plan.get("status") == "detour_proposed":
                        reason = f"손목 카메라 재촬영 전 홈 복귀 우회 경로 확인이 필요합니다({home_plan.get('detour_summary')})."
                        paused_scene = {
                            "pose": cur_pose,
                            "joints": list(cur_joints),
                            "objects": home_objects,
                            "obstacles": home_obs,
                            "table_z_mm": home_table_z,
                        }
                        chosen_home = self._wait_for_confirm(
                            reason,
                            home_plan["token"],
                            home_plan,
                            next_object=None,
                            loop_idx=loop_idx,
                            step_idx=0,
                            paused_scene=paused_scene,
                        )
                        if chosen_home is None:
                            return None
                    else:
                        with self.app.twin_state_lock:
                            chosen_home = self.app._consume_token_checked_unlocked(home_plan["token"])
                        if chosen_home is None:
                            return None
                    if not self._exec_cycle(chosen_home, robot_io, robot, gripper, limits):
                        return None
                    flange_pose = robot.tool_pose()
                    cur_pose = robot_io.to_tip(limits, flange_pose)
                    cur_joints = [float(j) for j in robot.joints_deg()]
                    diff_after = max(abs(a - b) for a, b in zip(cur_joints, limits.home_joints_deg))
                    safe_home = chosen_home.get("safe_path") or []
                    at_home_pose = bool(safe_home) and math.dist(
                        (cur_pose.x_mm, cur_pose.y_mm, cur_pose.z_mm),
                        (float(safe_home[-1]["x_mm"]), float(safe_home[-1]["y_mm"]), float(safe_home[-1]["z_mm"])),
                    ) <= 5.0
                    if diff_after > robot_io.HOME_TOL_DEG and at_home_pose:
                        if self._is_stop_requested():
                            return None
                        robot_io.move_home(robot, limits)
                        if self._is_stop_requested():
                            return None
                        flange_pose = robot.tool_pose()
                        cur_pose = robot_io.to_tip(limits, flange_pose)
                        cur_joints = [float(j) for j in robot.joints_deg()]
            scan = _twin_obstacles_mod().scan_real_scene(
                self.app.root,
                self.app.camera,
                limits,
                joints_deg=cur_joints,
                camera_setup=setup,
                fallback_objects_csv=None,
            )
            objects = [dict(o) for o in scan.get("objects") or []]
            auto_obs = [dict(o) for o in scan.get("auto_obstacles") or []]
            table_z = float(scan.get("table_z_mm", 0.0))
            (x_lo, x_hi), (y_lo, y_hi), _ = limits.workspace_mm
            arm_warn = (setup == "eye_to_hand") and (x_lo <= cur_pose.x_mm <= x_hi) and (y_lo <= cur_pose.y_mm <= y_hi)
            with self.app.twin_state_lock:
                self.app._twin_objects_cache = objects
                self.app._auto_obstacles = auto_obs
                self.app._table_z_mm = table_z
                self.app._arm_in_view_warning = arm_warn
                self.app._has_scanned = True
                self.app._twin_scanned_real = True
                self.app._invalidate_vault_and_bump_epoch_unlocked()
                all_obs = self.app._combined_obstacles_unlocked()
                epoch = self.app._scene_epoch
        else:
            with self.app.twin_state_lock:
                objects = [dict(o) for o in self.app._twin_objects_cache]
                table_z = float(self.app._table_z_mm)
                all_obs = self.app._combined_obstacles_unlocked()
                epoch = self.app._scene_epoch
        return cur_pose, cur_joints, objects, all_obs, table_z, epoch

    def _run(
        self,
        initial_plan: dict,
        loop_mode: str,
        repeat_count: int,
        rescan_each_loop: bool,
        sim_respawn: bool,
        sim_auto_continue: bool,
        initial_obs_sig: tuple,
        initial_obj_sig: tuple,
    ) -> None:
        robot_io = None
        robot = None
        gripper = None
        try:
            if self.app.real:
                robot_io, limits = self.app._robot()
                robot = robot_io.connect(True, limits)
                gripper = pick_engine.connect_gripper(True, limits, robot, self.app.root, name=None)
            else:
                limits = self.app.sim.limits

            req = dict(initial_plan.get("req") or {})
            prev_obs_sig = initial_obs_sig
            prev_obj_sig = initial_obj_sig
            prev_path_sig = _path_signature(initial_plan.get("safe_path") or [])
            planner = _twin_planner_mod()

            # 루프 1: 이미 계획·승인된 경로 실행
            if not self._exec_cycle(initial_plan, robot_io, robot, gripper, limits):
                self._finish("stopped", message="작업을 중단했습니다.")
                return

            if loop_mode == "auto_remaining":
                placed_ids: set[str] = set()
                used_slots: list[tuple[float, float]] = []

                def record_placed(plan_rec: dict, fallback_xy: tuple[float, float] | None = None) -> None:
                    added_slot = False
                    for sr in plan_rec.get("step_results") or []:
                        if sr.get("action", "pick_place") != "pick_place":
                            continue
                        oid = sr.get("object_id")
                        if oid:
                            placed_ids.add(str(oid))
                        if sr.get("place_x_mm") is not None and sr.get("place_y_mm") is not None:
                            used_slots.append((float(sr["place_x_mm"]), float(sr["place_y_mm"])))
                            added_slot = True
                    if not added_slot and fallback_xy is not None:
                        used_slots.append(fallback_xy)

                with self.app.twin_state_lock:
                    init_table_z = float(self.app._table_z_mm)
                try:
                    init_px, init_py, _init_zs, _init_lid = _place_from_req(req, init_table_z)
                    init_fallback = (init_px, init_py)
                except (TypeError, ValueError):
                    init_fallback = None
                record_placed(initial_plan, init_fallback)

                loop_idx = 1
                while not self._is_stop_requested():
                    scene = self._read_loop_scene(robot_io, robot, gripper, limits, do_scan=True, loop_idx=loop_idx + 1)
                    if scene is None:
                        self._finish("stopped", message="작업을 중단했습니다.")
                        return
                    cur_pose, cur_joints, objects, all_obs, table_z, loop_epoch = scene
                    px, py, z_surface, landing_id = _place_from_req(req, table_z)
                    exclude_slots = [*used_slots, (px, py)]
                    remaining = [
                        o for o in objects
                        # 실장비 재스캔은 obj_1..N 번호를 다시 매기므로 placed_ids는 ID가 영속적인 sim 모드에서만 제외하고,
                        # 실장비/시뮬 모두 이미 사용한 모든 적재 슬롯 반경 내 물체를 제외한다.
                        if (self.app.real or str(o.get("id") or "") not in placed_ids)
                        and all(
                            math.hypot(float(o["x_mm"]) - sx, float(o["y_mm"]) - sy) > AUTO_REMAINING_RADIUS_MM
                            for sx, sy in exclude_slots
                        )
                    ]
                    if not remaining:
                        self._finish("done", message="남은 물체가 없습니다. 작업을 완료했습니다.")
                        return
                    remaining.sort(key=lambda o: (math.hypot(float(o["x_mm"]), float(o["y_mm"])), float(o["x_mm"]), float(o["y_mm"])))
                    next_obj = remaining[0]
                    loop_idx += 1
                    with self._cond:
                        self._loop_current = loop_idx
                        self._loop_total = loop_idx - 1 + len(remaining)
                    gripper_shape = self.app._gripper_shape_safe(limits)
                    free_slot, slot_err = planner.find_free_drop_slot(
                        next_obj,
                        px,
                        py,
                        z_surface,
                        landing_id,
                        objects,
                        all_obs,
                        root=self.app.root,
                        gripper=gripper_shape,
                        limits=limits,
                        table_z_mm=table_z,
                        rot=limits.tool_rotation_deg,
                        used_drop_slots=used_slots,
                    )
                    if free_slot is None:
                        self._finish("error", message="다음 물체 놓을 자리 없음", error=slot_err)
                        return
                    slot_x, slot_y = free_slot
                    next_place = {"x_mm": slot_x, "y_mm": slot_y, "z_surface_mm": z_surface, "landing_obstacle_id": landing_id}
                    next_req = {
                        "action": "pick_place",
                        "object_id": str(next_obj["id"]),
                        "object": next_obj,
                        "place": next_place,
                        "via_points": req.get("via_points") or [],
                        "speed_mm_s": req.get("speed_mm_s"),
                    }
                    next_plan = planner.plan_request(
                        next_req,
                        root=self.app.root,
                        limits=limits,
                        gripper=gripper_shape,
                        current_pose=cur_pose,
                        current_joints=cur_joints,
                        objects=objects,
                        obstacles=all_obs,
                        table_z_mm=table_z,
                        vault=self.app.vault,
                    )
                    if not next_plan.get("ok"):
                        self._finish("error", message="다음 물체 경로 계획 실패", error=next_plan.get("reason") or "경로 계획 실패")
                        return
                    if not self.app._bind_or_reject_token(next_plan.get("token"), loop_epoch):
                        self._finish("stopped", message="계획 중 장면이 변경되었습니다. 경로를 다시 계획하세요.")
                        return

                    new_obs_sig = _obstacles_signature(all_obs)
                    obs_changed = new_obs_sig != prev_obs_sig
                    prev_obs_sig = new_obs_sig
                    must_pause = self.app.real or (not sim_auto_continue)
                    if must_pause:
                        reason = (
                            f"다음 물체({next_obj.get('class', '물체')} {next_obj.get('id')}) 이동 전 확인이 필요합니다."
                        )
                        if obs_changed:
                            reason = f"장애물 변경이 감지되었습니다. {reason}"
                        if next_plan.get("status") == "detour_proposed":
                            reason = f"우회 경로가 제안되었습니다({next_plan.get('detour_summary')}). {reason}"
                        paused_scene = {
                            "pose": cur_pose,
                            "joints": list(cur_joints),
                            "objects": objects,
                            "obstacles": all_obs,
                            "table_z_mm": table_z,
                        }
                        chosen = self._wait_for_confirm(
                            reason,
                            next_plan["token"],
                            next_plan,
                            next_object=next_obj,
                            loop_idx=loop_idx,
                            step_idx=0,
                            paused_scene=paused_scene,
                            place=next_place,
                        )
                        if chosen is None:
                            self._finish("stopped", message="작업을 중단했습니다.")
                            return
                    else:
                        with self.app.twin_state_lock:
                            chosen = self.app._consume_token_checked_unlocked(next_plan["token"])
                        if chosen is None:
                            self._finish("stopped", message="장면이 변경되어 확인 번호가 만료되었습니다. 경로를 다시 계획하세요.")
                            return

                    if not self._exec_cycle(chosen, robot_io, robot, gripper, limits):
                        self._finish("stopped", message="작업을 중단했습니다.")
                        return
                    record_placed(chosen, (slot_x, slot_y))
                self._finish("stopped", message="작업을 중단했습니다.")
                return

            # fixed_sequence / single 반복 루프
            for loop_idx in range(2, repeat_count + 1):
                if self._is_stop_requested():
                    self._finish("stopped", message="작업을 중단했습니다.")
                    return
                with self._cond:
                    self._loop_current = loop_idx
                    self._loop_total = repeat_count
                    self._waypoint_index = 0
                if not self.app.real and sim_respawn:
                    self.app.sim.respawn_for_fixed_loop(req.get("steps") or [req])
                scene = self._read_loop_scene(robot_io, robot, gripper, limits, do_scan=rescan_each_loop, loop_idx=loop_idx)
                if scene is None:
                    self._finish("stopped", message="작업을 중단했습니다.")
                    return
                cur_pose, cur_joints, objects, all_obs, table_z, loop_epoch = scene
                gripper_shape = self.app._gripper_shape_safe(limits)
                next_plan = planner.plan_request(
                    req,
                    root=self.app.root,
                    limits=limits,
                    gripper=gripper_shape,
                    current_pose=cur_pose,
                    current_joints=cur_joints,
                    objects=objects,
                    obstacles=all_obs,
                    table_z_mm=table_z,
                    vault=self.app.vault,
                )
                if not next_plan.get("ok"):
                    self._finish("error", message=f"루프 {loop_idx} 경로 계획 실패", error=next_plan.get("reason") or "경로 계획 실패")
                    return
                if not self.app._bind_or_reject_token(next_plan.get("token"), loop_epoch):
                    self._finish("stopped", message="계획 중 장면이 변경되었습니다. 경로를 다시 계획하세요.")
                    return

                new_obs_sig = _obstacles_signature(all_obs)
                new_obj_sig = _objects_signature(objects)
                new_path_sig = _path_signature(next_plan.get("safe_path") or [])
                obs_changed = new_obs_sig != prev_obs_sig
                obj_changed = new_obj_sig != prev_obj_sig
                path_changed = new_path_sig != prev_path_sig
                prev_obs_sig = new_obs_sig
                prev_obj_sig = new_obj_sig
                is_detour = next_plan.get("status") == "detour_proposed"
                changed_any = is_detour or obs_changed or obj_changed or path_changed
                must_pause = changed_any if self.app.real else (not sim_auto_continue and changed_any)
                if must_pause:
                    if is_detour:
                        why = f"우회 경로({next_plan.get('detour_summary')})"
                    elif obs_changed:
                        why = "장애물 변경 감지"
                    elif obj_changed:
                        why = "물체 위치/구성 변경 감지"
                    else:
                        why = "이동 경로 변경 감지"
                    reason = f"루프 {loop_idx}/{repeat_count} 재실행 전 확인이 필요합니다: {why}"
                    paused_scene = {
                        "pose": cur_pose,
                        "joints": list(cur_joints),
                        "objects": objects,
                        "obstacles": all_obs,
                        "table_z_mm": table_z,
                    }
                    chosen = self._wait_for_confirm(
                        reason,
                        next_plan["token"],
                        next_plan,
                        next_object=None,
                        loop_idx=loop_idx,
                        step_idx=0,
                        paused_scene=paused_scene,
                    )
                    if chosen is None:
                        self._finish("stopped", message="작업을 중단했습니다.")
                        return
                else:
                    with self.app.twin_state_lock:
                        chosen = self.app._consume_token_checked_unlocked(next_plan["token"])
                    if chosen is None:
                        self._finish("stopped", message="장면이 변경되어 확인 번호가 만료되었습니다. 경로를 다시 계획하세요.")
                        return

                prev_path_sig = _path_signature(chosen.get("safe_path") or [])
                if not self._exec_cycle(chosen, robot_io, robot, gripper, limits):
                    self._finish("stopped", message="작업을 중단했습니다.")
                    return

            self._finish("done", message="작업을 완료했습니다.")
        except BaseException as exc:
            if self._is_stop_requested():
                self._finish("stopped", message="작업을 중단했습니다.")
            else:
                self._finish("error", message="실행 중 오류가 발생했습니다.", error=str(exc))
        finally:
            if gripper is not None:
                with suppress(Exception):
                    gripper.disconnect()
            if robot is not None:
                with suppress(Exception):
                    robot.close()
            self._motion_lock.release()


class Reply(Exception):
    """요청을 여기서 끝내고 학생 말 한 줄로 답한다(로봇·파일은 그대로)."""

    def __init__(self, reason: str, status: int = 200) -> None:
        super().__init__(reason)
        self.reason, self.status = reason, status


def _load(path: Path, name: str) -> ModuleType:
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise Reply(f"{path.as_posix()}가 없습니다.")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def photo_fill(img: np.ndarray | None, region: np.ndarray | None) -> str | None:
    """작업대에 펼친 사진에서 목표 물체를 들어낸 자리를 덮을 색(#rrggbb): 마스크 바깥 둘레 띠(폭 7 px)의 가운데 값.

    마스크(target_mask.png)가 없거나 비었거나 사진과 크기가 다르면 None이고, 그러면 디지털 트윈은 사진 속 물체를 옮기지 않는다.
    """
    if img is None or region is None or region.shape != img.shape[:2]:
        return None
    ring = (cv2.dilate(region, np.ones((15, 15), np.uint8)) > 0) & (region == 0)
    if not region.any() or not ring.any():
        return None
    b, g, r = (int(v) for v in np.median(img[ring], axis=0))
    return f"#{r:02x}{g:02x}{b:02x}"


def twin_objects(csv_path: Path, k: dict, t: np.ndarray, target_uv: tuple[float, float] | None) -> list[dict]:
    """objects.csv의 물체마다 베이스 좌표 (가운데 X, Y, 위Z), 크기, 긴 쪽 방향. depth가 없는 물체는 뺀다.

    디지털 트윈 그림용 근사다: 크기는 √넓이(px)를 mm로 바꾼 한 변, 방향은 사진의 긴 쪽 각도를 베이스로 옮긴 것.
    """
    if not csv_path.exists():
        return []

    def to_base(u: float, v: float, z: float) -> np.ndarray:
        return t[:3, :3] @ np.array([(u - k["cx"]) * z / k["fx"], (v - k["cy"]) * z / k["fy"], z]) + t[:3, 3]

    out = []
    with open(csv_path, encoding="utf-8") as f:
        for row in csv.DictReader(f):
            u, v, z_top, angle, area = (float(row[c]) for c in ("u", "v", "z_top_mm", "angle_deg", "area_px"))
            if not math.isfinite(z_top):
                continue
            c = to_base(u, v, z_top)
            a = math.radians(angle)
            d = to_base(u + 10 * math.cos(a), v + 10 * math.sin(a), z_top) - c
            out.append({
                "no": int(row["no"]), "class": row["class"], "score": float(row["score"]),
                "x_mm": round(float(c[0]), 1) + 0.0, "y_mm": round(float(c[1]), 1) + 0.0, "z_top_mm": round(float(c[2]), 1) + 0.0,
                "size_mm": round(math.sqrt(area) * z_top / k["fx"], 1), "yaw_deg": round(math.degrees(math.atan2(d[1], d[0])), 1) + 0.0,
                "target": target_uv is not None and abs(u - target_uv[0]) <= 1 and abs(v - target_uv[1]) <= 1,
            })
    return out


def _read_json(path: Path) -> dict | None:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def _table_area(root: Path) -> dict | None:
    data = _read_json(root / "config" / "table.json")
    try:
        x, y = ([float(v) for v in data[key]] for key in ("x_mm", "y_mm"))
    except (TypeError, KeyError, ValueError):
        return None
    if len(x) != 2 or len(y) != 2 or not all(map(math.isfinite, x + y)) or x[0] >= x[1] or y[0] >= y[1]:
        return None
    return {"x_mm": x, "y_mm": y}


def _status_reader(robot_io, ip: str):
    class StatusReader(robot_io.RealRobot):
        def _connect_bridge(self, ip: str) -> None:
            raise robot_io.SafetyError("상태 포트가 닫혀 있습니다.")

    return StatusReader(ip, False)


def _answers(ips: list[str]) -> list[bool]:
    pings = [subprocess.Popen(["ping", "-n", "1", "-w", "800", ip], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL) for ip in ips]
    return [b"TTL=" in p.communicate()[0] for p in pings]


def _confirmed(body: dict) -> None:
    if body.get("estop_ok") is not True or body.get("confirm") is not True:
        raise Reply(NOT_CONFIRMED)


class App:
    """요청 하나를 처리하는 함수들과 실행 사이에 남는 상태(옮긴 수)."""

    def __init__(self, root: Path, real: bool = True) -> None:
        self.root = Path(root)
        self.real = bool(real)
        self.lock = threading.Lock()
        self.twin_state_lock = threading.RLock()
        self.moved = 0
        self.target_path: Path | None = None
        self.timing_lock = threading.Lock()
        self.cycle_id = ""
        self.demo = datetime.now().strftime("%Y-%m-%d %H:%M")  # 앱을 켠 시각이 시연 하나의 이름이다
        self.demo_runs = 0
        self.stage_s: dict[str, float] = {}
        self.prepare_s = 0.0
        self.watch = None
        self.watch_lock = threading.Lock()
        self.gripper_seen: float | None = None
        self._unsafe_seen: frozenset[str] = frozenset()
        self._measured: dict | None = None
        self._shot: dict | None = None
        self._prepared: dict = {}
        self.archive_done = None
        self.frame_assets = None  # (회차 ID, 배열, 저장 작업). 첫 앱 촬영 전에는 find_cylinder.py가 저장한 파일을 읽는다.

        self._auto_obstacles: list[dict] = []
        self._manual_obstacles_cache: list[dict] | None = None
        self._twin_objects_cache: list[dict] = []
        self._table_z_mm = 0.0
        self._arm_in_view_warning = False
        self._has_scanned = False
        self._twin_scanned_real = False
        self._scene_epoch = 0
        self._token_epochs: dict[str, int] = {}
        self._vault = None
        self._manual_obstacles = None
        self._macros = None
        self.step_models = importlib.import_module("step_model").StepModelStore(self.root / "captures" / "step_models")
        self.saved_places = _twin_obstacles_mod().SavedPlaceStore(self.root / "captures" / "saved_places.json")

        if self.real:
            self.sim = None
            self.run_all = _load(self.root / "camera" / "2_run_all.py", "_adv_app_run_all")
            self.finder = _load(self.root / "camera" / "find_cylinder.py", "_adv_app_finder") if self.run_all.FIND_BY_HEIGHT else None
            self.camera_io = self.finder.dice_pick if self.finder else _load(self.root / "camera" / "dice_pick.py", "_adv_camera")
            self.camera = self.camera_io.CameraSession()
            self.archive = ThreadPoolExecutor(max_workers=1, thread_name_prefix="image-archive")
        else:
            self.run_all = None
            self.finder = None
            self.camera_io = None
            self.camera = None
            self.archive = None
            self.sim = _twin_sim_mod().SimWorld(self.root)
            snap = self.sim.snapshot()
            self._auto_obstacles = [dict(o) for o in snap["auto_obstacles"]]
            self._twin_objects_cache = [dict(o) for o in snap["objects"]]
            self._table_z_mm = float(snap["table_z_mm"])
            tobs = _twin_obstacles_mod()
            self._manual_obstacles = tobs.ManualObstacleStore(self.root / "captures" / "manual_obstacles.json")
            self._manual_obstacles_cache = [dict(o) for o in self._manual_obstacles.load()]
            self._macros = tobs.MacroStore(self.root / "captures" / "macros.json")
            self._vault = _twin_planner_mod().PlanVault()

        self.twin_runner = TwinRunner(self)

    @property
    def vault(self):
        with self.twin_state_lock:
            if self._vault is None:
                self._vault = _twin_planner_mod().PlanVault()
            return self._vault

    @vault.setter
    def vault(self, value) -> None:
        with self.twin_state_lock:
            self._vault = value

    @property
    def manual_obstacles(self):
        with self.twin_state_lock:
            if self._manual_obstacles is None:
                self._manual_obstacles = _twin_obstacles_mod().ManualObstacleStore(
                    self.root / "captures" / "manual_obstacles.json"
                )
            return self._manual_obstacles

    @manual_obstacles.setter
    def manual_obstacles(self, value) -> None:
        with self.twin_state_lock:
            self._manual_obstacles = value
            self._manual_obstacles_cache = None
            self._scene_epoch += 1
            self._token_epochs.clear()
            if self._vault is not None:
                self._vault.invalidate_all()

    @property
    def macros(self):
        with self.twin_state_lock:
            if self._macros is None:
                self._macros = _twin_obstacles_mod().MacroStore(
                    self.root / "captures" / "macros.json"
                )
            return self._macros

    @macros.setter
    def macros(self, value) -> None:
        with self.twin_state_lock:
            self._macros = value

    def close(self) -> None:
        self.twin_runner.stop_and_join(timeout=2.0)
        try:
            if self.camera is not None:
                self.camera.close()
        finally:
            with self.watch_lock:
                if self.watch is not None:
                    self.watch.close()
                    self.watch = None
            if self.archive is not None:
                self.archive.shutdown()

    # ---------- 경로·파일 ----------

    def _robot(self):
        robot_io = pick_engine.load_robot_io(self.root)
        return robot_io, robot_io.load_limits(self.root / "config" / "robot.json")

    def _limits_safe(self):
        if not self.real and self.sim is not None:
            return self.sim.limits
        return self._robot()[1]

    def _gripper_shape_safe(self, limits) -> dict:
        try:
            gripper, _why = pick_engine.gripper_shape(self.root, not limits.practice, limits)
            if gripper is not None:
                return gripper
        except (SystemExit, OSError, KeyError, ValueError):
            pass
        return copy.deepcopy(DEFAULT_GRIPPER)

    def camera_setup(self) -> str:
        t_json = _read_json(self.root / "config" / "T_base_cam.json") or {}
        setup = t_json.get("setup")
        if setup in ("eye_to_hand", "eye_in_hand"):
            return setup
        return "eye_to_hand" if not self.real else "eye_in_hand"

    def _get_manual_obstacles_unlocked(self) -> list[dict]:
        if self._manual_obstacles_cache is None:
            self._manual_obstacles_cache = [dict(o) for o in self.manual_obstacles.load()]
        return [dict(o) for o in self._manual_obstacles_cache]

    def _current_objects_unlocked(self) -> list[dict]:
        if not self.real and self.sim is not None:
            return [dict(o) for o in self.sim.snapshot()["objects"]]
        return [dict(o) for o in self._twin_objects_cache]

    def _combined_obstacles_unlocked(self, auto_override: list[dict] | None = None) -> list[dict]:
        auto = [dict(o) for o in (self._auto_obstacles if auto_override is None else auto_override)]
        return auto + self._get_manual_obstacles_unlocked()

    def _combined_obstacles(self, auto_override: list[dict] | None = None) -> list[dict]:
        with self.twin_state_lock:
            return self._combined_obstacles_unlocked(auto_override=auto_override)

    def _invalidate_vault_and_bump_epoch_unlocked(self) -> None:
        self._scene_epoch += 1
        self._token_epochs.clear()
        self.vault.invalidate_all()

    def _bind_or_reject_token(self, token: str | None, expected_epoch: int) -> bool:
        if not token:
            return True
        with self.twin_state_lock:
            if self._scene_epoch != expected_epoch:
                self.vault.consume(token)
                self._token_epochs.pop(token, None)
                return False
            self._token_epochs[token] = expected_epoch
            return True

    def _consume_token_checked_unlocked(self, token: str) -> dict | None:
        if not token:
            return None
        if token in self._token_epochs and self._token_epochs[token] != self._scene_epoch:
            self.vault.consume(token)
            self._token_epochs.pop(token, None)
            return None
        self._token_epochs.pop(token, None)
        return self.vault.consume(token)

    def _discard_token_unlocked(self, token: str | None) -> None:
        if not token:
            return
        self._token_epochs.pop(token, None)
        self.vault.consume(token)

    def _stages(self) -> list[tuple[str, Path, list[str], list[Path]]]:
        return [
            (name, (self.root / folder).resolve(), args, [(self.root / out).resolve() for out in outs])
            for name, folder, args, outs in self.run_all.stage_plan()  # 4단계(모션)는 pick_engine이 한다
        ]

    # ---------- 점검 ----------

    def state(self, _body: dict) -> dict:
        return {
            "ok": True,
            "real": self.real,
            "mode": "real" if self.real else "sim",
            "busy": self.lock.locked() or self.twin_runner.is_active(),
            "moved": self.moved,
            "capture_needs_enter": self.real and self.finder is None,
        }

    def _watch_live_joints_nonblocking(self, robot_io) -> list[float] | None:
        """이미 연결된 STATUS_PORT(self.watch)에서 블로킹 없이 최신 관절값을 읽는다."""
        with self.watch_lock:
            watch = self.watch
        if watch is None:
            return None
        try:
            latest = getattr(watch, "_latest", None)
            lock = getattr(watch, "_lock", None)
            if isinstance(latest, dict) and lock is not None:
                with lock:
                    item = latest.get("motion/joint/position")
                if item is None or time.monotonic() - float(item[0]) > float(getattr(robot_io, "STATUS_STALE_S", 1.0)):
                    return None
                raw = item[1]
            else:
                raw = watch.status("motion/joint/position")
            if isinstance(raw, dict):
                names = getattr(robot_io, "JOINT_NAMES", ("base", "shoulder", "elbow", "wrist1", "wrist2", "wrist3"))
                if all(k in raw for k in names):
                    return [float(raw[k]) for k in names]
                pos = raw.get("position")
                if isinstance(pos, (list, tuple)) and len(pos) == 6:
                    return [float(v) for v in pos]
        except Exception:
            return None
        return None

    def _safe_ik_reach_map(self, limits, table_z_mm: float) -> dict | None:
        try:
            return _twin_planner_mod().compute_ik_reach_map(self.root, limits, table_z_mm=table_z_mm, step_mm=15.0)
        except Exception:
            return None

    def _safe_flange_pose(self, joints_deg: list[float] | tuple[float, ...] | None, fallback_home=None) -> list[float] | None:
        if joints_deg is not None and len(joints_deg) == 6:
            try:
                if not self.real and self.sim is not None:
                    return self.sim.flange_pose_from_joints(joints_deg)
                return _twin_planner_mod().flange_pose_from_joints(self.root, joints_deg)
            except Exception:
                pass
        if fallback_home is not None:
            return [
                round(float(fallback_home.x_mm), 2) + 0.0,
                round(float(fallback_home.y_mm), 2) + 0.0,
                round(float(fallback_home.z_mm), 2) + 0.0,
                round(float(fallback_home.rotation_deg[0]), 2) + 0.0,
                round(float(fallback_home.rotation_deg[1]), 2) + 0.0,
                round(float(fallback_home.rotation_deg[2]), 2) + 0.0,
            ]
        return None

    def link(self, _body: dict) -> dict:
        if not self.real:
            gripper = "open" if self.sim.snapshot()["gripper_open"] else "closed"
            return {"ok": True, "robot": True, "camera": True, "gripper": gripper}
        robot_io, limits = self._robot()
        robot, camera = _answers([limits.ip, CAMERA_IP])
        with self.watch_lock:
            gripper = self._gripper_state(self._gripper_inputs(robot_io, limits.ip, robot))
            self._watch_safety(robot_io)
        if gripper == "open" and not self.twin_runner.is_active():
            self.twin_runner.clear_held_state()
        return {"ok": True, "robot": robot, "camera": camera, "gripper": gripper}

    def _watch_safety(self, robot_io) -> None:
        latest, lock = getattr(self.watch, "_latest", None), getattr(self.watch, "_lock", None)
        if not isinstance(latest, dict) or lock is None:
            return
        with lock:
            item = latest.get("status/operation")
        if item is None or not isinstance(item[1], dict) or time.monotonic() - item[0] > robot_io.STATUS_STALE_S:
            return
        labels = {"isCollision": "충돌", "emergencyButtonStatus": "비상정지", "emergencySWStatus": "비상정지",
                  "safeguardEvent": "안전 정지", "malfunctionEvent": "고장"}
        unsafe = {key: item[1][key] for key, safe in robot_io.SAFE_OPERATION.items() if key in item[1] and item[1][key] != safe}
        kinds = frozenset(labels[key] for key in unsafe)
        for kind in sorted(kinds - self._unsafe_seen):
            detail = ", ".join(f"{key}={value}" for key, value in unsafe.items() if labels[key] == kind)
            try:
                operations.log_event(self.root, kind, detail)
            except OSError as error:
                print(f"로봇 안전 신호를 기록하지 못했습니다: {error}", file=sys.stderr)
        self._unsafe_seen = kinds

    def _gripper_inputs(self, robot_io, ip: str, robot_up: bool) -> list[int] | None:
        try:
            if robot_up and self.watch is None:
                socket.create_connection((ip, robot_io.STATUS_PORT), timeout=1).close()
                self.watch = _status_reader(robot_io, ip)
            if robot_up:
                return self.watch.status("monitor/io/digital")["input"][:3]
        except (OSError, robot_io.SafetyError):
            pass
        if self.watch is not None:
            self.watch.close()
            self.watch = None
        return None

    def _gripper_state(self, inputs: list[int] | None) -> str:
        if inputs is None:
            self.gripper_seen = None
            return "unknown"
        if any(inputs):
            self.gripper_seen = time.monotonic()
            return "open" if inputs[0] else "closed"
        if self.gripper_seen is not None and time.monotonic() - self.gripper_seen < GRIPPER_QUIET_S:
            return "moving"
        return "off"

    def check(self, _body: dict) -> dict:
        items = readiness.run_all(self.root, self.real)
        failed = sum(r["status"] == "fail" for r in items)
        return {"ok": failed == 0, "items": items, "passed": sum(r["status"] == "ok" for r in items), "failed": failed, "total": len(items)}

    def check_camera(self, _body: dict) -> dict:
        """촬영을 시작한 뒤에는 앱이 사용하는 카메라 연결을 확인한다."""
        if not self.real:
            return {"ip": "sim", "state": "connected", "frame_invalidated": False}
        camera = self.camera_io
        report = {"ip": camera.CAMERA_IP}
        try:
            unchanged = self.camera.check()
        except camera.CameraNotFound as error:
            return {**report, "state": "disconnected", "reason": str(error), "frame_invalidated": self._discard_frame()}
        except ImportError as error:
            return {**report, "state": "error", "reason": f"Mech-Eye SDK를 불러오지 못했습니다: {error}",
                    "frame_invalidated": self._discard_frame()}
        except (camera.SafetyError, OSError, RuntimeError) as error:
            return {**report, "state": "error", "reason": str(error), "frame_invalidated": self._discard_frame()}
        return {**report, "state": "connected", "frame_invalidated": not unchanged and self._discard_frame()}

    def _discard_frame(self) -> bool:
        if self.frame_assets is None or not self.frame_assets[1]:
            return False
        pick_engine.discard()
        self.frame_assets = (self.cycle_id, {}, {})
        return True

    def _camera_before_motion(self) -> str:
        try:
            if self.camera.check(reconnect=False):
                return ""
            reason = "촬영에 사용한 카메라 연결이 끊겼습니다."
        except (self.camera_io.SafetyError, ImportError, OSError, RuntimeError) as error:
            reason = f"촬영에 사용한 카메라 연결을 확인할 수 없습니다: {error}"
        self._discard_frame()
        return f"{reason} 다시 촬영하세요."

    def _remember_shot(self, color, depth, quality: dict | None = None) -> None:
        if color is not None:
            self._shot = {"at": datetime.now(), "color": color, "depth": depth, "valid_target": (quality or {}).get("target_bbox_valid_fraction")}

    def save_incident(self, source: str, when: datetime, collect) -> None:
        try:
            data, shot = collect(), self._shot if self.real else None
            keep = ("x_mm", "y_mm", "z_mm")
            path = [{"name": str(w.get("name") or f"경유점 {i}"), **{k: _safe_float(w.get(k)) for k in keep},
                     "grip": {"close": "닫기", "open": "열기"}.get(str(w.get("gripper_action") or "").strip().lower(), str(w.get("gripper") or ""))}
                    for i, w in enumerate(data["path"], 1)]
            shape = ("x_mm", "y_mm", "width_x_mm", "width_y_mm", "long_mm", "short_mm", "size_mm", "yaw_deg")
            brief = lambda item, name: {"name": name, "round": item.get("kind") == "cylinder" or bool(item.get("round")),
                                        **{k: _safe_float(item[k]) for k in shape if item.get(k) is not None}}
            operations.save_incident(self.root, when, self.real, source, {
                **data, "path": path, "box": [list(axis) for axis in (self._robot()[1] if self.real else self.sim.limits).workspace_mm[:2]],
                "objects": [brief(o, str(o.get("class") or o.get("name") or "물체")) for o in data["objects"]],
                "obstacles": [brief(o, str(o.get("label") or "장애물")) for o in data["obstacles"] if o.get("enabled", True)],
                "shot": None if shot is None else {"time": shot["at"].strftime("%Y-%m-%d %H:%M:%S"), "age_s": round((when - shot["at"]).total_seconds(), 1), "valid_target": shot["valid_target"]},
            }, shot and shot["color"], shot and shot["depth"])
        except Exception as error:
            print(f"실패 기록을 저장하지 못했습니다: {error}", file=sys.stderr)

    def incidents(self, _body: dict) -> dict:
        return operations.incident_list(self.root)

    def incident(self, body: dict) -> dict:
        found = operations.incident_detail(self.root, str(body.get("id") or ""))
        if found is None:
            raise Reply("실패 기록을 찾지 못했습니다. 오래된 기록은 지워졌을 수 있습니다.", 404)
        return found

    def _record_timing(self, cycle_id: str, event: str, timings: dict, **details) -> None:
        path = self.root / "captures" / "timings.jsonl"
        entry = {"cycle": cycle_id, "event": event, "time": datetime.now().astimezone().isoformat(timespec="milliseconds"),
                 "timings_ns": timings, **details}
        try:
            with self.timing_lock:
                path.parent.mkdir(parents=True, exist_ok=True)
                with path.open("a", encoding="utf-8") as f:
                    f.write(json.dumps(entry, ensure_ascii=False) + "\n")
        except OSError as error:
            print(f"{path.name} 기록 실패: {error}", file=sys.stderr)

    def _archive_image(self, path: Path, pixels: np.ndarray, timings: dict, errors: list, keep_bytes: bool) -> bytes | None:
        began = time.perf_counter_ns()
        try:
            ok, buf = cv2.imencode(path.suffix, pixels)
            if not ok:
                raise ValueError("이미지를 인코딩하지 못했습니다.")
            data = buf.tobytes()
        except (cv2.error, ValueError) as error:
            errors.append(f"{path.name}: {error}")
            return None
        finally:
            timings[f"encode_{path.stem}"] = time.perf_counter_ns() - began
        began = time.perf_counter_ns()
        temp = path.with_name(f".{path.name}.tmp")
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            temp.write_bytes(data)
            temp.replace(path)
        except OSError as error:
            with suppress(OSError):
                temp.unlink(missing_ok=True)
            errors.append(f"{path.name}: {error}")
        finally:
            timings[f"write_{path.stem}"] = time.perf_counter_ns() - began
        return data if keep_bytes else None

    def _archive_images(self, pending: dict) -> None:
        display = [self.image_path(name) for name in ("target", "mask", "scene")]
        paths = [path for path in display if path in pending] + [path for path in pending if path not in display]
        timings, errors = {}, []
        jobs = {path: self.archive.submit(self._archive_image, path, pending[path], timings, errors, path in display)
                for path in paths}
        self.frame_assets = (self.cycle_id, {path: pending[path] for path in display if path in pending}, jobs)
        if jobs:
            self.archive_done = self.archive.submit(self._record_timing, self.cycle_id, "archive", timings, errors=errors)

    # ---------- 촬영 → 검출 → 좌표 → 경로 ----------

    def _wait_pose_problem(self) -> str:
        """촬영 대기 자세(home_joints_deg)에서 벗어나 있으면 이유 한 줄. 상태 포트만 읽고 움직이지 않는다."""
        robot_io, limits = self._robot()
        if limits.home_joints_deg is None:
            return "촬영 대기 자세가 저장되어 있지 않습니다. python tools/setup_tools.py home real을 먼저 실행하세요."
        _, joints = robot_io.read_now(True, limits)
        diff = max(abs(a - b) for a, b in zip(joints, limits.home_joints_deg))
        if diff <= robot_io.HOME_TOL_DEG:
            return ""
        return f"로봇이 촬영 대기 자세가 아닙니다(관절 차이 최대 {diff:.1f}°, 허용 {robot_io.HOME_TOL_DEG}°). 「촬영 대기 자세로 보내기」를 누르세요."

    def _run_stages(self, frame: dict, pending: dict, timings: dict) -> tuple[list[dict], dict | None]:
        """촬영·검출·좌표변환을 find_cylinder.py로 앱 안에서 돌린다(높이로 찾지 않으면 run_stage). (단계 결과, 멈췄으면 그 결과)."""
        done: list[dict] = []
        for (name, folder, args, outs), phase in zip(self._stages(), ("capture_stage", "detection", "base_coordinates")):
            if name == "검출":
                self.target_path = outs[0]
            start = time.perf_counter_ns()
            reason = (self.finder.run_step(name, frame=frame, capture_camera=lambda: self.camera.capture(timings),
                                           save_image=pending.__setitem__, timings=timings)
                      if self.finder else self.run_all.run_stage(folder, args, outs))
            timings[phase] = time.perf_counter_ns() - start
            done.append({"name": name, "ok": not reason, "reason": reason, "seconds": round(timings[phase] / 1e9, 2)})
            if reason:
                return done, done[-1]
        return done, None

    def _failed_checks(self) -> str:
        """준비 점검에서 실패한 항목 번호들. 없으면 빈 문자열."""
        return ", ".join(r["id"] for r in readiness.run_all(self.root, True) if r["status"] == "fail")

    def _check_real_motion_preflight(self, *, as_runtime: bool = False) -> None:
        if not self.real:
            return
        failed = self._failed_checks()
        if failed:
            msg = f"준비 점검을 통과하지 못한 항목이 있습니다: {failed}. 고친 뒤 경로를 다시 계획하세요. 로봇은 움직이지 않았습니다."
            if as_runtime:
                raise RuntimeError(msg)
            raise Reply(msg, 400)
        with self.twin_state_lock:
            scanned_real = self._twin_scanned_real
        if scanned_real:
            cam_err = self._camera_before_motion()
            if cam_err:
                if as_runtime:
                    raise RuntimeError(cam_err)
                raise Reply(cam_err, 400)

    def prepare(self, _body: dict) -> dict:
        if not self.real:
            raise Reply("시뮬레이션 모드에서는 디지털 트윈의 계획 기능을 사용하세요.", 400)
        if self.twin_runner.is_active():
            raise Reply(BUSY, 409)
        began = time.perf_counter_ns()
        pick_engine.discard()  # 새로 찍다가 멈추면 전에 만든 경로가 남아 있지 않게 먼저 버린다
        self.cycle_id = uuid4().hex
        self.stage_s, self.prepare_s, self.target_path = {}, 0.0, None
        frame, pending, timings = {}, {}, {}
        out = {}
        self._shot, self._prepared = None, {}
        if self.finder:
            self.frame_assets = (self.cycle_id, {}, {})
        try:
            out = self._prepare(frame, pending, timings)
        except Exception as error:
            out = {"ok": False, "reason": str(error)}
            raise
        finally:
            timings["prepare_total"] = time.perf_counter_ns() - began
            self.prepare_s = timings["prepare_total"] / 1e9
            self._record_timing(self.cycle_id, "prepare", timings, ok=bool(out.get("ok")), reason=out.get("reason", ""),
                                camera_settings=self.camera.settings if "camera_capture" in timings else None,
                                depth_quality=frame.get("depth_quality"), base_target=frame.get("base_target"))
            if self.finder:
                self._archive_images(pending)
                self._remember_shot(pending.get(self.image_path("target")), pending.get(self.root / "captures" / "scene_depth.tiff"), frame.get("depth_quality"))
        self._prepared = out
        return {**out, "prepare_s": round(self.prepare_s, 2), "frame_id": self.cycle_id if self.finder else None,
                "target_image": self.image_path("target") in pending if self.finder else self.image_path("target").is_file()}

    def _prepare(self, frame: dict, pending: dict, timings: dict) -> dict:
        began = time.perf_counter_ns()
        failed = self._failed_checks()
        timings["readiness"] = time.perf_counter_ns() - began
        if failed:
            raise Reply(f"준비 점검을 통과하지 못한 항목이 있습니다: {failed}. 「관리」 화면의 「시험 점검」에서 「동작」 아래 안내를 보고 고치세요.")
        began = time.perf_counter_ns()
        problem = self._wait_pose_problem()
        timings["wait_pose_check"] = time.perf_counter_ns() - began
        if problem:
            return {"ok": False, "stage": "촬영 대기 자세", "reason": problem, "need_home": True, "stages": []}
        if self.archive_done is not None:
            began = time.perf_counter_ns()
            self.archive_done.result()  # 이전 회차 파일의 교체가 끝난 뒤에만 새 촬영에서 파일을 비운다.
            timings["previous_archive_wait"] = time.perf_counter_ns() - began
        stages, stopped = self._run_stages(frame, pending, timings)
        self.stage_s = {s["name"]: s["seconds"] for s in stages}
        if stopped:
            finished = stopped["name"] == "검출" and "목표 물체(" in stopped["reason"] and "없습니다" in stopped["reason"]
            return {"ok": False, "done": finished, "moved": self.moved, "stage": stopped["name"], "reason": stopped["reason"], "stages": stages}
        began = time.perf_counter_ns()
        p = pick_engine.plan(True, root=self.root, frame=frame if self.finder else None,
                             save_image=pending.__setitem__ if self.finder else None, timings=timings)
        timings["plan"] = time.perf_counter_ns() - began
        stages.append({"name": "경로", "ok": p["ok"], "reason": p["reason"], "seconds": round(timings["plan"] / 1e9, 2)})
        base = _read_json(self.root / "captures" / "base_target.json") or {}
        found = _read_json(self.target_path) if self.target_path else None
        if base:
            self._remember_measured([{"name": base.get("name") or "물체", "x_mm": base.get("x_mm"), "y_mm": base.get("y_mm"), "z_mm": base.get("z_mm")}])
        return {**p, "stage": "" if p["ok"] else "경로", "stages": stages, "target": found, "base": base, "moved": self.moved}

    # ---------- 동작 ----------

    def execute(self, body: dict) -> dict:
        if not self.real:
            raise Reply("시뮬레이션 모드에서는 디지털 트윈의 실행 기능을 사용하세요.", 400)
        if self.twin_runner.is_active():
            raise Reply(BUSY, 409)
        began = time.perf_counter_ns()
        _confirmed(body)
        failed = self._failed_checks()
        readiness_ns = time.perf_counter_ns() - began
        if failed:  # 경로를 만든 뒤 설정 파일이 바뀌어 준비 점검이 실패가 됐다. 그 전에 만든 경로로는 움직이지 않는다
            pick_engine.discard()
            raise Reply(f"준비 점검을 통과하지 못한 항목이 있습니다: {failed}. 고친 뒤 경로를 다시 만드세요. 로봇은 움직이지 않았습니다.")
        engine_began = time.perf_counter_ns()
        assets = self.frame_assets
        out = pick_engine.execute(str(body.get("token") or ""), True, self.root,
                                  before_motion=self._camera_before_motion if self.finder else None)
        out["frame_invalidated"] = assets is not self.frame_assets
        if out["reason"] != pick_engine.MISMATCH:  # 확인 번호가 틀려 거절된 요청은 회가 아니다
            with self.twin_state_lock:
                self._invalidate_vault_and_bump_epoch_unlocked()
            timings = {**out.get("timings_ns", {}), "motion_readiness": readiness_ns,
                       "execute_total": time.perf_counter_ns() - began}
            if out["completed"]:
                timings["execute_to_home"] = engine_began - began + timings["engine_request_to_home"]
                out["execute_s"] = round(timings["execute_to_home"] / 1e9, 2)
                out["prepare_s"] = round(self.prepare_s, 2)
            out["total_s"] = round(self.prepare_s + out.get("motion_s", 0.0), 1) if out["completed"] else ""
            self._record_timing(self.cycle_id, "execute", timings, ok=out["completed"], reason=out["reason"])
            when, seconds = datetime.now(), (time.perf_counter_ns() - began) / 1e9
            if not out["completed"]:
                base, legs = self._prepared.get("base") or {}, out.get("legs_s") or []
                self.save_incident("engineer", when, lambda: {
                    "object": base.get("name") or "", "reason": out["reason"], "seconds": round(seconds, 1), "path": self._prepared.get("path") or [],
                    "reached": len(legs) - 1, "holding": None, "objects": [base] if base else [], "obstacles": [],
                })
            try:
                self._log_demo(out, when)
            except (OSError, UnicodeError, csv.Error) as error:
                out["log_warning"] = f"시연 기록을 저장하지 못했습니다: {error}"
                print(out["log_warning"], file=sys.stderr)
        if out["ok"]:
            self.moved += 1
        return {**out, "moved": self.moved}

    def _log_demo(self, out: dict, when: datetime) -> None:
        """「동작」 한 번을 demo_log.csv 한 줄로 남긴다. 열은 2_summarize_log.py, 5_failure_cases.py가 그대로 읽는 모양이다."""
        self.demo_runs += 1
        done, obj, spot = out["completed"], out.get("object") or {}, out["slot"]
        stages = [self.stage_s.get(s, 0.0) for s in self.run_all.STAGES[:3]]
        row = [
            self.demo, self.demo_runs, when.strftime("%Y-%m-%d %H:%M:%S"), "실제 장비", "",
            "완주" if done else f"4단계 {self.run_all.STAGES[3]}", "" if done else out["reason"], *stages, round(sum(out.get("legs_s") or []), 1) if done else "",
            "기본", *([obj["name"], f"{obj['x_mm']:.1f}", f"{obj['y_mm']:.1f}", f"({spot['x_mm']:.1f}, {spot['y_mm']:.1f})"] if done else [""] * 4), out["total_s"],
        ]
        path = self.root / "logs" / "demo_log.csv"
        fields = ["시연", "회", "시각", "모드", "장면", "결과", "멈춘 이유", *(f"{s}_s" for s in self.run_all.STAGES),
                  "변형", "물체", "물체_X_mm", "물체_Y_mm", "놓을 곳", "전체_s"]
        header = []
        if path.exists():
            with path.open(encoding="utf-8-sig", newline="") as f:
                header = next(csv.reader(f), [])
        if header and header not in (fields, fields[:-1]):
            raise csv.Error(f"{path.name}의 열 구성이 예상과 다릅니다.")
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("a", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            if not header:
                w.writerow(fields)
            w.writerow(row[:len(header or fields)])

    def go_home(self, body: dict) -> dict:
        _confirmed(body)
        if not self.real:
            raise Reply("시뮬레이션 모드에서는 시뮬레이션 초기화를 사용하세요.", 400)
        if self.twin_runner.is_active():
            raise Reply(BUSY, 409)
        robot_io, limits = self._robot()
        robot = robot_io.connect(True, limits)
        try:
            robot_io.move_home(robot, limits)
        except robot_io.SafetyError as e:
            raise Reply(f"촬영 대기 자세로 가지 못했습니다: {e}") from None
        finally:
            with self.twin_state_lock:
                self._invalidate_vault_and_bump_epoch_unlocked()
            robot.close()
        return {"ok": True, "reason": "촬영 대기 자세에 도착했습니다."}

    def reset_slots(self, _body: dict) -> dict:
        if not self.real:
            raise Reply("시뮬레이션 모드에서는 시뮬레이션 초기화를 사용하세요.", 400)
        pick_engine.reset_slots(self.root)
        return {"ok": True, "reason": "놓을 곳을 모두 비웠습니다. 실제 놓을 곳의 물체도 치웠는지 보세요."}

    # ---------- 장비 테스트 (사람이 누를 때만) ----------

    def test_robot(self, _body: dict) -> dict:
        if not self.real:
            snap = self.sim.snapshot()
            return {
                "ok": True,
                "reason": "시뮬레이션 로봇 상태를 읽었습니다. 실제 로봇은 움직이지 않았습니다.",
                "tool_pose": snap["current_pose"],
                "joints_deg": snap["current_joints"],
            }
        robot_io, limits = self._robot()
        pose, joints = robot_io.read_now(True, limits)
        return {"ok": True, "reason": "로봇 상태를 읽었습니다. 로봇은 움직이지 않았습니다.", "tool_pose": [pose.x_mm, pose.y_mm, pose.z_mm, *pose.rotation_deg], "joints_deg": list(joints)}

    # ---------- 놓을 곳 ----------

    def places(self, _body: dict) -> dict:
        """클래스마다 놓을 곳 한 자리와 이미 물체를 놓았는지(used)."""
        spots, used = readiness.place_spots(self.root), pick_engine.read_used(self.root)
        classes = [{**c, "name": pick_engine.place_name(c["key"]), "used": c["key"] in used} for c in spots["classes"]]
        return {"ok": True, **spots, "classes": classes}

    # ---------- 디지털 트윈 ----------

    def twin(self, _body: dict) -> dict:
        """작업 범위, 로봇(촬영 대기 자세)과 그리퍼, 카메라와 찍은 사진, 물체, 장애물, 매크로, 경로, 놓을 곳을 베이스 좌표(mm)로. 파일만 읽고 로봇에 접속하지 않는다."""
        run_status = self.twin_runner.status()
        setup = self.camera_setup()
        macros = self.macros.load()

        if not self.real:
            snap = self.sim.snapshot()
            limits = self.sim.limits
            h = limits.home_pose
            home_joints = list(limits.home_joints_deg) if limits.home_joints_deg is not None else list(snap["current_joints"])
            with self.twin_state_lock:
                auto_obs = [dict(o) for o in (self._auto_obstacles or snap["auto_obstacles"])]
                arm_warn = self._arm_in_view_warning
            obstacles = self._combined_obstacles(auto_override=auto_obs)
            table_z = float(snap["table_z_mm"])
            cur_joints = list(snap["current_joints"])
            return {
                "ok": True,
                "real": False,
                "mode": "sim",
                "camera_setup": setup,
                "box": [list(axis) for axis in limits.workspace_mm],
                "table": _table_area(self.root),
                "home": list(snap["current_pose"]) if h is None else [h.x_mm, h.y_mm, h.z_mm, *h.rotation_deg],
                "home_joints": home_joints,
                "current_joints": cur_joints,
                "current_pose": list(snap["current_pose"]),
                "current_flange_pose": self._safe_flange_pose(cur_joints, h),
                "tool_offset_mm": round(float(limits.tool_offset_mm), 2) + 0.0,
                "ik_reach_map": self._safe_ik_reach_map(limits, table_z),
                "gripper_open": bool(snap["gripper_open"]),
                "held_object_id": snap["held_object_id"],
                "path_joints": [],
                "camera": snap["camera"],
                "photo": None,
                "gripper": self._gripper_shape_safe(limits),
                "objects": [dict(o) for o in snap["objects"]],
                "obstacles": obstacles,
                "macros": macros,
                "saved_places": self.saved_places.load(),
                "table_z_mm": table_z,
                "arm_in_view_warning": arm_warn,
                "base_target": None,
                "photo_fill": None,
                "frame_id": None,
                "path": [],
                "grasp": None,
                "slot": None,
                "places": self.places({})["classes"],
                "notes": [],
                "grip_at": pick_engine.GRIP_AT,
                "release_at": pick_engine.RELEASE_AT,
                "run_status": run_status,
            }

        assets = self.frame_assets
        to_base = _load(self.root / "robot" / "2_to_base.py", "to_base_twin")
        robot_io, limits = self._robot()
        notes, camera, objects, box = [], None, [], None
        mask = self._pixels("mask", assets, cv2.IMREAD_GRAYSCALE)
        target = _read_json(self.target_path or self.root / "captures" / "target.json") if assets is None or mask is not None else None
        try:
            t, _ = to_base.load_extrinsic(self.root / "config" / "T_base_cam.json")
            k = to_base.load_intrinsics(self.root / "config" / "intrinsics.json")
            camera = {
                "position": [round(float(a), 1) + 0.0 for a in t[:3, 3]], "look": [round(float(a), 4) + 0.0 for a in t[:3, 2]],
                "up": [round(float(-a), 4) + 0.0 for a in t[:3, 1]], "fov_deg": round(math.degrees(2 * math.atan(k["cy"] / k["fy"])), 1),
                "aspect": round(k["cx"] / k["cy"], 3),
                "on_wrist": setup == "eye_in_hand",  # 손목 카메라는 로봇과 함께 움직인다
            }
            with self.twin_state_lock:
                has_scanned = self._has_scanned
                cached_objects = [dict(o) for o in self._twin_objects_cache]
            if has_scanned:
                objects = cached_objects
            elif assets is None or target is not None:
                objects = twin_objects(self.root / "captures" / "objects.csv", k, t, (target["u"], target["v"]) if target else None)
                box = self._target_box(objects, target, k, t, mask)
        except SystemExit as e:
            notes.append(f"카메라·물체를 그리지 못했습니다: {e}")
        if not objects:
            notes.append("검출한 물체가 없습니다. 「촬영」을 먼저 누르세요.")
        poses = pick_engine._latest.get("path", [])
        path = [{"name": name, "x_mm": p.x_mm, "y_mm": p.y_mm, "z_mm": p.z_mm} for name, p, _ in poses]
        h = limits.home_pose
        home_joints, path_joints = self._twin_joints(limits, [p for _, p, _ in poses], notes)
        try:
            gripper, why = pick_engine.gripper_shape(self.root, True, limits)
        except SystemExit as e:
            gripper, why = None, f"그리퍼를 그리지 못했습니다: {e}"
        if why:
            notes.append(why)
        grasp = self._twin_grasp(box, gripper)
        notes += gripper_tools.warnings(grasp) if grasp else []
        photo = next((name for name in ("target", "scene")
                      if (self.image_path(name).is_file() if assets is None else self.image_path(name) in assets[1])), None)
        base = _read_json(self.root / "captures" / "base_target.json") if assets is None or target is not None else None
        fill = photo_fill(self._pixels(photo, assets, cv2.IMREAD_COLOR), mask) if photo else None
        if assets is not self.frame_assets:
            raise Reply(BUSY, 409)
        home_list = None if h is None else [h.x_mm, h.y_mm, h.z_mm, *h.rotation_deg]
        tip_home = None
        if h is not None:
            tip_p = robot_io.to_tip(limits, h)
            tip_home = [tip_p.x_mm, tip_p.y_mm, tip_p.z_mm, *tip_p.rotation_deg]
        with self.twin_state_lock:
            table_z = float(self._table_z_mm)
            arm_warn = self._arm_in_view_warning
        watch_joints = None if self.twin_runner.is_active() else self._watch_live_joints_nonblocking(robot_io)
        cur_joints = (
            run_status.get("current_joints")
            if run_status.get("current_joints") is not None
            else (watch_joints if watch_joints is not None else home_joints)
        )
        cur_flange = self._safe_flange_pose(cur_joints, h)
        if cur_flange is not None and watch_joints is not None:
            flange_p = robot_io.Pose(cur_flange[0], cur_flange[1], cur_flange[2], tuple(cur_flange[3:6]))
            tip_live = robot_io.to_tip(limits, flange_p)
            tip_home = [
                round(float(tip_live.x_mm), 2) + 0.0,
                round(float(tip_live.y_mm), 2) + 0.0,
                round(float(tip_live.z_mm), 2) + 0.0,
                round(float(tip_live.rotation_deg[0]), 2) + 0.0,
                round(float(tip_live.rotation_deg[1]), 2) + 0.0,
                round(float(tip_live.rotation_deg[2]), 2) + 0.0,
            ]
        return {
            "ok": True,
            "real": True,
            "mode": "real",
            "camera_setup": setup,
            "box": [list(axis) for axis in limits.workspace_mm],
            "table": _table_area(self.root),
            "home": home_list,
            "home_joints": home_joints,
            "current_joints": cur_joints,
            "current_pose": tip_home,
            "current_flange_pose": cur_flange,
            "tool_offset_mm": round(float(limits.tool_offset_mm), 2) + 0.0,
            "ik_reach_map": self._safe_ik_reach_map(limits, table_z),
            "gripper_open": run_status.get("held_object_id") is None,
            "held_object_id": run_status.get("held_object_id"),
            "path_joints": path_joints,
            "camera": camera,
            "photo": photo,
            "gripper": gripper,
            "objects": objects,
            "obstacles": self._combined_obstacles(),
            "macros": macros,
            "saved_places": self.saved_places.load(),
            "table_z_mm": table_z,
            "arm_in_view_warning": arm_warn,
            "base_target": base,
            "photo_fill": fill,
            "frame_id": assets[0] if assets is not None else None,
            "path": path,
            "grasp": grasp,
            "slot": pick_engine._latest.get("slot"),
            "places": self.places({})["classes"],
            "notes": notes,
            "grip_at": pick_engine.GRIP_AT,
            "release_at": pick_engine.RELEASE_AT,  # 경로 재생 때 집고 놓는 경유점 번호
            "run_status": run_status,
        }

    # ---------- 디지털 트윈 작업자 HMI API ----------

    def twin_run_status(self, _body: dict) -> dict:
        return self.twin_runner.status()

    def manager_summary(self, _body: dict) -> dict:
        return _summarize_csv_logs(self.root, self.moved, self.real)

    def manager_insights(self, body: dict) -> dict:
        return operations.insights(self.root, body.get("days"), body.get("mode"))

    def _remember_measured(self, objects: list[dict]) -> None:
        self._measured = {"time": datetime.now().strftime("%Y-%m-%d %H:%M:%S"), "id": uuid4().hex, "objects": objects}

    def shot_details(self, _body: dict) -> dict:
        if self.archive_done is not None:
            with suppress(Exception):
                self.archive_done.result(timeout=5)
        return operations.shot_details(self.root)

    def position_errors(self, _body: dict) -> dict:
        return {"ok": True, "measured": self._measured, **operations.position_errors(self.root, "real" if self.real else "sim")}

    def add_position_error(self, body: dict) -> dict:
        measured = self._measured
        if measured is None or body.get("shot") != measured["id"]:
            raise Reply("그사이 새로 촬영했거나 촬영 결과가 없습니다. 물체를 다시 고르세요.", 409)
        number = body.get("object")
        if type(number) is not int or not 0 <= number < len(measured["objects"]):
            raise Reply("비교할 물체를 고르세요.", 400)
        picked = measured["objects"][number]
        actual = {key: _safe_float(body.get(key)) for key in ("x_mm", "y_mm", "z_mm")}
        if actual["x_mm"] is None or actual["y_mm"] is None:
            raise Reply("실제 X, Y를 숫자로 넣으세요.", 400)
        gaps = [abs(float(picked[key]) - actual[key]) for key in actual if actual[key] is not None and picked.get(key) is not None]
        if not gaps or max(gaps) > operations.ERROR_LIMIT_MM:
            raise Reply("잰 위치와 실제 위치가 너무 다릅니다. 다른 물체를 골랐거나 좌표를 잘못 넣었는지 확인하세요. 기록하지 않았습니다.", 400)
        operations.add_position_error(self.root, "real" if self.real else "sim", picked, actual)
        return self.position_errors({})

    def robot_tip(self, _body: dict) -> dict:
        if not self.real:
            return {"ok": True, "tip": list(self.sim.snapshot()["current_pose"][:3])}
        robot_io, limits = self._robot()
        flange, _ = robot_io.read_now(True, limits)
        tip = robot_io.to_tip(limits, flange)
        return {"ok": True, "tip": [tip.x_mm, tip.y_mm, tip.z_mm]}

    def phone_status(self, _body: dict) -> dict:
        return operations.phone_status()

    def phone_test(self, _body: dict) -> dict:
        return operations.phone_test()

    def twin_scan(self, _body: dict) -> dict:
        if self.twin_runner.is_active():
            raise Reply(BUSY, 409)
        setup = self.camera_setup()
        if not self.real:
            snap = self.sim.snapshot()
            limits = self.sim.limits
            (x_lo, x_hi), (y_lo, y_hi), _ = limits.workspace_mm
            px, py = float(snap["current_pose"][0]), float(snap["current_pose"][1])
            arm_warn = (setup == "eye_to_hand") and (x_lo <= px <= x_hi) and (y_lo <= py <= y_hi)
            with self.twin_state_lock:
                self._twin_objects_cache = [dict(o) for o in snap["objects"]]
                self._auto_obstacles = [dict(o) for o in snap["auto_obstacles"]]
                self._table_z_mm = float(snap["table_z_mm"])
                self._arm_in_view_warning = arm_warn
                self._has_scanned = True
                self._invalidate_vault_and_bump_epoch_unlocked()
                combined = self._combined_obstacles_unlocked()
            self._remember_scan(snap["objects"])
            return {
                "ok": True,
                "objects": [dict(o) for o in snap["objects"]],
                "obstacles": combined,
                "table_z_mm": float(snap["table_z_mm"]),
                "camera_setup": setup,
                "arm_in_view_warning": arm_warn,
            }

        robot_io, limits = self._robot()
        flange_pose, joints = robot_io.read_now(True, limits)
        if setup == "eye_in_hand":
            if limits.home_joints_deg is None:
                return {
                    "ok": False,
                    "stage": "촬영 대기 자세",
                    "reason": "촬영 대기 자세가 저장되어 있지 않습니다. python tools/setup_tools.py home real을 먼저 실행하세요.",
                    "need_home": True,
                }
            diff = max(abs(a - b) for a, b in zip(joints, limits.home_joints_deg))
            if diff > robot_io.HOME_TOL_DEG:
                return {
                    "ok": False,
                    "stage": "촬영 대기 자세",
                    "reason": f"로봇이 촬영 대기 자세가 아닙니다(관절 차이 최대 {diff:.1f}°, 허용 {robot_io.HOME_TOL_DEG}°). 「촬영 대기 자세로 보내기」를 누르세요.",
                    "need_home": True,
                }

        tip_pose = robot_io.to_tip(limits, flange_pose)
        (x_lo, x_hi), (y_lo, y_hi), _ = limits.workspace_mm
        arm_warn = (setup == "eye_to_hand") and (x_lo <= tip_pose.x_mm <= x_hi) and (y_lo <= tip_pose.y_mm <= y_hi)

        scan = _twin_obstacles_mod().scan_real_scene(
            self.root,
            self.camera,
            limits,
            joints_deg=list(joints),
            camera_setup=setup,
            fallback_objects_csv=None,
        )
        objects = [dict(o) for o in scan.get("objects") or []]
        auto_obs = [dict(o) for o in scan.get("auto_obstacles") or []]
        table_z = float(scan.get("table_z_mm", 0.0))
        color = scan.get("color")
        photo_name = None
        frame_id = None
        if isinstance(color, np.ndarray) and color.size > 0 and self.archive is not None:
            if self.archive_done is not None:
                with suppress(Exception):
                    self.archive_done.result()
            self.cycle_id = uuid4().hex
            frame_id = self.cycle_id
            scene_path = self.image_path("scene")
            if scene_path is not None:
                self._archive_images({scene_path: color})
                photo_name = "scene"
        self.twin_runner.clear_held_state()
        with self.twin_state_lock:
            self._twin_objects_cache = objects
            self._auto_obstacles = auto_obs
            self._table_z_mm = table_z
            self._arm_in_view_warning = arm_warn
            self._has_scanned = True
            self._twin_scanned_real = True
            self._invalidate_vault_and_bump_epoch_unlocked()
            combined = self._combined_obstacles_unlocked()
        self._remember_scan(objects)
        if isinstance(color, np.ndarray) and color.size > 0:
            self._remember_shot(color, scan.get("depth"))
        return {
            "ok": True,
            "objects": objects,
            "obstacles": combined,
            "table_z_mm": table_z,
            "camera_setup": setup,
            "arm_in_view_warning": arm_warn,
            "photo": photo_name,
            "frame_id": frame_id,
        }

    def add_step_model(self, body: dict) -> dict:
        try:
            data = base64.b64decode(str(body.get("data") or ""), validate=True)
            (x_lo, x_hi), (y_lo, y_hi), _ = self._robot()[1].workspace_mm
            return {"ok": True, **self.step_models.add(data, (x_hi - x_lo, y_hi - y_lo))}
        except ValueError as error:
            raise Reply(str(error), 400) from error

    def step_model_mesh(self, body: dict) -> dict:
        mesh = self.step_models.mesh(str(body.get("id") or ""))
        if mesh is None:
            raise Reply("STEP 물체의 모양 파일이 없습니다. 파일을 다시 추가하세요.", 404)
        return {"ok": True, **mesh}

    def twin_obstacles(self, body: dict) -> dict:
        action = str(body.get("action") or "").strip().lower()
        with self.twin_state_lock:
            if self.twin_runner.is_running():
                raise Reply(BUSY, 409)
            try:
                if action == "upsert":
                    obs = body.get("obstacle")
                    if not isinstance(obs, dict):
                        obs = {k: v for k, v in body.items() if k != "action"}
                    if obs.get("model") is not None:
                        size = self.step_models.size(obs["model"])
                        if size is None:
                            raise Reply("STEP 물체의 모양 파일이 없습니다. 파일을 다시 추가하세요.", 400)
                        obs = {**obs, **size, "kind": "box"}
                    updated_manual = self.manual_obstacles.upsert(obs)
                    self._manual_obstacles_cache = [dict(o) for o in updated_manual]
                elif action == "delete":
                    obs_id = str(body.get("id") or "").strip()
                    if not obs_id:
                        raise Reply("삭제할 장애물 ID가 필요합니다.", 400)
                    updated_manual = self.manual_obstacles.delete(obs_id)
                    self._manual_obstacles_cache = [dict(o) for o in updated_manual]
                elif action == "toggle":
                    obs_id = str(body.get("id") or "").strip()
                    if not obs_id:
                        raise Reply("전환할 장애물 ID가 필요합니다.", 400)
                    enabled = bool(body.get("enabled", True))
                    updated_auto = False
                    for item in self._auto_obstacles:
                        if item.get("id") == obs_id:
                            item["enabled"] = enabled
                            updated_auto = True
                    if not updated_auto:
                        updated_manual = self.manual_obstacles.toggle(obs_id, enabled)
                        self._manual_obstacles_cache = [dict(o) for o in updated_manual]
                elif action == "clear":
                    updated_manual = self.manual_obstacles.clear()
                    self._manual_obstacles_cache = [dict(o) for o in updated_manual]
                else:
                    raise Reply(f"지원하지 않는 장애물 작업입니다: {action}", 400)
            except ValueError as exc:
                raise Reply(str(exc), 400) from None
            self._invalidate_vault_and_bump_epoch_unlocked()
            manual = self._get_manual_obstacles_unlocked()
            combined = self._combined_obstacles_unlocked()
        return {
            "ok": True,
            "obstacles": combined,
            "manual_obstacles": manual,
        }

    def _remember_scan(self, objects: list[dict]) -> None:
        self._remember_measured([
            {"name": str(o.get("class") or "물체"), "x_mm": o.get("x_mm"), "y_mm": o.get("y_mm"), "z_mm": o.get("z_top_mm")} for o in objects
        ])

    def twin_plan(self, body: dict) -> dict:
        if self.lock.locked() or self.twin_runner.is_running():
            raise Reply(BUSY, 409)
        planner = _twin_planner_mod()
        rio = planner._load_deps(self.root)[1]

        if not self.real:
            snap = self.sim.snapshot()
            limits = self.sim.limits
            p = snap["current_pose"]
            cur_pose = rio.Pose(p[0], p[1], p[2], (p[3], p[4], p[5]))
            cur_joints = list(snap["current_joints"])
            objects = [dict(o) for o in snap["objects"]]
            with self.twin_state_lock:
                auto_obs = [dict(o) for o in (self._auto_obstacles or snap["auto_obstacles"])]
                obstacles = self._combined_obstacles_unlocked(auto_override=auto_obs)
                plan_epoch = self._scene_epoch
            table_z = float(snap["table_z_mm"])
        else:
            robot_io, limits = self._robot()
            paused = self.twin_runner.paused_scene()
            if paused is not None:
                cur_pose = paused["pose"]
                cur_joints = list(paused["joints"])
                objects = [dict(o) for o in paused["objects"]]
                with self.twin_state_lock:
                    obstacles = self._combined_obstacles_unlocked()
                    plan_epoch = self._scene_epoch
                table_z = float(paused["table_z_mm"])
            else:
                if self.lock.locked() or self.twin_runner.is_running():
                    raise Reply(BUSY, 409)
                flange_pose, joints = robot_io.read_now(True, limits)
                if self.lock.locked() or self.twin_runner.is_running():
                    raise Reply(BUSY, 409)
                cur_pose = robot_io.to_tip(limits, flange_pose)
                cur_joints = [float(j) for j in joints]
                with self.twin_state_lock:
                    objects = [dict(o) for o in self._twin_objects_cache]
                    table_z = float(self._table_z_mm)
                    obstacles = self._combined_obstacles_unlocked()
                    plan_epoch = self._scene_epoch

        gripper = self._gripper_shape_safe(limits)
        result = planner.plan_request(
            body,
            root=self.root,
            limits=limits,
            gripper=gripper,
            current_pose=cur_pose,
            current_joints=cur_joints,
            objects=objects,
            obstacles=obstacles,
            table_z_mm=table_z,
            vault=self.vault,
        )
        if result.get("token") and not self._bind_or_reject_token(result["token"], plan_epoch):
            raise Reply("계획 중 장애물이나 장면이 변경되었습니다. 다시 계획하세요.", 409)
        return result

    def twin_execute(self, body: dict) -> dict:
        _confirmed(body)
        token = str(body.get("token") or "").strip()
        return self.twin_runner.start(token, body)

    def twin_resume(self, body: dict) -> dict:
        _confirmed(body)
        token = str(body.get("token") or "").strip()
        override_tok = body.get("override_plan_token")
        sim_animate = bool(body["sim_animate"]) if "sim_animate" in body else None
        return self.twin_runner.resume(
            token,
            str(override_tok) if override_tok is not None else None,
            sim_animate=sim_animate,
        )

    def twin_stop(self, _body: dict) -> dict:
        return self.twin_runner.request_stop()

    def twin_macros(self, body: dict) -> dict:
        action = str(body.get("action") or "").strip().lower()
        try:
            if action == "save":
                macro = body.get("macro")
                if not isinstance(macro, dict):
                    macro = {k: v for k, v in body.items() if k != "action"}
                items = self.macros.save(macro)
            elif action == "delete":
                macro_id = str(body.get("id") or "").strip()
                if not macro_id:
                    raise Reply("삭제할 매크로 ID가 필요합니다.", 400)
                items = self.macros.delete(macro_id)
            else:
                raise Reply(f"지원하지 않는 매크로 작업입니다: {action}", 400)
        except ValueError as exc:
            raise Reply(str(exc), 400) from None
        return {"ok": True, "macros": items}

    def twin_jog(self, body: dict) -> dict:
        """로봇 탭의 플랜지/관절 수치·조그 이동과 시뮬 그리퍼 개폐를 처리한다."""
        if self.twin_runner.is_active():
            raise Reply(BUSY, 409)
        mode = str(body.get("mode") or "").strip().lower()
        if mode not in ("flange", "joint", "gripper"):
            raise Reply(f"지원하지 않는 조그 모드입니다: {mode}", 400)

        if mode == "gripper":
            if self.real:
                raise Reply("실제 장비에서는 펜던트 또는 확인된 이동 경로를 통해서만 그리퍼를 조작할 수 있습니다.", 400)
            action = str(body.get("action") or "").strip().lower()
            if action not in ("open", "close"):
                raise Reply("그리퍼 동작은 open 또는 close여야 합니다.", 400)
            with self.twin_state_lock:
                snap = self.sim.snapshot()
                auto_obs = [dict(o) for o in (self._auto_obstacles or snap["auto_obstacles"])]
                all_obs = self._combined_obstacles_unlocked(auto_override=auto_obs)
            new_snap = self.sim.set_gripper_state(action, all_obstacles=all_obs)
            with self.twin_state_lock:
                self._twin_objects_cache = [dict(o) for o in new_snap["objects"]]
                self._invalidate_vault_and_bump_epoch_unlocked()
            cur_joints = list(new_snap["current_joints"])
            return {
                "ok": True,
                "applied": True,
                "mode": "gripper",
                "path_joints": [],
                "current_joints": cur_joints,
                "current_pose": list(new_snap["current_pose"]),
                "current_flange_pose": self.sim.flange_pose_from_joints(cur_joints),
                "gripper_open": bool(new_snap["gripper_open"]),
                "held_object_id": new_snap["held_object_id"],
                "objects": [dict(o) for o in new_snap["objects"]],
            }

        planner = _twin_planner_mod()
        rv, rio, _gc, _gio, pe = planner._load_deps(self.root)
        dh = rv.load_dh()

        if not self.real:
            snap = self.sim.snapshot()
            limits = self.sim.limits
            p = snap["current_pose"]
            cur_pose = rio.Pose(p[0], p[1], p[2], (p[3], p[4], p[5]))
            cur_joints = list(snap["current_joints"])
            cur_flange = self.sim.flange_pose_from_joints(cur_joints)
            objects = [dict(o) for o in snap["objects"]]
            held_obj = next((o for o in objects if o["id"] == snap["held_object_id"]), None)
            if held_obj is not None:
                held_obj = {**held_obj, "grip_depth_mm": self.sim.held_carry_dz_mm()}
            with self.twin_state_lock:
                auto_obs = [dict(o) for o in (self._auto_obstacles or snap["auto_obstacles"])]
                obstacles = self._combined_obstacles_unlocked(auto_override=auto_obs)
                plan_epoch = self._scene_epoch
            table_z = float(snap["table_z_mm"])
        else:
            robot_io, limits = self._robot()
            flange_pose, joints = robot_io.read_now(True, limits)
            cur_pose = robot_io.to_tip(limits, flange_pose)
            cur_joints = [float(j) for j in joints]
            cur_flange = [
                float(flange_pose.x_mm), float(flange_pose.y_mm), float(flange_pose.z_mm),
                float(flange_pose.rotation_deg[0]), float(flange_pose.rotation_deg[1]), float(flange_pose.rotation_deg[2]),
            ]
            held_obj = None
            with self.twin_state_lock:
                objects = [dict(o) for o in self._twin_objects_cache]
                table_z = float(self._table_z_mm)
                obstacles = self._combined_obstacles_unlocked()
                plan_epoch = self._scene_epoch

        # Resolve delta against live server state OR use explicit target
        delta = body.get("delta")
        if isinstance(delta, dict):
            axis = str(delta.get("axis") or "").strip().lower()
            try:
                step = float(delta.get("step"))
            except (TypeError, ValueError):
                raise Reply("조그 이동 크기가 올바르지 않습니다.", 400) from None
            if not math.isfinite(step):
                raise Reply("조그 이동 크기가 유한한 숫자가 아닙니다.", 400)
            if mode == "flange":
                axis_map = {"x": 0, "y": 1, "z": 2, "rx": 3, "ry": 4, "rz": 5}
                if axis not in axis_map:
                    raise Reply(f"지원하지 않는 직교 축입니다: {axis}", 400)
                target = list(cur_flange)
                target[axis_map[axis]] += step
            else:
                joint_map = {f"j{i + 1}": i for i in range(6)}
                if axis not in joint_map:
                    raise Reply(f"지원하지 않는 관절 축입니다: {axis}", 400)
                target = list(cur_joints)
                target[joint_map[axis]] += step
        else:
            raw_target = body.get("target")
            if not isinstance(raw_target, list) or len(raw_target) != 6:
                raise Reply("target(숫자 6개) 또는 delta({axis, step})가 필요합니다.", 400)
            try:
                target = [float(v) for v in raw_target]
            except (TypeError, ValueError):
                raise Reply("목표 좌표/관절값이 올바르지 않습니다.", 400) from None
            if not all(math.isfinite(v) for v in target):
                raise Reply("목표 값에 유한하지 않은 숫자가 있습니다.", 400)

        gripper = self._gripper_shape_safe(limits)

        if not self.real:
            res = planner.plan_jog(
                mode,
                target,
                root=self.root,
                limits=limits,
                gripper=gripper,
                current_pose=cur_pose,
                current_joints=cur_joints,
                objects=objects,
                obstacles=obstacles,
                table_z_mm=table_z,
                held_obj=held_obj,
            )
            if not res["ok"]:
                return {
                    "ok": False,
                    "applied": False,
                    "mode": mode,
                    "collision": bool(res.get("collision")),
                    "colliding_obstacles": list(res.get("colliding_obstacles") or []),
                    "collision_point": res.get("collision_point"),
                    "reason": res.get("reason") or "이동할 수 없는 위치입니다.",
                }
            new_snap = self.sim.set_live_joints(res["end_joints"])
            with self.twin_state_lock:
                self._twin_objects_cache = [dict(o) for o in new_snap["objects"]]
                self._invalidate_vault_and_bump_epoch_unlocked()
            end_joints = list(new_snap["current_joints"])
            return {
                "ok": True,
                "applied": True,
                "mode": mode,
                "path_joints": res["path_joints"],
                "current_joints": end_joints,
                "current_pose": list(new_snap["current_pose"]),
                "current_flange_pose": self.sim.flange_pose_from_joints(end_joints),
                "gripper_open": bool(new_snap["gripper_open"]),
                "held_object_id": new_snap["held_object_id"],
                "objects": [dict(o) for o in new_snap["objects"]],
            }

        # real mode: NEVER move immediately — plan a safe direct_move token for preview & confirmation
        to_flange, _ = pe._flange_from_tip(rv, dh, not limits.practice, limits)
        to_flange_inv = np.linalg.inv(to_flange)
        if mode == "flange":
            tip_xyz_rot = rv.matrix_pose(rv.pose_matrix(target) @ to_flange_inv)
        else:
            if any(abs(v) > 360.0 for v in target):
                return {
                    "ok": False,
                    "applied": False,
                    "requires_confirm": True,
                    "mode": mode,
                    "collision": False,
                    "colliding_obstacles": [],
                    "collision_point": None,
                    "current_joints": cur_joints,
                    "current_flange_pose": [round(float(v), 2) + 0.0 for v in cur_flange],
                    "reason": "관절 각도는 -360° ~ +360° 범위여야 합니다.",
                }
            tip_xyz_rot = rv.matrix_pose(rv.link_frames(dh, target)[6] @ to_flange_inv)
        plan_req = {
            "action": "direct_move",
            "target": {
                "x_mm": round(float(tip_xyz_rot[0]), 2),
                "y_mm": round(float(tip_xyz_rot[1]), 2),
                "z_mm": round(float(tip_xyz_rot[2]), 2),
                "rx_deg": round(float(tip_xyz_rot[3]), 2),
                "ry_deg": round(float(tip_xyz_rot[4]), 2),
                "rz_deg": round(float(tip_xyz_rot[5]), 2),
            },
            "via_points": [],
        }
        plan = planner.plan_request(
            plan_req,
            root=self.root,
            limits=limits,
            gripper=gripper,
            current_pose=cur_pose,
            current_joints=cur_joints,
            objects=objects,
            obstacles=obstacles,
            table_z_mm=table_z,
            vault=self.vault,
        )
        if plan.get("token") and not self._bind_or_reject_token(plan["token"], plan_epoch):
            raise Reply("계획 중 장애물이나 장면이 변경되었습니다. 다시 시도하세요.", 409)
        return {
            "ok": bool(plan.get("ok")),
            "applied": False,
            "requires_confirm": True,
            "mode": mode,
            "target": dict(plan_req["target"]),
            "plan": plan,
            "collision": bool(plan.get("collision")),
            "colliding_obstacles": list(plan.get("colliding_obstacles") or []),
            "collision_point": plan.get("collision_point"),
            "current_joints": cur_joints,
            "current_flange_pose": [round(float(v), 2) + 0.0 for v in cur_flange],
            "reason": plan.get("reason", ""),
        }

    def twin_places(self, body: dict) -> dict:
        action = str(body.get("action") or "").strip().lower()
        try:
            if action == "save":
                place = _twin_obstacles_mod().normalize_saved_place(body.get("place"))
                limits = self.sim.limits if not self.real else self._robot()[1]
                (x_lo, x_hi), (y_lo, y_hi), _ = limits.workspace_mm
                if not (x_lo <= place["x_mm"] <= x_hi and y_lo <= place["y_mm"] <= y_hi):
                    raise Reply("작업 범위 밖의 위치는 저장할 수 없습니다.", 400)
                items = self.saved_places.save(place)
            elif action == "delete":
                place_id = str(body.get("id") or "").strip()
                if not place_id:
                    raise Reply("삭제할 위치 ID가 필요합니다.", 400)
                items = self.saved_places.delete(place_id)
            else:
                raise Reply(f"지원하지 않는 위치 작업입니다: {action}", 400)
        except ValueError as exc:
            raise Reply(str(exc), 400) from None
        return {"ok": True, "saved_places": items}

    def twin_sim_reset(self, _body: dict) -> dict:
        if self.real:
            raise Reply("실제 장비 모드에서는 시뮬레이션을 초기화할 수 없습니다.", 400)
        if self.twin_runner.is_active():
            raise Reply(BUSY, 409)
        snap = self.sim.reset()
        with self.twin_state_lock:
            self._auto_obstacles = [dict(o) for o in snap["auto_obstacles"]]
            self._twin_objects_cache = [dict(o) for o in snap["objects"]]
            self._table_z_mm = float(snap["table_z_mm"])
            self._arm_in_view_warning = False
            self._has_scanned = False
            self._invalidate_vault_and_bump_epoch_unlocked()
            combined = self._combined_obstacles_unlocked()
        self.twin_runner.reset_idle()
        return {
            "ok": True,
            "objects": [dict(o) for o in snap["objects"]],
            "obstacles": combined,
            "table_z_mm": float(snap["table_z_mm"]),
            "current_joints": list(snap["current_joints"]),
            "current_pose": list(snap["current_pose"]),
            "current_flange_pose": self.sim.flange_pose_from_joints(snap["current_joints"]),
        }

    def _target_box(self, objects: list[dict], target: dict | None, k: dict, t: np.ndarray, mask: np.ndarray | None) -> dict | None:
        """목표 물체의 bbox(베이스 좌표). 목표 상자도 이 크기로 그리게 objects에 넣는다. 마스크가 없으면 넓이로 어림한 상자다."""
        found = next((o for o in objects if o["target"]), None)
        if found is None or target is None:
            return None
        base = _read_json(self.root / "captures" / "base_target.json") or {}
        is_round = "yaw_base_deg" in base and base["yaw_base_deg"] is None  # 2_to_base.py가 둥근 물체로 봤다
        box = gripper_tools.target_box(mask, k, t, target.get("z_top_mm") or target["z_mm"], is_round) or {
            "x_mm": found["x_mm"], "y_mm": found["y_mm"], "long_mm": found["size_mm"] * 1.4, "short_mm": found["size_mm"] * 0.7, "yaw_deg": found["yaw_deg"], "round": is_round,
        }
        found.update({key: box[key] for key in ("x_mm", "y_mm", "yaw_deg", "long_mm", "short_mm", "round")})
        return box

    def _twin_grasp(self, box: dict | None, gripper: dict | None) -> dict | None:
        """마지막 경로의 2번과 5번에서 세 턱이 내려갈 곳과 닿을 곳. 경로나 물체, 그리퍼가 없으면 None."""
        p = pick_engine._latest
        if not p or box is None or gripper is None:
            return None
        others = [(c["x_mm"], c["y_mm"]) for c in self.places({})["classes"] if c["used"] and c["key"] != p["slot"]["key"]]
        poses = [pose for _, pose, _ in p["path"]]
        return gripper_tools.grasp(poses[pick_engine.GRIP_AT - 1], poses[pick_engine.RELEASE_AT - 1], p["raw"], p["target"], box, gripper, others)

    def _twin_joints(self, limits, poses: list, notes: list[str]) -> tuple[list | None, list]:
        """화면 속 HCR-3A(robot_view.py)의 관절값: 촬영 대기 자세, 경유점마다. 그릴 수 없으면 None·[]와 이유 한 줄."""
        home, joints, why = pick_engine.reach(self.root, True, limits, poses)
        if home is None:
            notes.append(why or "화면 속 로봇을 촬영 대기 자세로 놓지 못했습니다(자세가 없거나 팔이 닿지 않음).")
            return None, []
        if why:
            notes.append(f"화면 속 {why}. 움직임은 경유점 {len(joints)}까지만 보여 줍니다.")
        return home, joints

    def twin_robot(self, _body: dict) -> dict:
        """화면 속 HCR-3A 모양(robot_model/hcr3a.npz): DH 표와 링크 7개의 꼭짓점·삼각형(링크 좌표, mm). 화면이 처음 한 번 받는다."""
        path = self.root / "robot" / "robot_model" / "hcr3a.npz"
        if not path.exists():
            raise Reply("robot_model/hcr3a.npz가 없습니다. git에서 다시 받으세요.")
        data = np.load(path)
        links = [{"v": data[f"v{i}"].round(1).ravel().tolist(), "f": data[f"f{i}"].ravel().tolist()} for i in range(7)]
        return {"ok": True, "dh": data["dh"].tolist(), "links": links}

    # ---------- 그림 ----------

    def image_path(self, name: str) -> Path | None:
        folder = self.root / "captures"
        files = {"target": folder / "target.png", "scene": folder / "scene_color.png", "mask": folder / "target_mask.png"}
        return files.get(name)

    def _pixels(self, name: str, assets, flags: int) -> np.ndarray | None:
        path = self.image_path(name)
        if assets is not None:
            return assets[1].get(path)
        return cv2.imdecode(np.fromfile(path, dtype=np.uint8), flags) if path and path.is_file() else None

    def image_bytes(self, name: str, frame_id: str | None) -> bytes | None:
        if name == "depth":
            return operations.depth_png(self.root / "captures" / "scene_depth.tiff")
        path, assets = self.image_path(name), self.frame_assets
        if frame_id and (assets is None or assets[0] != frame_id):
            return None
        if assets is not None:
            job = assets[2].get(path)
            return job.result() if job else None
        return path.read_bytes() if path and path.is_file() else None


GET_ROUTES = {
    "/api/state": App.state,
    "/api/link": App.link,
    "/api/readiness": App.check,
    "/api/places": App.places,
    "/api/twin": App.twin,
    "/api/twin/robot": App.twin_robot,
    "/api/twin/run_status": App.twin_run_status,
    "/api/manager/summary": App.manager_summary,
    "/api/engineer/shot": App.shot_details,
    "/api/engineer/errors": App.position_errors,
    "/api/engineer/incidents": App.incidents,
    "/api/engineer/phone": App.phone_status,
}
POST_ROUTES = {
    "/api/twin/step": App.add_step_model,
    "/api/manager/insights": App.manager_insights,
    "/api/engineer/errors": App.add_position_error,
    "/api/engineer/tip": App.robot_tip,
    "/api/engineer/phone/test": App.phone_test,
    "/api/camera/check": App.check_camera,
    "/api/prepare": App.prepare,
    "/api/execute": App.execute,
    "/api/home/go": App.go_home,
    "/api/slots/reset": App.reset_slots,
    "/api/test/robot": App.test_robot,
    "/api/twin/scan": App.twin_scan,
    "/api/twin/obstacles": App.twin_obstacles,
    "/api/twin/plan": App.twin_plan,
    "/api/twin/execute": App.twin_execute,
    "/api/twin/resume": App.twin_resume,
    "/api/twin/stop": App.twin_stop,
    "/api/twin/macros": App.twin_macros,
    "/api/twin/jog": App.twin_jog,
    "/api/twin/places": App.twin_places,
    "/api/twin/sim/reset": App.twin_sim_reset,
}
UNLOCKED_POST_ROUTES = frozenset({"/api/twin/step", "/api/twin/stop", "/api/twin/resume", "/api/twin/plan", "/api/manager/insights", "/api/engineer/errors", "/api/engineer/phone/test"})


class Handler(SimpleHTTPRequestHandler):
    """정적 파일(app/)과 /api/. 다른 사이트에서 보낸 요청(로봇을 움직일 수 있다)은 Host·Origin·Content-Type으로 막는다."""

    app: App
    extensions_map: ClassVar[dict[str, str]] = {**SimpleHTTPRequestHandler.extensions_map, ".js": "text/javascript"}  # Windows 레지스트리가 .js를 text/plain으로 주면 모듈 스크립트가 안 열린다

    def __init__(self, *args, **kwargs) -> None:
        super().__init__(*args, directory=str(APP_DIR), **kwargs)

    def log_message(self, format: str, *args) -> None:  # 요청마다 찍는 줄은 터미널을 덮는다
        return

    def end_headers(self) -> None:
        if not getattr(self, "path", "/").startswith("/api/"):  # 저장소를 새로 받은 뒤 브라우저가 기억한 옛 app.js를 쓰지 않게 매번 바뀌었는지 묻게 한다
            self.send_header("Cache-Control", "no-cache")
        super().end_headers()

    def _send(self, status: int, data: dict) -> None:
        body = json.dumps(data, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        try:
            self.end_headers()
            self.wfile.write(body)
        except ConnectionError:
            self.close_connection = True

    def _local_host(self) -> bool:
        port = self.server.server_address[1]
        return self.headers.get("Host", "") in (f"{HOST}:{port}", f"localhost:{port}")

    def _same_origin(self) -> bool:
        origin = self.headers.get("Origin")
        return origin is None or origin == f"http://{self.headers.get('Host', '')}"

    def _call(self, func, body: dict, locked: bool) -> None:
        if locked and not self.app.lock.acquire(blocking=False):
            self._send(409, {"ok": False, "reason": BUSY})
            return
        reply = None
        try:
            reply = (200, func(self.app, body))
        except Reply as e:
            reply = (e.status, {"ok": False, "reason": e.reason})
        except SystemExit as e:  # 도구 함수는 화면에 보일 안내를 SystemExit으로 낸다
            reply = (200, {"ok": False, "reason": str(e)})
        finally:
            if locked:
                self.app.lock.release()
            if reply is None:  # 예상 못 한 오류: 화면이 멈추지 않게 원문을 「자세히」로 답하고, 오류는 터미널에도 그대로 찍힌다
                error = sys.exc_info()[1]
                reply = (500, {"ok": False, "reason": f"앱 오류가 났습니다. 강사에게 알려 주세요: {error}", "detail": traceback.format_exc()})
            self._send(*reply)

    def do_GET(self) -> None:
        if not self._local_host():
            self._send(403, {"ok": False, "reason": "이 컴퓨터의 주소(127.0.0.1)로만 열 수 있습니다."})
            return
        url = urlparse(self.path)
        path = url.path
        if path in GET_ROUTES:
            self._call(GET_ROUTES[path], {}, locked=False)
        elif path == "/api/twin/step_model":
            self._call(App.step_model_mesh, {"id": parse_qs(url.query).get("id", [""])[0]}, locked=False)
        elif path == "/api/engineer/incident":
            self._call(App.incident, {"id": parse_qs(url.query).get("id", [""])[0]}, locked=False)
        elif path == "/api/engineer/incident_image":
            query = parse_qs(url.query)
            name, kind = query.get("id", [""])[0], query.get("kind", [""])[0]
            self._image(lambda: operations.incident_image(self.app.root, name, kind), "image/jpeg" if kind == "color" else "image/png")
        elif path.startswith("/api/image/"):
            name, frame_id = path.rsplit("/", 1)[-1], parse_qs(url.query).get("frame", [None])[0]
            self._image(lambda: self.app.image_bytes(name, frame_id))
        elif path.startswith("/api/"):
            self._send(404, {"ok": False, "reason": "없는 주소입니다."})
        else:
            super().do_GET()

    def _image(self, read, kind: str = "image/png") -> None:
        try:
            data = read()
        except (ValueError, OSError) as error:
            self._send(500, {"ok": False, "reason": f"그림을 읽지 못했습니다: {error}"})
            return
        if data is None:
            self._send(404, {"ok": False, "reason": "그림이 아직 없습니다."})
            return
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _body(self) -> dict | None:
        length = int(self.headers.get("Content-Length") or 0)
        if length > (STEP_BODY_MAX if urlparse(self.path).path == "/api/twin/step" else BODY_MAX):
            return None
        try:
            data = json.loads(self.rfile.read(length) or b"{}")
        except ValueError:
            return None
        return data if isinstance(data, dict) else None

    def do_POST(self) -> None:
        json_type = self.headers.get("Content-Type", "").split(";")[0].strip() == "application/json"
        if not (self._local_host() and self._same_origin() and json_type):
            self._send(403, {"ok": False, "reason": "이 앱 화면에서 보낸 요청만 받습니다."})
            return
        path = urlparse(self.path).path
        func = POST_ROUTES.get(path)
        if func is None:
            self._send(404, {"ok": False, "reason": "없는 주소입니다."})
            return
        body = self._body()
        if body is None:
            self._send(400, {"ok": False, "reason": "요청 내용이 JSON 객체가 아닙니다."})
            return
        self._call(func, body, locked=(path not in UNLOCKED_POST_ROUTES))


def make_server(app: App, port: int = PORT) -> ThreadingHTTPServer:
    handler = type("BoundHandler", (Handler,), {"app": app})
    return ThreadingHTTPServer((HOST, port), handler)


def main() -> None:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description="ADV_ROBOT 시연 앱 / 디지털 트윈")
    parser.add_argument("mode", choices=("real", "sim"), help="실행 모드 (real 또는 sim)")
    parser.add_argument("--port", type=int, default=PORT, help="서버 포트 (기본 8765)")
    parser.add_argument("--no-browser", action="store_true", help="브라우저를 자동으로 열지 않음")
    args = parser.parse_args()
    real = args.mode == "real"
    app = App(ROOT, real=real)
    server = make_server(app, port=args.port)
    url = f"http://{HOST}:{server.server_address[1]}/"
    label = "실제 장비" if real else "시뮬레이션"
    print(f"ADV_ROBOT 시연 앱 — {label} 모드: {url}  (끝내려면 이 창에서 Ctrl+C)")
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("앱을 끝냈습니다.")
    finally:
        server.server_close()
        app.close()


if __name__ == "__main__":
    main()
