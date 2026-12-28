"""D9 시연 앱 — D1~D8 결과를 읽어 점검하고, 촬영 → 검출 → 경로 → 확인 → 동작으로 물체를 집어 옮긴다.

실행: python 9_app.py real       (카메라, HCR-3A, 그리퍼. 조가 스스로 실행한다)
- 이 컴퓨터(127.0.0.1)에서만 열린다. 화면은 app/ 폴더, API는 /api/ 아래다
- 로봇은 화면의 「동작」(경로 검사 통과 + 비상정지 확인 + 확인 번호)과 「촬영 대기 자세로 보내기」에서만 움직인다
- 한 번에 한 요청만 실행한다. 실행 중 다른 요청은 「실행 중」으로 거절한다
- 놓을 곳은 클래스마다 D7 place.json의 한 자리다. 앱은 그 파일을 고치지 않는다
- 「동작」 한 번마다 demo_log.csv에 한 줄을 더한다(실습 3 시연 기록)
"""

import csv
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

import grasp_view
import pick_engine
import readiness

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent  # code/
APP_DIR = HERE / "app"
HOST = "127.0.0.1"
PORT = 8765
CAMERA_IP = "192.168.23.203"
GRIPPER_QUIET_S = 5.0
BODY_MAX = 64 * 1024
BUSY = "실행 중입니다. 지금 실행이 끝난 뒤 다시 누르세요."
NOT_CONFIRMED = "확인이 빠졌습니다. 비상정지 버튼 옆에 사람이 있는지 확인하고 다시 누르세요. 로봇은 움직이지 않았습니다."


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

    마스크(D5 target_mask.png)가 없거나 비었거나 사진과 크기가 다르면 None이고, 그러면 디지털 트윈은 사진 속 물체를 옮기지 않는다.
    """
    if img is None or region is None or region.shape != img.shape[:2]:
        return None
    ring = (cv2.dilate(region, np.ones((15, 15), np.uint8)) > 0) & (region == 0)
    if not region.any() or not ring.any():
        return None
    b, g, r = (int(v) for v in np.median(img[ring], axis=0))
    return f"#{r:02x}{g:02x}{b:02x}"


def twin_objects(csv_path: Path, k: dict, t: np.ndarray, target_uv: tuple[float, float] | None) -> list[dict]:
    """D5 objects.csv의 물체마다 베이스 좌표 (가운데 X, Y, 위Z), 크기, 긴 쪽 방향. depth가 없는 물체는 뺀다.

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

    def __init__(self, root: Path) -> None:
        self.root = Path(root)
        self.lock = threading.Lock()
        self.moved = 0
        self.target_path: Path | None = None
        self.run_all = _load(self.root / "D8" / "2_run_all.py", "_d9_app_run_all")
        self.finder = _load(self.root / "D8" / "find_cylinder.py", "_d9_app_finder") if self.run_all.FIND_BY_HEIGHT else None
        self.camera_io = self.finder.dice_pick if self.finder else _load(self.root / "dice_pick" / "dice_pick.py", "_d9_camera")
        self.camera = self.camera_io.CameraSession()
        self.archive = ThreadPoolExecutor(max_workers=1, thread_name_prefix="d9-image")
        self.archive_done = None
        self.frame_assets = None  # (회차 ID, 배열, 저장 작업). 첫 앱 촬영 전에는 D8이 저장한 파일을 읽는다.
        self.timing_lock = threading.Lock()
        self.cycle_id = ""
        self.demo = datetime.now().strftime("%Y-%m-%d %H:%M")  # 앱을 켠 시각이 시연 하나의 이름이다
        self.demo_runs = 0
        self.stage_s: dict[str, float] = {}
        self.prepare_s = 0.0
        self.watch = None
        self.watch_lock = threading.Lock()
        self.gripper_seen: float | None = None

    def close(self) -> None:
        try:
            self.camera.close()
        finally:
            self.archive.shutdown()

    # ---------- 경로·파일 ----------

    def _robot(self):
        robot_io = pick_engine.load_robot_io(self.root)
        return robot_io, robot_io.load_limits(self.root / "D6" / "robot.json")

    def _stages(self) -> list[tuple[str, Path, list[str], list[Path]]]:
        d8 = self.root / "D8"
        return [
            (name, (d8 / folder).resolve(), args, [(d8 / out).resolve() for out in outs])
            for name, folder, args, outs in self.run_all.stage_plan(True, 0)[:3]  # 4단계(모션)는 pick_engine이 한다
        ]

    # ---------- 점검 ----------

    def state(self, _body: dict) -> dict:
        return {
            "ok": True, "real": True, "busy": self.lock.locked(), "moved": self.moved,
            "capture_needs_enter": self.finder is None,
        }

    def link(self, _body: dict) -> dict:
        robot_io, limits = self._robot()
        robot, camera = _answers([limits.ip, CAMERA_IP])
        with self.watch_lock:
            gripper = self._gripper_state(self._gripper_inputs(robot_io, limits.ip, robot))
        return {"ok": True, "robot": robot, "camera": camera, "gripper": gripper}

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
        items = readiness.run_all(self.root, True)
        failed = sum(r["status"] == "fail" for r in items)
        return {"ok": failed == 0, "items": items, "passed": sum(r["status"] == "ok" for r in items), "failed": failed, "total": len(items)}

    def check_camera(self, _body: dict) -> dict:
        """촬영을 시작한 뒤에는 앱이 사용하는 카메라 연결을 확인한다."""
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

    def _record_timing(self, cycle_id: str, event: str, timings: dict, **details) -> None:
        path = self.root / "D9" / "captures" / "timings.jsonl"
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
            return "촬영 대기 자세가 저장되어 있지 않습니다. code/D6에서 python 1_save_home.py real을 먼저 실행하세요."
        _, joints = robot_io.read_now(True, limits)
        diff = max(abs(a - b) for a, b in zip(joints, limits.home_joints_deg))
        if diff <= robot_io.HOME_TOL_DEG:
            return ""
        return f"로봇이 촬영 대기 자세가 아닙니다(관절 차이 최대 {diff:.1f}°, 허용 {robot_io.HOME_TOL_DEG}°). 「촬영 대기 자세로 보내기」를 누르세요."

    def _run_stages(self, frame: dict, pending: dict, timings: dict) -> tuple[list[dict], dict | None]:
        """촬영·검출·좌표변환을 D8 find_cylinder.py로 앱 안에서 돌린다(높이로 찾지 않으면 run_stage). (단계 결과, 멈췄으면 그 결과)."""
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

    def prepare(self, _body: dict) -> dict:
        began = time.perf_counter_ns()
        pick_engine.discard()  # 새로 찍다가 멈추면 전에 만든 경로가 남아 있지 않게 먼저 버린다
        self.cycle_id = uuid4().hex
        self.stage_s, self.prepare_s, self.target_path = {}, 0.0, None
        frame, pending, timings = {}, {}, {}
        out = {}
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
        return {**out, "prepare_s": round(self.prepare_s, 2), "frame_id": self.cycle_id if self.finder else None,
                "target_image": self.image_path("target") in pending if self.finder else self.image_path("target").is_file()}

    def _prepare(self, frame: dict, pending: dict, timings: dict) -> dict:
        began = time.perf_counter_ns()
        failed = self._failed_checks()
        timings["readiness"] = time.perf_counter_ns() - began
        if failed:
            raise Reply(f"준비 점검을 통과하지 못한 항목이 있습니다: {failed}. 왼쪽 점검 목록에서 고칠 날을 확인하세요.")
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
        base = _read_json(self.root / "D6" / "base_target.json") or {}
        found = _read_json(self.target_path) if self.target_path else None
        return {**p, "stage": "" if p["ok"] else "경로", "stages": stages, "target": found, "base": base, "moved": self.moved}

    # ---------- 동작 ----------

    def execute(self, body: dict) -> dict:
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
            timings = {**out.get("timings_ns", {}), "motion_readiness": readiness_ns,
                       "execute_total": time.perf_counter_ns() - began}
            if out["completed"]:
                timings["execute_to_home"] = engine_began - began + timings["engine_request_to_home"]
                out["execute_s"] = round(timings["execute_to_home"] / 1e9, 2)
                out["prepare_s"] = round(self.prepare_s, 2)
            out["total_s"] = round(self.prepare_s + timings.get("execute_to_home", 0) / 1e9, 1) if out["completed"] else ""
            self._record_timing(self.cycle_id, "execute", timings, ok=out["completed"], reason=out["reason"])
            try:
                self._log_demo(out)
            except (OSError, UnicodeError, csv.Error) as error:
                out["log_warning"] = f"시연 기록을 저장하지 못했습니다: {error}"
                print(out["log_warning"], file=sys.stderr)
        if out["ok"]:
            self.moved += 1
        return {**out, "moved": self.moved}

    def _log_demo(self, out: dict) -> None:
        """「동작」 한 번을 demo_log.csv 한 줄로 남긴다. 열은 2_summarize_log.py, 5_failure_cases.py가 그대로 읽는 모양이다."""
        self.demo_runs += 1
        done, obj, spot = out["completed"], out.get("object") or {}, out["slot"]
        stages = [self.stage_s.get(s, 0.0) for s in self.run_all.STAGES[:3]]
        row = [
            self.demo, self.demo_runs, datetime.now().strftime("%Y-%m-%d %H:%M:%S"), "실제 장비", "",
            "완주" if done else f"4단계 {self.run_all.STAGES[3]}", "" if done else out["reason"], *stages, round(sum(out.get("legs_s") or []), 1) if done else "",
            "기본", *([obj["name"], f"{obj['x_mm']:.1f}", f"{obj['y_mm']:.1f}", f"({spot['x_mm']:.1f}, {spot['y_mm']:.1f})"] if done else [""] * 4), out["total_s"],
        ]
        path = self.root / "D9" / "demo_log.csv"
        fields = ["시연", "회", "시각", "모드", "장면", "결과", "멈춘 이유", *(f"{s}_s" for s in self.run_all.STAGES),
                  "변형", "물체", "물체_X_mm", "물체_Y_mm", "놓을 곳", "전체_s"]
        header = []
        if path.exists():
            with path.open(encoding="utf-8-sig", newline="") as f:
                header = next(csv.reader(f), [])
        if header and header not in (fields, fields[:-1]):
            raise csv.Error(f"{path.name}의 열 구성이 예상과 다릅니다.")
        with path.open("a", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            if not header:
                w.writerow(fields)
            w.writerow(row[:len(header or fields)])

    def go_home(self, body: dict) -> dict:
        _confirmed(body)
        robot_io, limits = self._robot()
        robot = robot_io.connect(True, limits)
        try:
            robot_io.move_home(robot, limits)
        except robot_io.SafetyError as e:
            raise Reply(f"촬영 대기 자세로 가지 못했습니다: {e}") from None
        finally:
            robot.close()
        return {"ok": True, "reason": "촬영 대기 자세에 도착했습니다."}

    def reset_slots(self, _body: dict) -> dict:
        pick_engine.reset_slots(self.root)
        return {"ok": True, "reason": "놓을 곳을 모두 비웠습니다. 실제 놓을 곳의 물체도 치웠는지 보세요."}

    # ---------- 장비 테스트 (사람이 누를 때만) ----------

    def test_robot(self, _body: dict) -> dict:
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
        """작업 범위, 로봇(촬영 대기 자세)과 그리퍼, 카메라와 찍은 사진, 물체, 경로, 놓을 곳을 베이스 좌표(mm)로. 파일만 읽고 로봇에 접속하지 않는다."""
        assets = self.frame_assets
        to_base = _load(self.root / "D6" / "2_to_base.py", "to_base_twin")
        _, limits = self._robot()
        notes, camera, objects, box = [], None, [], None
        d5 = self.root / "D5"
        mask = self._pixels("mask", assets, cv2.IMREAD_GRAYSCALE)
        target = _read_json(self.target_path or d5 / "target.json") if assets is None or mask is not None else None
        try:
            t, _ = to_base.load_extrinsic(self.root / "D6" / "T_base_cam.json")
            k = to_base.load_intrinsics(self.root / "D6" / "intrinsics.json")
            camera = {
                "position": [round(float(a), 1) + 0.0 for a in t[:3, 3]], "look": [round(float(a), 4) + 0.0 for a in t[:3, 2]],
                "up": [round(float(-a), 4) + 0.0 for a in t[:3, 1]], "fov_deg": round(math.degrees(2 * math.atan(k["cy"] / k["fy"])), 1),
                "aspect": round(k["cx"] / k["cy"], 3),
                "on_wrist": (_read_json(self.root / "D6" / "T_base_cam.json") or {}).get("setup") == "eye_in_hand",  # 손목 카메라는 로봇과 함께 움직인다
            }
            if assets is None or target is not None:
                objects = twin_objects(d5 / "objects.csv", k, t, (target["u"], target["v"]) if target else None)
            box = self._target_box(objects, target, k, t, mask)
            names = readiness._class_names(self.root) or {}  # objects.csv의 class는 번호다. torch가 없으면 번호 그대로
            for o in objects:
                o["class"] = names.get(int(o["class"]), o["class"]) if o["class"].isdigit() else o["class"]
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
        notes += grasp_view.warnings(grasp) if grasp else []
        photo = next((name for name in ("target", "scene")
                      if (self.image_path(name).is_file() if assets is None else self.image_path(name) in assets[1])), None)
        base = _read_json(self.root / "D6" / "base_target.json") if assets is None or target is not None else None
        fill = photo_fill(self._pixels(photo, assets, cv2.IMREAD_COLOR), mask) if photo else None
        if assets is not self.frame_assets:
            raise Reply(BUSY, 409)
        return {
            "ok": True, "real": True, "box": [list(axis) for axis in limits.workspace_mm],
            "home": None if h is None else [h.x_mm, h.y_mm, h.z_mm, *h.rotation_deg], "home_joints": home_joints, "path_joints": path_joints,
            "camera": camera, "photo": photo, "gripper": gripper, "objects": objects, "base_target": base,
            "photo_fill": fill, "frame_id": assets[0] if assets is not None else None,
            "path": path, "grasp": grasp, "slot": pick_engine._latest.get("slot"), "places": self.places({})["classes"], "notes": notes,
            "grip_at": pick_engine.GRIP_AT, "release_at": pick_engine.RELEASE_AT,  # 경로 재생 때 집고 놓는 경유점 번호
        }

    def _target_box(self, objects: list[dict], target: dict | None, k: dict, t: np.ndarray, mask: np.ndarray | None) -> dict | None:
        """목표 물체의 bbox(베이스 좌표). 목표 상자도 이 크기로 그리게 objects에 넣는다. 마스크가 없으면 넓이로 어림한 상자다."""
        found = next((o for o in objects if o["target"]), None)
        if found is None or target is None:
            return None
        base = _read_json(self.root / "D6" / "base_target.json") or {}
        is_round = "yaw_base_deg" in base and base["yaw_base_deg"] is None  # D6가 둥근 물체로 봤다
        box = grasp_view.target_box(mask, k, t, target.get("z_top_mm") or target["z_mm"], is_round) or {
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
        return grasp_view.grasp(poses[pick_engine.GRIP_AT - 1], poses[pick_engine.RELEASE_AT - 1], p["raw"], p["target"], box, gripper, others)

    def _twin_joints(self, limits, poses: list, notes: list[str]) -> tuple[list | None, list]:
        """화면 속 HCR-3A(D3 robot_view.py)의 관절값: 촬영 대기 자세, 경유점마다. 그릴 수 없으면 None·[]와 이유 한 줄."""
        home, joints, why = pick_engine.reach(self.root, True, limits, poses)
        if home is None:
            notes.append(why or "화면 속 로봇을 촬영 대기 자세로 놓지 못했습니다(자세가 없거나 팔이 닿지 않음).")
            return None, []
        if why:
            notes.append(f"화면 속 {why}. 움직임은 경유점 {len(joints)}까지만 보여 줍니다.")
        return home, joints

    def twin_robot(self, _body: dict) -> dict:
        """화면 속 HCR-3A 모양(D3 robot_model/hcr3a.npz): DH 표와 링크 7개의 꼭짓점·삼각형(링크 좌표, mm). 화면이 처음 한 번 받는다."""
        path = self.root / "D3" / "robot_model" / "hcr3a.npz"
        if not path.exists():
            raise Reply("D3/robot_model/hcr3a.npz가 없습니다. 강사에게 D3 폴더를 다시 받으세요.")
        data = np.load(path)
        links = [{"v": data[f"v{i}"].round(1).ravel().tolist(), "f": data[f"f{i}"].ravel().tolist()} for i in range(7)]
        return {"ok": True, "dh": data["dh"].tolist(), "links": links}

    # ---------- 그림 ----------

    def image_path(self, name: str) -> Path | None:
        folder = self.root / "D5" / "captures"
        files = {"target": folder / "target.png", "scene": folder / "scene_color.png", "mask": folder / "target_mask.png"}
        return files.get(name)

    def _pixels(self, name: str, assets, flags: int) -> np.ndarray | None:
        path = self.image_path(name)
        if assets is not None:
            return assets[1].get(path)
        return cv2.imdecode(np.fromfile(path, dtype=np.uint8), flags) if path and path.is_file() else None

    def image_bytes(self, name: str, frame_id: str | None) -> bytes | None:
        path, assets = self.image_path(name), self.frame_assets
        if frame_id and (assets is None or assets[0] != frame_id):
            return None
        if assets is not None:
            job = assets[2].get(path)
            return job.result() if job else None
        return path.read_bytes() if path and path.is_file() else None


GET_ROUTES = {
    "/api/state": App.state, "/api/link": App.link, "/api/readiness": App.check, "/api/places": App.places,
    "/api/twin": App.twin, "/api/twin/robot": App.twin_robot,
}
POST_ROUTES = {
    "/api/camera/check": App.check_camera, "/api/prepare": App.prepare,
    "/api/execute": App.execute, "/api/home/go": App.go_home,
    "/api/slots/reset": App.reset_slots, "/api/test/robot": App.test_robot,
}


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
        except SystemExit as e:  # D6~D8 함수는 학생에게 보일 안내를 SystemExit으로 낸다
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
        elif path.startswith("/api/image/"):
            self._image(path.rsplit("/", 1)[-1], parse_qs(url.query).get("frame", [None])[0])
        elif path.startswith("/api/"):
            self._send(404, {"ok": False, "reason": "없는 주소입니다."})
        else:
            super().do_GET()

    def _image(self, name: str, frame_id: str | None) -> None:
        try:
            data = self.app.image_bytes(name, frame_id)
        except (ValueError, OSError) as error:
            self._send(500, {"ok": False, "reason": f"그림을 읽지 못했습니다: {error}"})
            return
        if data is None:
            self._send(404, {"ok": False, "reason": "그림이 아직 없습니다."})
            return
        self.send_response(200)
        self.send_header("Content-Type", "image/png")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _body(self) -> dict | None:
        length = int(self.headers.get("Content-Length") or 0)
        if length > BODY_MAX:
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
        func = POST_ROUTES.get(urlparse(self.path).path)
        if func is None:
            self._send(404, {"ok": False, "reason": "없는 주소입니다."})
            return
        body = self._body()
        if body is None:
            self._send(400, {"ok": False, "reason": "요청 내용이 JSON 객체가 아닙니다."})
            return
        self._call(func, body, locked=True)


def make_server(app: App) -> ThreadingHTTPServer:
    handler = type("BoundHandler", (Handler,), {"app": app})
    server = ThreadingHTTPServer((HOST, PORT), handler)
    server.daemon_threads = False  # 종료 때 요청이 끝난 다음 카메라와 저장 작업을 정리한다.
    return server


def main() -> None:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    if sys.argv[1:] != ["real"]:
        raise SystemExit("python 9_app.py real로 실행하세요. 실제 로봇에 연결하는 앱입니다.")
    app = App(ROOT)
    server = make_server(app)
    url = f"http://{HOST}:{server.server_address[1]}/"
    print(f"D9 시연 앱 — 실제 장비 모드: {url}  (끝내려면 이 창에서 Ctrl+C)")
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
