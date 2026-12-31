import base64
import csv
import ctypes
import json
import math
import re
import shutil
import statistics
import subprocess
import sys
import threading
import time
from collections import Counter
from ctypes import POINTER, byref, c_ulong, c_void_p
from datetime import date, datetime, timedelta
from pathlib import Path

import cv2
import numpy as np

SHIFTS = (("오전조", 6), ("오후조", 14), ("야간조", 22))
SOURCES = {"engineer": "시험 점검", "operator": "작업자 3D 실행"}
DAY_CHOICES = (7, 30, 90)
RETRY_WINDOW = timedelta(minutes=10)
FAIL_STREAK = 3
RECENT_RUNS = 10
CYCLE_MIN_RUNS = 8
GOOD_MM = 2.0
ERROR_LIMIT_MM = 100.0
INCIDENT_ID = re.compile(r"(\d{8}_\d{6})_(real|sim)_(engineer|operator)(?:_\d+)?")
INCIDENT_KEEP = 200
SIGNAL_BEFORE_S = 5.0
SIGNAL_AFTER_S = 60.0
OLD_SHOT_S = 300.0
DEPTH_GOOD = 0.9

RUN_FIELDS = ["시각", "모드", "물체", "결과", "멈춘 이유", "옮긴_수", "동작_s"]
EVENT_FIELDS = ["시각", "종류", "내용"]
ERROR_FIELDS = [
    "시각", "모드", "보정", "물체", "측정_X_mm", "측정_Y_mm", "측정_Z_mm",
    "실제_X_mm", "실제_Y_mm", "실제_Z_mm", "차이_X_mm", "차이_Y_mm", "차이_Z_mm",
]

_file_lock = threading.Lock()


def _number(raw):
    try:
        value = float(raw)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def _time(raw):
    try:
        return datetime.strptime(str(raw or "").strip(), "%Y-%m-%d %H:%M:%S")
    except ValueError:
        return None


def read_rows(path: Path) -> list[dict]:
    try:
        with path.open(encoding="utf-8-sig", newline="") as f:
            return list(csv.DictReader(f))
    except (OSError, UnicodeDecodeError, csv.Error):
        return []


def append_row(path: Path, fields: list[str], row: dict) -> None:
    with _file_lock:
        path.parent.mkdir(parents=True, exist_ok=True)
        fresh = not path.exists() or path.stat().st_size == 0
        with path.open("a", encoding="utf-8-sig" if fresh else "utf-8", newline="") as f:
            writer = csv.DictWriter(f, fields)
            if fresh:
                writer.writeheader()
            writer.writerow(row)


def _now_text() -> str:
    return datetime.now().strftime("%Y-%m-%d %H:%M:%S")


def log_run(root: Path, real: bool, name: str, result: str, reason: str, count: int, seconds: float | None, when: datetime | None = None) -> None:
    append_row(Path(root) / "logs" / "twin_log.csv", RUN_FIELDS, {
        "시각": _text(when or datetime.now()), "모드": "real" if real else "sim", "물체": name, "결과": result,
        "멈춘 이유": reason, "옮긴_수": count, "동작_s": "" if seconds is None else round(seconds, 2),
    })


def log_event(root: Path, kind: str, detail: str) -> None:
    append_row(Path(root) / "logs" / "robot_events.csv", EVENT_FIELDS, {"시각": _now_text(), "종류": kind, "내용": detail})


def incident_folder(root: Path) -> Path:
    return Path(root) / "captures" / "incidents"


def save_incident(root: Path, when: datetime, real: bool, source: str, data: dict, color: np.ndarray | None = None, depth: np.ndarray | None = None) -> str:
    folder, mode = incident_folder(root), "real" if real else "sim"
    folder.mkdir(parents=True, exist_ok=True)
    base = name = f"{when:%Y%m%d_%H%M%S}_{mode}_{source}"
    number = 1
    while (folder / name).exists():
        number += 1
        name = f"{base}_{number}"
    temp = folder / f"{name}.tmp"
    shutil.rmtree(temp, ignore_errors=True)
    temp.mkdir()
    if color is not None:
        ok, image = cv2.imencode(".jpg", color, [cv2.IMWRITE_JPEG_QUALITY, 88])
        if ok:
            (temp / "color.jpg").write_bytes(image.tobytes())
    image = None if depth is None else depth_image(depth)
    if image is not None:
        (temp / "depth.png").write_bytes(image)
    record = {**data, "time": _text(when), "mode": mode, "source": source, "position": position_errors(root, mode)["summary"]}
    (temp / "incident.json").write_text(json.dumps(record, ensure_ascii=False, indent=1), encoding="utf-8")
    temp.rename(folder / name)
    for old in _incident_ids(root)[INCIDENT_KEEP:]:
        shutil.rmtree(folder / old, ignore_errors=True)
    return name


def _incident_ids(root: Path) -> list[str]:
    folder = incident_folder(root)
    if not folder.is_dir():
        return []
    return sorted((p.name for p in folder.iterdir() if INCIDENT_ID.fullmatch(p.name)), reverse=True)


def _incident_keys(root: Path) -> dict[tuple, str]:
    keys = {}
    for name in reversed(_incident_ids(root)):
        stamp, mode, source = INCIDENT_ID.fullmatch(name).groups()
        keys[(datetime.strptime(stamp, "%Y%m%d_%H%M%S"), mode, source)] = name
    return keys


def _read_incident(root: Path, name: str) -> dict | None:
    if not isinstance(name, str) or not INCIDENT_ID.fullmatch(name):
        return None
    try:
        data = json.loads((incident_folder(root) / name / "incident.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    return data if isinstance(data, dict) else None


def incident_list(root: Path) -> dict:
    items = []
    for name in _incident_ids(root):
        data = _read_incident(root, name)
        if data is not None:
            items.append({"id": name, "time": data["time"], "mode": data["mode"], "source": SOURCES[data["source"]],
                          "object": data.get("object") or "미확인", "reason": data.get("reason") or ""})
    last_ok = {run["mode"]: _text(run["when"]) for run in load_runs(root) if run["result"] == "완주"}
    return {"ok": True, "items": items, "last_ok": last_ok}


def incident_image(root: Path, name: str, kind: str) -> bytes | None:
    file = {"color": "color.jpg", "depth": "depth.png"}.get(kind)
    if file is None or not INCIDENT_ID.fullmatch(name or ""):
        return None
    path = incident_folder(root) / name / file
    return path.read_bytes() if path.is_file() else None


def _hints(data: dict, signals: list[dict]) -> list[dict]:
    hints = [{"kind": "fail", "text": f"{s['time'][11:]}에 로봇 {s['kind']} 신호가 왔습니다 ({s['detail']})."} for s in signals]
    if data["mode"] == "sim":
        return hints
    shot = data.get("shot")
    if shot is None:
        hints.append({"kind": "warn", "text": "실패 전에 찍은 사진이 남아 있지 않아 장면을 확인할 수 없습니다."})
    else:
        if shot["age_s"] > OLD_SHOT_S:
            hints.append({"kind": "warn", "text": f"사진을 찍은 지 {shot['age_s'] / 60:.0f}분 뒤에 실패했습니다. 그사이 물체나 장애물이 움직였을 수 있습니다."})
        valid = shot.get("valid_target")
        if valid is not None and valid < DEPTH_GOOD:
            hints.append({"kind": "warn", "text": f"목표 물체의 거리를 {valid * 100:.0f}%만 쟀습니다. 물체 위치나 높이가 틀렸을 수 있습니다."})
    position = data.get("position") or {}
    if position.get("kind") == "warn":
        hints.append({"kind": "warn", "text": f"그때까지 잰 위치 오차: {position['verdict']} (XY 최대 {position['max_xy']} mm)"})
    elif not position.get("n"):
        hints.append({"kind": "info", "text": "그때 보정으로 위치 오차를 잰 기록이 없습니다. 위치가 어긋났는지는 알 수 없습니다."})
    return hints


def incident_detail(root: Path, name: str) -> dict | None:
    data = _read_incident(root, name)
    if data is None:
        return None
    when, signals = _time(data["time"]), []
    if data["mode"] == "real" and when is not None:
        first = when - timedelta(seconds=(data.get("seconds") or 0) + SIGNAL_BEFORE_S)
        for row in read_rows(Path(root) / "logs" / "robot_events.csv"):
            at = _time(row.get("시각"))
            if at is not None and first <= at <= when + timedelta(seconds=SIGNAL_AFTER_S):
                signals.append({"time": _text(at), "kind": row.get("종류") or "안전", "detail": row.get("내용") or ""})
    folder = incident_folder(root) / name
    return {
        **data, "ok": True, "id": name, "source": SOURCES[data["source"]], "signals": signals, "hints": _hints(data, signals),
        "images": [kind for kind, file in (("color", "color.jpg"), ("depth", "depth.png")) if (folder / file).is_file()],
    }


def shift_of(when: datetime) -> tuple[date, str]:
    for name, start in reversed(SHIFTS):
        if when.hour >= start:
            return when.date(), name
    return when.date() - timedelta(days=1), SHIFTS[-1][0]


def load_runs(root: Path) -> list[dict]:
    logs, runs = Path(root) / "logs", []
    for row in read_rows(logs / "demo_log.csv"):
        when = _time(row.get("시각"))
        if when is None or not row.get("결과"):
            continue
        done = row["결과"].strip() == "완주"
        seconds = _number(row.get("전체_s"))
        if seconds is None:
            parts = [_number(row.get(c)) for c in ("촬영_s", "검출_s", "좌표변환_s", "모션+DO_s")]
            seconds = sum(parts) if None not in parts else None
        runs.append({
            "when": when, "mode": "real" if "실제" in (row.get("모드") or "") else "sim", "source": "engineer",
            "object": (row.get("물체") or "").strip() or "미확인", "result": "완주" if done else "실패",
            "reason": "" if done else (row.get("멈춘 이유") or row["결과"]).strip(),
            "count": int(done), "cycle_s": seconds if done else None,
        })
    for row in read_rows(logs / "twin_log.csv"):
        when = _time(row.get("시각"))
        if when is None or row.get("결과") not in ("완주", "실패", "중단"):
            continue
        count, seconds = int(_number(row.get("옮긴_수")) or 0), _number(row.get("동작_s"))
        done = row["결과"] == "완주"
        runs.append({
            "when": when, "mode": row.get("모드") or "sim", "source": "operator",
            "object": (row.get("물체") or "").strip() or "미확인", "result": row["결과"], "reason": (row.get("멈춘 이유") or "").strip(),
            "count": count, "cycle_s": seconds / count if done and count and seconds is not None else None,
        })
    runs.sort(key=lambda r: r["when"])
    keys = _incident_keys(root)
    last_failed: dict[tuple, datetime] = {}
    for run in runs:
        key = (run["mode"], run["source"])
        failed_at = last_failed.pop(key, None)
        run["retry"] = failed_at is not None and run["when"] - failed_at <= RETRY_WINDOW
        if run["result"] == "실패":
            last_failed[key] = run["when"]
        run["day"], run["shift"] = shift_of(run["when"])
        run["incident"] = keys.get((run["when"], run["mode"], run["source"])) if run["result"] == "실패" else None
    return runs


def _mean(values) -> float | None:
    values = [v for v in values if v is not None]
    return round(statistics.fmean(values), 2) if values else None


def _text(when: datetime) -> str:
    return when.strftime("%Y-%m-%d %H:%M:%S")


def _near_incident(runs: list[dict], at: datetime) -> str | None:
    near = []
    for run in runs:
        gap = (at - run["when"]).total_seconds()
        if run["incident"] and -SIGNAL_AFTER_S <= gap <= SIGNAL_AFTER_S:
            near.append((abs(gap), run["incident"]))
    return min(near)[1] if near else None


def _last_incident(runs: list[dict]) -> str | None:
    return next((r["incident"] for r in reversed(runs) if r["incident"]), None)


def find_anomalies(runs: list[dict], events: list[dict]) -> list[dict]:
    found = [
        {"level": "fail", "time": e["time"], "title": f"로봇 {e['kind']} 신호", "detail": e["detail"], "incident": _near_incident(runs, _time(e["time"]))}
        for e in events
    ]
    streak: list[dict] = []
    for run in [*(r for r in runs if r["result"] != "중단"), None]:
        if run is not None and run["result"] == "실패":
            streak.append(run)
            continue
        if len(streak) >= FAIL_STREAK:
            found.append({
                "level": "fail", "time": _text(streak[-1]["when"]), "title": f"연속 실패 {len(streak)}회",
                "detail": f"마지막 이유: {streak[-1]['reason'] or '기록 없음'}", "incident": _last_incident(streak),
            })
        streak = []
    judged = [r for r in runs if r["result"] != "중단"]
    recent, before = judged[-RECENT_RUNS:], judged[:-RECENT_RUNS]
    if len(before) >= RECENT_RUNS:
        for label, hit in (("실패", lambda r: r["result"] == "실패"), ("재시도", lambda r: r["retry"])):
            now_n, old_rate = sum(map(hit, recent)), sum(map(hit, before)) / len(before)
            if now_n >= 3 and now_n / len(recent) >= 2 * old_rate:
                found.append({
                    "level": "warn", "time": _text(recent[-1]["when"]), "title": f"{label} 급증",
                    "detail": f"최근 {len(recent)}회 중 {now_n}회. 그 전 평균은 {len(recent)}회당 {old_rate * len(recent):.1f}회",
                    "incident": _last_incident(recent),
                })
    groups: dict[tuple, list[dict]] = {}
    for run in runs:
        if run["cycle_s"] is not None:
            groups.setdefault((run["source"], run["object"]), []).append(run)
    for (source, name), group in groups.items():
        if len(group) < CYCLE_MIN_RUNS:
            continue
        times = [r["cycle_s"] for r in group]
        middle = statistics.median(times)
        spread = 1.4826 * statistics.median(abs(t - middle) for t in times)
        limit = max(middle + 3 * spread, middle * 1.2)
        found += [{
            "level": "warn", "time": _text(r["when"]), "title": "사이클 시간 지연",
            "detail": f"{SOURCES[source]} · {name} {r['cycle_s']:.1f}초 (보통 {middle:.1f}초, 기준 {limit:.1f}초)",
        } for r in group if r["cycle_s"] > limit]
    return sorted(found, key=lambda a: a["time"], reverse=True)


def insights(root: Path, days: int = 30, mode: str = "real", now: datetime | None = None) -> dict:
    now = now or datetime.now()
    days = days if days in DAY_CHOICES else 30
    mode = "sim" if mode == "sim" else "real"
    today = shift_of(now)[0]
    first = today - timedelta(days=days - 1)
    runs = [r for r in load_runs(root) if r["mode"] == mode and first <= r["day"] <= today]
    events = []
    if mode == "real":
        for row in read_rows(Path(root) / "logs" / "robot_events.csv"):
            when = _time(row.get("시각"))
            if when is not None and first <= shift_of(when)[0] <= today:
                events.append({"time": _text(when), "kind": row.get("종류") or "안전", "detail": row.get("내용") or ""})
    names = [name for name, _ in SHIFTS]
    daily = []
    for i in range(days):
        day = first + timedelta(days=i)
        group = [r for r in runs if r["day"] == day]
        daily.append({
            "date": day.isoformat(),
            "by_shift": [sum(r["count"] for r in group if r["shift"] == name) for name in names],
            "produced": sum(r["count"] for r in group),
            "failed": sum(r["result"] == "실패" for r in group),
            "cycle": {s: _mean(r["cycle_s"] for r in group if r["source"] == s) for s in SOURCES},
        })
    done, failed = sum(r["result"] == "완주" for r in runs), sum(r["result"] == "실패" for r in runs)
    objects = []
    for name in sorted({r["object"] for r in runs}):
        group = [r for r in runs if r["object"] == name]
        objects.append({
            "name": name, "produced": sum(r["count"] for r in group), "failed": sum(r["result"] == "실패" for r in group),
            "cycle": {s: _mean(r["cycle_s"] for r in group if r["source"] == s) for s in SOURCES},
        })
    reasons = Counter(r["reason"] or "기록 없음" for r in runs if r["result"] == "실패")
    return {
        "ok": True, "days": days, "mode": mode, "from": first.isoformat(), "to": today.isoformat(), "made": _text(now),
        "shifts": [{"name": n, "from": h, "to": SHIFTS[(i + 1) % len(SHIFTS)][1]} for i, (n, h) in enumerate(SHIFTS)],
        "sources": SOURCES, "daily": daily,
        "totals": {
            "produced": sum(r["count"] for r in runs), "done": done, "failed": failed,
            "stopped": sum(r["result"] == "중단" for r in runs),
            "rate": round(100 * done / (done + failed), 1) if done + failed else None,
            "retries": sum(r["retry"] for r in runs), "events": len(events),
            "cycle": {s: _mean(r["cycle_s"] for r in runs if r["source"] == s) for s in SOURCES},
        },
        "objects": objects, "reasons": [{"reason": k, "count": n, "incident": _last_incident([r for r in runs if r["result"] == "실패" and (r["reason"] or "기록 없음") == k])}
                                        for k, n in reasons.most_common()],
        "anomalies": find_anomalies(runs, events), "position": position_errors(root, mode)["summary"],
        "runs": [{
            "time": _text(r["when"]), "day": r["day"].isoformat(), "shift": r["shift"], "source": SOURCES[r["source"]], "object": r["object"],
            "result": r["result"], "count": r["count"], "cycle_s": None if r["cycle_s"] is None else round(r["cycle_s"], 2),
            "retry": r["retry"], "reason": r["reason"],
        } for r in runs],
    }


def calibration_tag(root: Path) -> str:
    try:
        data = json.loads((Path(root) / "config" / "T_base_cam.json").read_text(encoding="utf-8"))
        matrix = [float(v) for row in data["T_base_cam"][:3] for v in row]
    except (OSError, ValueError, KeyError, TypeError):
        return "없음"
    return f"{data.get('date') or '날짜 없음'} · {sum((i + 1) * v for i, v in enumerate(matrix)):.3f}"


def add_position_error(root: Path, mode: str, measured: dict, actual: dict) -> dict:
    row = {"시각": _now_text(), "모드": mode, "보정": calibration_tag(root), "물체": measured["name"]}
    for axis, key in (("X", "x_mm"), ("Y", "y_mm"), ("Z", "z_mm")):
        m, a = _number(measured.get(key)), actual.get(key)
        row[f"측정_{axis}_mm"] = "" if m is None else round(m, 2)
        row[f"실제_{axis}_mm"] = "" if a is None else round(a, 2)
        row[f"차이_{axis}_mm"] = "" if m is None or a is None else round(m - a, 2)
    append_row(Path(root) / "logs" / "position_error.csv", ERROR_FIELDS, row)
    return row


def position_errors(root: Path, mode: str) -> dict:
    tag, rows = calibration_tag(root), []
    for row in read_rows(Path(root) / "logs" / "position_error.csv"):
        dx, dy = _number(row.get("차이_X_mm")), _number(row.get("차이_Y_mm"))
        if row.get("모드") != mode or row.get("보정") != tag or dx is None or dy is None:
            continue
        rows.append({
            "time": row.get("시각") or "", "name": row.get("물체") or "",
            "actual": [_number(row.get(f"실제_{a}_mm")) for a in "XYZ"], "measured": [_number(row.get(f"측정_{a}_mm")) for a in "XYZ"],
            "dx": dx, "dy": dy, "dz": _number(row.get("차이_Z_mm")), "xy": round(math.hypot(dx, dy), 2),
        })
    summary = {"n": len(rows), "calibration": tag.split(" · ")[0], "kind": "info", "verdict": "아직 기록이 없습니다."}
    if rows:
        mx, my = statistics.fmean(r["dx"] for r in rows), statistics.fmean(r["dy"] for r in rows)
        bias = math.hypot(mx, my)
        spread = math.sqrt(statistics.fmean((r["dx"] - mx) ** 2 + (r["dy"] - my) ** 2 for r in rows))
        summary.update({
            "mean_dx": round(mx, 2), "mean_dy": round(my, 2), "mean_dz": _mean(r["dz"] for r in rows),
            "rms_xy": round(math.sqrt(statistics.fmean(r["xy"] ** 2 for r in rows)), 2),
            "max_xy": max(r["xy"] for r in rows), "bias": round(bias, 2), "spread": round(spread, 2),
        })
        if len(rows) < 3:
            summary["verdict"] = "3번 이상, 작업 공간의 서로 다른 자리에서 재면 원인을 짚어 줍니다."
        elif bias <= GOOD_MM and spread <= GOOD_MM:
            summary.update(kind="ok", verdict=f"치우침과 흩어짐이 모두 {GOOD_MM:g} mm 이내입니다.")
        elif bias > spread:
            summary.update(kind="warn", verdict="한쪽으로 치우쳐 있습니다. 카메라 보정이나 홈 자세가 맞는지 먼저 확인하세요.")
        else:
            summary.update(kind="warn", verdict="자리마다 오차가 다릅니다. depth 구멍, 물체를 놓은 위치, 카메라 고정 상태를 확인하세요.")
    return {"rows": rows[::-1][:20], "summary": summary}


def last_prepare(root: Path) -> dict | None:
    try:
        lines = (Path(root) / "captures" / "timings.jsonl").read_text(encoding="utf-8").splitlines()
    except (OSError, UnicodeDecodeError):
        return None
    for line in reversed(lines):
        if '"event": "prepare"' in line:
            try:
                return json.loads(line)
            except ValueError:
                continue
    return None


def read_depth(path: Path) -> np.ndarray | None:
    if not path.is_file():
        return None
    depth = cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
    return depth if depth is not None and depth.ndim == 2 else None


def _depth_range(depth: np.ndarray) -> tuple[np.ndarray, float, float]:
    valid = np.isfinite(depth) & (depth > 0)
    if not valid.any():
        return valid, 0.0, 0.0
    low, high = np.percentile(depth[valid], (2, 98))
    return valid, float(low), float(high)


def depth_png(path: Path) -> bytes | None:
    depth = read_depth(path)
    return None if depth is None else depth_image(depth)


def depth_image(depth: np.ndarray) -> bytes | None:
    valid, low, high = _depth_range(depth)
    level = np.clip((np.where(valid, depth, high) - low) / max(high - low, 1e-6), 0, 1)
    near, far = np.array([126, 61, 14.0]), np.array([253, 227, 204.0])
    image = (near + (far - near) * level[..., None]).astype(np.uint8)
    image[~valid] = (48, 114, 244)
    ok, data = cv2.imencode(".png", image)
    return data.tobytes() if ok else None


def shot_details(root: Path) -> dict:
    captures = Path(root) / "captures"
    entry = last_prepare(root)
    objects = []
    for row in read_rows(captures / "objects.csv"):
        objects.append({"name": row.get("class") or "물체", **{k: _number(row.get(k)) for k in ("score", "z_mm", "z_top_mm", "area_px", "nan_pct")}})
    out = {"ok": True, "taken": None, "objects": objects, "depth": None}
    if entry:
        timing, quality = entry.get("timings_ns") or {}, entry.get("depth_quality") or {}
        out["taken"] = {
            "time": str(entry.get("time") or "")[:19].replace("T", " "), "ok": bool(entry.get("ok")), "reason": entry.get("reason") or "",
            "stages": [{"name": n, "s": round(timing[k] / 1e9, 2)} for n, k in (
                ("촬영", "capture_stage"), ("검출", "detection"), ("좌표", "base_coordinates"), ("경로", "plan"), ("전체", "prepare_total")) if k in timing],
            "camera": entry.get("camera_settings") or {}, "base": entry.get("base_target"),
            "valid_frame": quality.get("frame_valid_fraction"), "valid_target": quality.get("target_bbox_valid_fraction"),
        }
    depth = read_depth(captures / "scene_depth.tiff")
    if depth is not None:
        valid, low, high = _depth_range(depth)
        out["depth"] = {"near_mm": round(low, 1), "far_mm": round(high, 1), "valid": round(float(valid.mean()), 4), "width": depth.shape[1], "height": depth.shape[0]}
    return out


class _Guid(ctypes.Structure):
    _fields_ = [("a", c_ulong), ("b", ctypes.c_ushort), ("c", ctypes.c_ushort), ("d", ctypes.c_ubyte * 8)]


def camera_names() -> list[str]:
    if sys.platform != "win32":
        return []
    ole, platform, media = ctypes.windll.ole32, ctypes.windll.mfplat, ctypes.windll.mf

    def guid(text):
        value = _Guid()
        ole.CLSIDFromString(ctypes.c_wchar_p(text), byref(value))
        return byref(value)

    def call(pointer, index, types=(), *args):
        address = ctypes.cast(pointer, POINTER(POINTER(c_void_p)))[0][index]
        return ctypes.WINFUNCTYPE(ctypes.c_long, c_void_p, *types)(address)(pointer, *args)

    names, started = [], ole.CoInitializeEx(None, 0) in (0, 1)
    wanted, devices, count = c_void_p(), POINTER(c_void_p)(), c_ulong()
    platform.MFStartup(0x20070, 0)
    try:
        if platform.MFCreateAttributes(byref(wanted), 1) != 0:
            return []
        call(wanted, 24, (c_void_p, c_void_p), guid("{C60AC5FE-252A-478F-A0EF-BC8FA5F7CAD3}"), guid("{8AC3587A-4AE7-42D8-99E0-0A6013EEF90F}"))
        if media.MFEnumDeviceSources(wanted, byref(devices), byref(count)) != 0:
            return []
        for i in range(count.value):
            device, text, size = c_void_p(devices[i]), c_void_p(), c_ulong()
            found = call(device, 13, (c_void_p, c_void_p, c_void_p), guid("{60D0E559-52F8-4FA2-BBCE-ACDB34A8EC01}"), byref(text), byref(size)) == 0
            names.append(ctypes.wstring_at(text.value) if found else "")
            ole.CoTaskMemFree(text)
            call(device, 2)
        ole.CoTaskMemFree(devices)
    finally:
        if wanted:
            call(wanted, 2)
        platform.MFShutdown()
        if started:
            ole.CoUninitialize()
    return names


def _command(*args: str) -> str:
    try:
        done = subprocess.run(args, capture_output=True, timeout=5, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    except (OSError, subprocess.SubprocessError):
        return ""
    return done.stdout.decode("mbcs" if sys.platform == "win32" else "utf-8", "replace")


def phone_state(tasks: str, connections: str) -> dict:
    pids = {row[1] for row in csv.reader(tasks.splitlines()) if len(row) > 1 and row[0].lower() == "droidcam.exe"}
    if not pids:
        return {"ok": True, "state": "off", "kind": "warn", "label": "꺼짐", "detail": "이 PC에서 DroidCam Client가 켜져 있지 않습니다."}
    links = []
    for line in connections.splitlines():
        part = line.split()
        if len(part) == 5 and part[4] in pids and part[2].rsplit(":", 1)[-1] == "4747":
            links.append((part[2].rsplit(":", 1)[0], part[3]))
    live = next((host for host, state in links if state == "ESTABLISHED"), None)
    if live:
        way = "USB" if live.startswith("127.") else f"Wi-Fi {live}"
        return {"ok": True, "state": "connected", "kind": "ok", "label": "연결됨", "detail": f"{way} · 영상이 들어오는지는 「영상 확인」으로 잽니다."}
    trying = next((host for host, state in links if state.startswith("SYN")), None)
    if trying:
        return {"ok": True, "state": "connecting", "kind": "warn", "label": "연결 시도 중",
                "detail": f"폰({trying})이 응답하지 않습니다. 폰의 DroidCam 앱이 켜져 있는지, PC와 같은 Wi-Fi인지 확인하세요."}
    return {"ok": True, "state": "waiting", "kind": "warn", "label": "폰 연결 안 됨", "detail": "DroidCam Client는 켜져 있습니다. Client에서 폰을 연결하세요."}


def phone_status() -> dict:
    return phone_state(_command("tasklist", "/FI", "IMAGENAME eq droidcam.exe", "/FO", "CSV", "/NH"), _command("netstat", "-ano", "-p", "TCP"))


_phone_lock = threading.Lock()


def _measure_phone(index: int, seconds: float, out: dict) -> None:
    capture = cv2.VideoCapture(index, cv2.CAP_MSMF)
    try:
        if not capture.isOpened():
            out["reason"] = "DroidCam 영상을 열지 못했습니다. 다른 프로그램이 쓰고 있는지 확인하세요."
            return
        warm = time.monotonic() + 0.7
        while time.monotonic() < warm:
            capture.read()
        began, before, frame, reads, fresh, gap, changed_at = time.monotonic(), None, None, 0, 0, 0.0, time.monotonic()
        while time.monotonic() - began < seconds:
            ok, image = capture.read()
            if not ok:
                time.sleep(0.01)
                continue
            frame, reads, now = image, reads + 1, time.monotonic()
            small = image[::8, ::8]
            if before is None or not np.array_equal(small, before):
                fresh += before is not None
                gap, changed_at = max(gap, now - changed_at), now
            before = small.copy()
        elapsed = time.monotonic() - began
        if frame is None:
            out["reason"] = "DroidCam 영상에서 사진을 받지 못했습니다."
            return
        height, width = frame.shape[:2]
        _, data = cv2.imencode(".jpg", cv2.resize(frame, (480, max(1, round(480 * height / width)))))
        out.update({
            "ok": True, "width": width, "height": height, "fps": round(fresh / elapsed, 1),
            "longest_gap_s": round(max(gap, time.monotonic() - changed_at), 2), "live": fresh > 0,
            "image": "data:image/jpeg;base64," + base64.b64encode(data.tobytes()).decode("ascii"),
        })
    finally:
        capture.release()


def phone_test(seconds: float = 2.0) -> dict:
    if not _phone_lock.acquire(blocking=False):
        return {"ok": False, "reason": "이미 영상을 확인하고 있습니다."}
    out = {"ok": False, "reason": ""}

    def work():
        try:
            index = next((i for i, name in enumerate(camera_names()) if "droidcam" in name.lower()), None)
            if index is None:
                out["reason"] = "이 PC에 DroidCam 가상 카메라가 없습니다. DroidCam Client를 설치했는지 확인하세요."
                return
            _measure_phone(index, seconds, out)
        except (OSError, cv2.error) as error:
            out["reason"] = f"DroidCam 영상을 확인하지 못했습니다: {error}"
        finally:
            _phone_lock.release()

    worker = threading.Thread(target=work, daemon=True, name="phone-test")
    worker.start()
    worker.join(seconds + 8)
    if worker.is_alive():
        return {"ok": False, "reason": "DroidCam이 응답하지 않습니다. DroidCam Client를 다시 켜 보세요."}
    return dict(out)
