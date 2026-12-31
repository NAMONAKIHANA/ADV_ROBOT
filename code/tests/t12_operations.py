import sys
import threading
import time
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

CODE = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(CODE), str(CODE / "tools"), str(CODE / "tests")]

import app as robot_app
import operations
from t05_twin_sim_and_api import _make_temp_root, _wait_for_state

NOW = datetime(2026, 12, 30, 15, 0, 0)


def run_rows(root, rows):
    for when, name, result, reason, count, seconds in rows:
        operations.append_row(root / "logs" / "twin_log.csv", operations.RUN_FIELDS, {
            "시각": when, "모드": "real", "물체": name, "결과": result, "멈춘 이유": reason, "옮긴_수": count, "동작_s": seconds})


def test_shift_boundaries():
    cases = {5: (29, "야간조"), 6: (30, "오전조"), 13: (30, "오전조"), 14: (30, "오후조"), 22: (30, "야간조")}
    for hour, (day, name) in cases.items():
        found = operations.shift_of(datetime(2026, 12, 30, hour, 0))
        assert (found[0].day, found[1]) == (day, name)


def test_insights_counts_both_screens_and_keeps_cycles_apart(tmp_path):
    (tmp_path / "logs").mkdir()
    (tmp_path / "logs" / "demo_log.csv").write_text(
        "시각,모드,결과,멈춘 이유,물체,전체_s\n2026-12-30 09:00:00,실제 장비,완주,,원통,30\n2026-12-30 09:05:00,실제 장비,4단계 모션+DO,비상정지,,\n",
        encoding="utf-8-sig")
    run_rows(tmp_path, [("2026-12-30 14:30:00", "주사위", "완주", "", 2, 20), ("2026-12-30 14:40:00", "주사위", "중단", "사람", 0, 3)])
    out = operations.insights(tmp_path, 7, "real", NOW)
    assert (out["totals"]["produced"], out["totals"]["failed"], out["totals"]["stopped"], out["totals"]["rate"]) == (3, 1, 1, 66.7)
    assert out["totals"]["cycle"] == {"engineer": 30, "operator": 10}
    assert out["daily"][-1]["by_shift"] == [1, 2, 0] and len(out["daily"]) == 7
    assert operations.insights(tmp_path, 7, "sim", NOW)["totals"]["produced"] == 0


def test_anomalies(tmp_path):
    rows = [(f"2026-12-30 09:{i:02d}:00", "원통", "완주", "", 1, 10 + i % 2) for i in range(12)]
    rows += [("2026-12-30 09:20:00", "원통", "완주", "", 1, 30)]
    rows += [(f"2026-12-30 09:{30 + i}:00", "원통", "실패", "경로 실패", 0, "") for i in range(3)]
    run_rows(tmp_path, rows)
    operations.log_event(tmp_path, "충돌", "isCollision=True")
    out = operations.insights(tmp_path, 7, "real", datetime.now().replace(year=2026, month=12, day=30, hour=15))
    titles = [a["title"] for a in out["anomalies"]]
    assert titles.count("사이클 시간 지연") == 1 and "연속 실패 3회" in titles and out["totals"]["retries"] == 2


def test_position_error_verdict_and_calibration_change(tmp_path):
    config = tmp_path / "config"
    config.mkdir()
    matrix = '{"date": "2026-12-31", "T_base_cam": [[1,0,0,%s],[0,1,0,0],[0,0,1,0],[0,0,0,1]]}'
    (config / "T_base_cam.json").write_text(matrix % 5, encoding="utf-8")
    for i in range(3):
        operations.add_position_error(tmp_path, "real", {"name": "원통", "x_mm": 105 + i * 0.1, "y_mm": 50, "z_mm": 40}, {"x_mm": 100.0, "y_mm": 50.0, "z_mm": None})
    summary = operations.position_errors(tmp_path, "real")["summary"]
    assert summary["n"] == 3 and summary["mean_dx"] == pytest.approx(5.1) and "치우쳐" in summary["verdict"]
    (config / "T_base_cam.json").write_text(matrix % 6, encoding="utf-8")
    assert operations.position_errors(tmp_path, "real")["summary"]["n"] == 0


def test_depth_image_marks_holes(tmp_path):
    depth = np.linspace(400, 600, 64 * 64, dtype=np.float32).reshape(64, 64)
    depth[:16] = np.nan
    path = tmp_path / "scene_depth.tiff"
    path.write_bytes(cv2.imencode(".tiff", depth)[1].tobytes())
    image = cv2.imdecode(np.frombuffer(operations.depth_png(path), np.uint8), cv2.IMREAD_COLOR)
    assert image[0, 0].tolist() == [48, 114, 244] and image[20, 0].sum() < image[63, 63].sum()
    assert operations.depth_png(tmp_path / "missing.tiff") is None


@pytest.mark.parametrize(("tasks", "links", "state"), [
    ("INFO: No tasks", "", "off"),
    ('"droidcam.exe","77","Console","1","9 K"', "", "waiting"),
    ('"droidcam.exe","77","Console","1","9 K"', "TCP 10.0.0.2:5000 10.0.0.9:4747 SYN_SENT 77", "connecting"),
    ('"droidcam.exe","77","Console","1","9 K"', "TCP 10.0.0.2:5000 10.0.0.9:4747 ESTABLISHED 77", "connected"),
    ('"droidcam.exe","77","Console","1","9 K"', "TCP 10.0.0.2:5000 10.0.0.9:4747 ESTABLISHED 78", "waiting"),
])
def test_phone_state(tasks, links, state):
    assert operations.phone_state(tasks, links)["state"] == state


def test_collision_signal_is_logged_once_until_cleared(tmp_path):
    safe = {"isCollision": False, "safeguardEvent": "RESUME"}
    rio = SimpleNamespace(SAFE_OPERATION=safe, STATUS_STALE_S=1.0)
    fake = SimpleNamespace(root=tmp_path, _unsafe_seen=frozenset(), watch=SimpleNamespace(_lock=threading.Lock(), _latest={}))
    for collided in (False, True, True, False, True):
        fake.watch._latest["status/operation"] = (time.monotonic(), {**safe, "isCollision": collided})
        robot_app.App._watch_safety(fake, rio)
    rows = operations.read_rows(tmp_path / "logs" / "robot_events.csv")
    assert [r["종류"] for r in rows] == ["충돌", "충돌"]


def test_sim_run_is_logged_and_measured(tmp_path):
    root = _make_temp_root(str(tmp_path))
    app = robot_app.App(root, real=False)
    try:
        assert app.position_errors({})["measured"] is None
        app.twin_scan({})
        measured = app.position_errors({})["measured"]
        item = measured["objects"][0]
        body = {"shot": measured["id"], "object": 0, "x_mm": item["x_mm"] - 1, "y_mm": item["y_mm"]}
        assert app.add_position_error(body)["rows"][0]["dx"] == 1
        for bad in ({"shot": "old"}, {"object": 99}, {"x_mm": None}, {"x_mm": 9999}):
            with pytest.raises(robot_app.Reply):
                app.add_position_error({**body, **bad})
        target = app.sim.snapshot()["objects"][0]
        spots = ((x, y) for x in (200.0, 260.0, 330.0) for y in (-160.0, -210.0, -260.0, -420.0))
        plans = (app.twin_plan({"action": "pick_place", "object_id": target["id"], "place": {"x_mm": x, "y_mm": y}}) for x, y in spots)
        plan = next(p for p in plans if p["ok"])
        app.twin_execute({"token": plan["token"], "confirm": True, "estop_ok": True})
        _wait_for_state(app, {"done", "error", "stopped"})
        rows = operations.read_rows(root / "logs" / "twin_log.csv")
        assert [(r["모드"], r["물체"], r["결과"], r["옮긴_수"]) for r in rows] == [("sim", target["class"], "완주", "1")]
        app.twin_runner._finish("error", message="경로 계획 실패", error="충돌")
        assert operations.read_rows(root / "logs" / "twin_log.csv")[-1]["멈춘 이유"] == "충돌"
    finally:
        app.close()


def plan_any(app):
    target = app.sim.snapshot()["objects"][0]
    spots = ((x, y) for x in (200.0, 260.0, 330.0) for y in (-160.0, -210.0, -260.0, -420.0))
    plans = (app.twin_plan({"action": "pick_place", "object_id": target["id"], "place": {"x_mm": x, "y_mm": y}}) for x, y in spots)
    return next(p for p in plans if p["ok"])


def test_failed_run_keeps_path_and_links_from_manager(tmp_path, monkeypatch):
    app = robot_app.App(_make_temp_root(str(tmp_path)), real=False)
    try:
        app.twin_scan({})
        plan, calls, move = plan_any(app), [], app.sim.apply_waypoint

        def broken(*args, **kwargs):
            calls.append(1)
            if len(calls) == 3:
                raise RuntimeError("시험용 멈춤")
            return move(*args, **kwargs)

        monkeypatch.setattr(app.sim, "apply_waypoint", broken)
        app.twin_execute({"token": plan["token"], "confirm": True, "estop_ok": True})
        _wait_for_state(app, {"error"})
        item = app.incidents({})["items"][0]
        found = app.incident({"id": item["id"]})
        assert found["reason"] == "시험용 멈춤" and found["reached"] == 1 and len(found["path"]) == len(plan["safe_path"])
        assert found["objects"] and found["shot"] is None and found["images"] == []
        report = app.manager_insights({"days": 7, "mode": "sim"})
        assert report["runs"][-1]["reason"] == "시험용 멈춤" and report["reasons"][0]["incident"] == item["id"]
        with pytest.raises(robot_app.Reply):
            app.incident({"id": "../../config"})
    finally:
        app.close()


def test_incident_joins_signal_photo_and_anomaly(tmp_path, monkeypatch):
    monkeypatch.setattr(operations, "INCIDENT_KEEP", 3)
    record = {"object": "원통", "reason": "비상정지", "seconds": 10, "path": [], "reached": -1, "holding": None, "objects": [], "obstacles": [], "box": [[0, 510], [-510, 0]],
              "shot": {"time": "2026-12-30 09:00:00", "age_s": 600, "valid_target": 0.5}}
    names = []
    for minute in range(5):
        when = datetime(2026, 12, 30, 9, minute, 0)
        operations.log_run(tmp_path, True, "원통", "실패", "비상정지", 0, 10, when)
        names.append(operations.save_incident(tmp_path, when, True, "operator", record, np.zeros((20, 30, 3), np.uint8), np.full((20, 30), 500, np.float32)))
    operations.append_row(tmp_path / "logs" / "robot_events.csv", operations.EVENT_FIELDS, {"시각": "2026-12-30 09:04:02", "종류": "비상정지", "내용": "x"})
    assert [i["id"] for i in operations.incident_list(tmp_path)["items"]] == names[:1:-1]
    found = operations.incident_detail(tmp_path, names[-1])
    assert found["images"] == ["color", "depth"] and [s["kind"] for s in found["signals"]] == ["비상정지"]
    text = " ".join(h["text"] for h in found["hints"])
    assert "10분" in text and "50%" in text
    assert operations.incident_image(tmp_path, names[-1], "color")[:2] == bytes([255, 216])
    assert operations.incident_image(tmp_path, "../x", "color") is None and operations.incident_image(tmp_path, names[-1], "json") is None
    anomalies = operations.insights(tmp_path, 7, "real", NOW)["anomalies"]
    assert {a["title"]: a["incident"] for a in anomalies} == {"로봇 비상정지 신호": names[-1], "연속 실패 5회": names[-1]}


def test_engineer_failure_is_saved_with_shot(tmp_path):
    root = _make_temp_root(str(tmp_path))
    limits = SimpleNamespace(workspace_mm=((0, 510), (-510, 0), (15, 320)))
    fake = SimpleNamespace(root=root, real=True, _robot=lambda: (None, limits),
                           _shot={"at": datetime(2026, 12, 30, 9, 0, 0), "color": np.zeros((8, 8, 3), np.uint8), "depth": None, "valid_target": 0.99})
    row = {"n": 1, "name": "집을 곳 위", "x_mm": 300.0, "y_mm": -300.0, "z_mm": 200.0, "gripper": ""}
    robot_app.App.save_incident(fake, "engineer", datetime(2026, 12, 30, 9, 0, 30), lambda: {
        "object": "원통", "reason": "멈춤", "seconds": 5, "path": [row], "reached": -1, "holding": None,
        "objects": [{"name": "원통", "x_mm": 300.0, "y_mm": -300.0}], "obstacles": []})
    found = operations.incident_detail(root, operations.incident_list(root)["items"][0]["id"])
    assert found["shot"]["age_s"] == 30 and found["path"][0]["name"] == "집을 곳 위" and found["images"] == ["color"]


def test_incident_list_tells_last_success_per_mode(tmp_path):
    assert operations.incident_list(tmp_path)["last_ok"] == {}
    run_rows(tmp_path, [
        ("2026-12-30 09:00:00", "원통", "완주", "", 1, 10),
        ("2026-12-30 10:00:00", "원통", "완주", "", 1, 10),
        ("2026-12-30 11:00:00", "원통", "실패", "멈춤", 0, 3),
        ("2026-12-30 12:00:00", "원통", "중단", "사람이 멈춤", 0, 3),
    ])
    operations.log_run(tmp_path, False, "원통", "완주", "", 1, 5.0, NOW)
    assert operations.incident_list(tmp_path)["last_ok"] == {"real": "2026-12-30 10:00:00", "sim": "2026-12-30 15:00:00"}
