"""D9 디지털 트윈 — 깊이 포인트클라우드 기반 독립 물체/장애물 추출 및 수동 장애물·매크로 저장소.

- `find_cylinder.py`나 `pick_engine.py`를 수정하지 않고 작업자 트윈용 장면을 분할한다.
- 작업 범위 XY + 80 mm 여유 영역에서 높이 > 10 mm, 면적 >= 150 mm² 클러스터를 추출한다.
- `eye_to_hand` 구성에서는 현재 로봇 관절값 기준 HCR-3A 링크 반경 45 mm 이내의 점을 자가 제거한다.
- `ManualObstacleStore`, `MacroStore`는 손상되거나 없는 JSON 파일에서도 예외 없이 빈 목록으로 복구한다.
"""

from __future__ import annotations

import csv
import importlib.util
import inspect
import json
import math
import re
import sys
from pathlib import Path
from types import ModuleType
from uuid import uuid4

import cv2
import numpy as np

CODE_ROOT = Path(__file__).resolve().parent.parent

SCAN_OUTER_MARGIN_MM = 80.0
MIN_HEIGHT_MM = 10.0
GRID_CELL_MM = 5.0
MIN_AREA_MM2 = 150.0
ARM_EXCLUDE_RADIUS_MM = 45.0
HEIGHT_RANGE_MM = (10.0, 350.0)
MIN_WIDTH_MM = 5.0

DEFAULT_CLASSES: dict[str, dict[str, tuple[float, float]]] = {
    "원통": {"height_mm": (35.0, 45.0), "width_mm": (34.0, 45.0)},
    "주사위": {"height_mm": (39.0, 49.0), "width_mm": (42.0, 60.0)},
}

_MODULE_CACHE: dict[Path, ModuleType] = {}


def _resolve_code_file(root: Path, rel: str) -> Path | None:
    candidate = root / rel
    if candidate.exists():
        return candidate
    fallback = CODE_ROOT / rel
    return fallback if fallback.exists() else None


def _load_module(path: Path, prefix: str, extra_sys_paths: tuple[Path, ...] = ()) -> ModuleType:
    key = path.resolve()
    if key in _MODULE_CACHE:
        return _MODULE_CACHE[key]
    for p in extra_sys_paths:
        p_str = str(p.resolve())
        if p_str not in sys.path:
            sys.path.insert(0, p_str)
    name = f"_d9_tobs_{prefix}_{abs(hash(key))}"
    spec = importlib.util.spec_from_file_location(name, key)
    if spec is None or spec.loader is None:
        raise ImportError(f"모듈을 불러올 수 없습니다: {key}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    _MODULE_CACHE[key] = module
    return module


def _load_robot_view(root: Path | None = None) -> ModuleType | None:
    base = CODE_ROOT if root is None else root
    path = _resolve_code_file(base, "robot/robot_view.py")
    if path is None:
        return None
    return _load_module(path, "robot_view")


def _load_dice_pick(root: Path | None = None) -> ModuleType:
    base = CODE_ROOT if root is None else root
    path = _resolve_code_file(base, "camera/dice_pick.py")
    if path is None:
        raise FileNotFoundError("dice_pick.py를 찾지 못했습니다.")
    d6_dir = _resolve_code_file(base, "robot/robot_io.py")
    extra = (d6_dir.parent,) if d6_dir is not None else ()
    return _load_module(path, "dice_pick", extra)


def _load_classes(root: Path | None = None) -> dict:
    base = CODE_ROOT if root is None else root
    path = _resolve_code_file(base, "camera/find_cylinder.py")
    if path is None:
        return DEFAULT_CLASSES
    try:
        dice_pick_dir = _resolve_code_file(base, "camera/dice_pick.py")
        d6_dir = _resolve_code_file(base, "robot/robot_io.py")
        extra = tuple(p.parent for p in (dice_pick_dir, d6_dir) if p is not None)
        mod = _load_module(path, "find_cylinder", extra)
        classes = getattr(mod, "CLASSES", None)
        return classes if isinstance(classes, dict) and classes else DEFAULT_CLASSES
    except Exception:
        return DEFAULT_CLASSES


def _finite_float(value, default: float, field: str) -> float:
    if value is None:
        return float(default)
    if isinstance(value, bool):
        raise ValueError(f"{field}는 숫자여야 합니다.")
    try:
        num = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{field}는 숫자여야 합니다: {value!r}") from exc
    if not math.isfinite(num):
        raise ValueError(f"{field}는 유한한 숫자여야 합니다: {value!r}")
    return num


def _fold_half_turn(deg: float) -> float:
    """각도를 (-90, 90] 범위로 접는다."""
    folded = (deg + 180.0) % 360.0 - 180.0
    if folded <= -90.0:
        folded += 180.0
    elif folded > 90.0:
        folded -= 180.0
    return folded + 0.0


def normalize_obstacle(raw: dict, default_source: str = "manual") -> dict:
    """장애물 딕셔너리를 표준 스키마로 정규화한다."""
    if not isinstance(raw, dict):
        raise ValueError("장애물 항목은 dict여야 합니다.")
    fallback_src = default_source if default_source in ("auto", "manual") else "manual"
    raw_src = raw.get("source")
    source = raw_src if raw_src in ("auto", "manual") else fallback_src
    raw_kind = raw.get("kind")
    kind = raw_kind if raw_kind in ("box", "cylinder") else "box"

    obs_id = str(raw.get("id") or "").strip() or f"obs_{source}_{uuid4().hex[:8]}"
    default_label = "자동 장애물" if source == "auto" else "수동 장애물"
    label = str(raw.get("label") or "").strip() or default_label

    x_mm = round(_finite_float(raw.get("x_mm"), 0.0, "x_mm"), 2) + 0.0
    y_mm = round(_finite_float(raw.get("y_mm"), 0.0, "y_mm"), 2) + 0.0
    z_base_mm = round(_finite_float(raw.get("z_base_mm"), 0.0, "z_base_mm"), 2) + 0.0
    width_x_mm = round(max(MIN_WIDTH_MM, _finite_float(raw.get("width_x_mm"), 80.0, "width_x_mm")), 2) + 0.0
    width_y_val = _finite_float(raw.get("width_y_mm"), width_x_mm, "width_y_mm")
    width_y_mm = width_x_mm if kind == "cylinder" else (round(max(MIN_WIDTH_MM, width_y_val), 2) + 0.0)
    raw_h = _finite_float(raw.get("height_mm"), 60.0, "height_mm")
    height_mm = round(max(HEIGHT_RANGE_MM[0], min(HEIGHT_RANGE_MM[1], raw_h)), 2) + 0.0
    yaw_deg = round(_finite_float(raw.get("yaw_deg"), 0.0, "yaw_deg"), 2) + 0.0
    enabled = bool(raw.get("enabled", True))
    model = raw.get("model")
    extra = {"model": model} if kind == "box" and isinstance(model, str) and re.fullmatch(r"[0-9a-f]{16}", model) else {}

    return {
        **extra,
        "id": obs_id,
        "source": source,
        "kind": kind,
        "label": label,
        "x_mm": x_mm,
        "y_mm": y_mm,
        "z_base_mm": z_base_mm,
        "width_x_mm": width_x_mm,
        "width_y_mm": width_y_mm,
        "height_mm": height_mm,
        "yaw_deg": yaw_deg,
        "enabled": enabled,
    }


def _link_frames_dh(dh: np.ndarray, joints_deg: list[float] | tuple[float, ...]) -> np.ndarray:
    rv = _load_robot_view()
    if rv is not None:
        return rv.link_frames(dh, joints_deg)
    frames = [np.eye(4)]
    for (a, alpha, d), q in zip(dh, np.radians(joints_deg)):
        cq, sq, ca, sa = math.cos(q), math.sin(q), math.cos(alpha), math.sin(alpha)
        step = np.array([
            [cq, -sq * ca, sq * sa, a * cq],
            [sq, cq * ca, -cq * sa, a * sq],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0],
        ])
        frames.append(frames[-1] @ step)
    return np.array(frames)


def filter_arm_points(
    points_xyz: np.ndarray,
    dh: np.ndarray,
    joints_deg: list[float] | tuple[float, ...],
    radius_mm: float = ARM_EXCLUDE_RADIUS_MM,
) -> np.ndarray:
    """HCR-3A 링크 1~6(관절 0->1 .. 5->6) 반경 `radius_mm` 이내 점을 제외한 boolean keep 마스크를 반환한다."""
    arr = np.asarray(points_xyz, dtype=float)
    out_shape = arr.shape[:-1]
    if arr.size == 0:
        return np.ones(out_shape, dtype=bool)

    pts = arr.reshape(-1, 3)
    finite = np.isfinite(pts).all(axis=1)
    keep = finite.copy()
    safe_pts = np.where(finite[:, None], pts, 0.0)
    r_sq = float(radius_mm) ** 2

    origins = _link_frames_dh(dh, joints_deg)[:7, :3, 3]
    for idx in range(6):
        a = origins[idx]
        b = origins[idx + 1]
        ab = b - a
        ab_sq = float(np.dot(ab, ab))
        if ab_sq <= 1e-12:
            d_sq = np.sum((safe_pts - a) ** 2, axis=1)
        else:
            t = np.clip(((safe_pts - a) @ ab) / ab_sq, 0.0, 1.0)
            proj = a + t[:, None] * ab
            d_sq = np.sum((safe_pts - proj) ** 2, axis=1)
        keep &= d_sq > r_sq

    return keep.reshape(out_shape)


def _build_pickable_object(
    *,
    index: int,
    cls_name: str,
    x_mm: float,
    y_mm: float,
    z_top_mm: float,
    height_mm: float,
    long_mm: float,
    short_mm: float,
    yaw_deg: float,
    score: float = 1.0,
) -> dict:
    long_r = round(float(long_mm), 1) + 0.0
    short_r = round(float(short_mm), 1) + 0.0
    return {
        "id": f"obj_{index}",
        "no": int(index),
        "class": cls_name,
        "score": float(score),
        "x_mm": round(float(x_mm), 1) + 0.0,
        "y_mm": round(float(y_mm), 1) + 0.0,
        "z_top_mm": round(float(z_top_mm), 1) + 0.0,
        "height_mm": round(float(height_mm), 1) + 0.0,
        "long_mm": long_r,
        "short_mm": short_r,
        "size_mm": round(math.sqrt(max(0.0, float(long_mm) * float(short_mm))), 1) + 0.0,
        "yaw_deg": round(float(yaw_deg), 1) + 0.0,
        "round": bool(cls_name == "원통" or (float(long_mm) / max(float(short_mm), 1e-6) < 1.2)),
        "target": False,
    }


def _estimate_pixel_pitch_mm(pts_hw3: np.ndarray, valid: np.ndarray) -> float:
    """인접 유효 픽셀 간 XY 간격(mm)의 중앙값을 추정한다(이산 격자 반픽셀 보정용)."""
    if pts_hw3.ndim != 3 or pts_hw3.shape[0] < 2 or pts_hw3.shape[1] < 2:
        return 0.0
    steps = []
    v_x = valid[:, :-1] & valid[:, 1:]
    if np.any(v_x):
        dx = np.linalg.norm(pts_hw3[:, 1:, :2][v_x] - pts_hw3[:, :-1, :2][v_x], axis=-1)
        dx = dx[np.isfinite(dx) & (dx > 0.05) & (dx < 50.0)]
        if dx.size:
            steps.append(float(np.median(dx)))
    v_y = valid[:-1, :] & valid[1:, :]
    if np.any(v_y):
        dy = np.linalg.norm(pts_hw3[1:, :, :2][v_y] - pts_hw3[:-1, :, :2][v_y], axis=-1)
        dy = dy[np.isfinite(dy) & (dy > 0.05) & (dy < 50.0)]
        if dy.size:
            steps.append(float(np.median(dy)))
    return float(np.mean(steps)) if steps else 0.0


def segment_point_cloud(
    points_hw3: np.ndarray,
    valid_hw: np.ndarray,
    plane_coef: np.ndarray,
    workspace_mm: tuple,
    *,
    dh: np.ndarray | None = None,
    joints_deg: list[float] | tuple[float, ...] | None = None,
    exclude_arm: bool = False,
    classes: dict | None = None,
) -> tuple[list[dict], list[dict], float]:
    """베이스 좌표 포인트클라우드에서 이동 가능 물체와 자동 장애물을 분리 추출한다."""
    pts_hw3 = np.asarray(points_hw3, dtype=float)
    valid = np.asarray(valid_hw, dtype=bool)
    a, b, c = (float(plane_coef[0]), float(plane_coef[1]), float(plane_coef[2]))

    x_lo, x_hi = float(workspace_mm[0][0]), float(workspace_mm[0][1])
    y_lo, y_hi = float(workspace_mm[1][0]), float(workspace_mm[1][1])
    table_z_mm = round(a * 0.5 * (x_lo + x_hi) + b * 0.5 * (y_lo + y_hi) + c, 1) + 0.0

    table_hw = pts_hw3[..., 0] * a + pts_hw3[..., 1] * b + c
    height_hw = pts_hw3[..., 2] - table_hw

    mask_hw = valid & np.isfinite(pts_hw3).all(axis=-1)
    if exclude_arm and dh is not None and joints_deg is not None:
        mask_hw &= filter_arm_points(pts_hw3, dh, joints_deg, radius_mm=ARM_EXCLUDE_RADIUS_MM)

    scan_x_lo, scan_x_hi = x_lo - SCAN_OUTER_MARGIN_MM, x_hi + SCAN_OUTER_MARGIN_MM
    scan_y_lo, scan_y_hi = y_lo - SCAN_OUTER_MARGIN_MM, y_hi + SCAN_OUTER_MARGIN_MM
    mask_hw &= (
        (pts_hw3[..., 0] >= scan_x_lo)
        & (pts_hw3[..., 0] <= scan_x_hi)
        & (pts_hw3[..., 1] >= scan_y_lo)
        & (pts_hw3[..., 1] <= scan_y_hi)
        & (height_hw > MIN_HEIGHT_MM)
    )

    if not np.any(mask_hw):
        return [], [], table_z_mm

    pitch_pad_mm = _estimate_pixel_pitch_mm(pts_hw3, valid & np.isfinite(pts_hw3).all(axis=-1))
    pts = pts_hw3[mask_hw]
    pts_h = height_hw[mask_hw]

    nx = int(math.ceil((scan_x_hi - scan_x_lo) / GRID_CELL_MM)) + 1
    ny = int(math.ceil((scan_y_hi - scan_y_lo) / GRID_CELL_MM)) + 1
    gx = np.clip(np.floor((pts[:, 0] - scan_x_lo) / GRID_CELL_MM).astype(np.int32), 0, nx - 1)
    gy = np.clip(np.floor((pts[:, 1] - scan_y_lo) / GRID_CELL_MM).astype(np.int32), 0, ny - 1)

    grid = np.zeros((ny, nx), dtype=np.uint8)
    grid[gy, gx] = 1
    closed = cv2.morphologyEx(grid, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    opened = cv2.morphologyEx(closed, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
    # 열림 연산으로 고립 잡음만 제거하고, 살아남은 물체의 외곽 셀은 보존한다.
    grid = cv2.dilate(opened, np.ones((3, 3), np.uint8)) & closed

    count, labels, stats, _ = cv2.connectedComponentsWithStats(grid)
    pt_labels = labels[gy, gx]
    cell_area_mm2 = GRID_CELL_MM * GRID_CELL_MM
    active_classes = DEFAULT_CLASSES if classes is None else classes

    raw_objects: list[dict] = []
    raw_obstacles: list[dict] = []

    for n in range(1, count):
        area_mm2 = float(stats[n, cv2.CC_STAT_AREA]) * cell_area_mm2
        if area_mm2 < MIN_AREA_MM2:
            continue
        sel = pt_labels == n
        comp_pts = pts[sel]
        comp_h = pts_h[sel]
        if len(comp_pts) == 0:
            continue
        height_mm = float(np.percentile(comp_h, 98))
        if height_mm <= MIN_HEIGHT_MM:
            continue

        if len(comp_pts) >= 3:
            xy_pts = comp_pts[:, :2].astype(np.float32)
        else:
            cy_idx, cx_idx = np.nonzero(labels == n)
            xy_pts = np.column_stack([
                scan_x_lo + (cx_idx + 0.5) * GRID_CELL_MM,
                scan_y_lo + (cy_idx + 0.5) * GRID_CELL_MM,
            ]).astype(np.float32)
        if len(xy_pts) < 3:
            continue

        box_xy = cv2.boxPoints(cv2.minAreaRect(xy_pts))
        sides = sorted((box_xy[1] - box_xy[0], box_xy[2] - box_xy[1]), key=lambda s: -float(np.hypot(*s)))
        long_mm = max(MIN_WIDTH_MM, float(np.hypot(*sides[0])) + pitch_pad_mm)
        short_mm = max(MIN_WIDTH_MM, float(np.hypot(*sides[1])) + pitch_pad_mm)
        yaw_deg = _fold_half_turn(math.degrees(math.atan2(sides[0][1], sides[0][0])))
        center_x = float(box_xy[:, 0].mean())
        center_y = float(box_xy[:, 1].mean())
        z_base = float(a * center_x + b * center_y + c)

        in_workspace = (x_lo <= center_x <= x_hi) and (y_lo <= center_y <= y_hi)
        matched_class = None
        if in_workspace:
            for cls_name, bounds in active_classes.items():
                h_min, h_max = bounds["height_mm"]
                w_min, w_max = bounds["width_mm"]
                if h_min <= height_mm <= h_max and w_min <= short_mm and long_mm <= w_max:
                    matched_class = cls_name
                    break

        if matched_class is not None:
            raw_objects.append({
                "cls_name": matched_class,
                "x_mm": center_x,
                "y_mm": center_y,
                "z_top_mm": z_base + height_mm,
                "height_mm": height_mm,
                "long_mm": long_mm,
                "short_mm": short_mm,
                "yaw_deg": yaw_deg,
            })
        else:
            raw_obstacles.append({
                "source": "auto",
                "kind": "box",
                "x_mm": center_x,
                "y_mm": center_y,
                "z_base_mm": z_base,
                "width_x_mm": long_mm,
                "width_y_mm": short_mm,
                "height_mm": height_mm,
                "yaw_deg": yaw_deg,
                "enabled": True,
            })

    raw_objects.sort(key=lambda item: (round(item["x_mm"], 1), round(item["y_mm"], 1)))
    objects = [
        _build_pickable_object(index=idx, **item)
        for idx, item in enumerate(raw_objects, 1)
    ]

    raw_obstacles.sort(key=lambda item: (round(item["x_mm"], 1), round(item["y_mm"], 1)))
    auto_obstacles = [
        normalize_obstacle(
            {**item, "id": f"obs_auto_{idx}", "label": f"자동 장애물 {idx}"},
            default_source="auto",
        )
        for idx, item in enumerate(raw_obstacles, 1)
    ]
    return objects, auto_obstacles, table_z_mm


def _capture_from_session(camera_session, timings: dict | None = None):
    capture_fn = camera_session.capture
    sig = inspect.signature(capture_fn)
    if type(camera_session).__name__ == "CameraSession" or "timings" in sig.parameters:
        return capture_fn(timings if timings is not None else {})
    return capture_fn()


def _load_fallback_csv(csv_path: Path, k: dict, t_base_cam: np.ndarray, table_z_mm: float) -> list[dict]:
    if not csv_path.exists():
        return []

    def to_base(u: float, v: float, z: float) -> np.ndarray:
        return t_base_cam[:3, :3] @ np.array([(u - k["cx"]) * z / k["fx"], (v - k["cy"]) * z / k["fy"], z]) + t_base_cam[:3, 3]

    out = []
    with csv_path.open(encoding="utf-8") as f:
        for idx, row in enumerate(csv.DictReader(f), 1):
            u, v, z_top, angle, area = (float(row[col]) for col in ("u", "v", "z_top_mm", "angle_deg", "area_px"))
            if not math.isfinite(z_top) or z_top <= 0:
                continue
            center = to_base(u, v, z_top)
            rad = math.radians(angle)
            direction = to_base(u + 10.0 * math.cos(rad), v + 10.0 * math.sin(rad), z_top) - center
            side_mm = math.sqrt(max(area, 0.0)) * z_top / k["fx"]
            height_mm = max(MIN_HEIGHT_MM, float(center[2]) - table_z_mm)
            out.append(
                _build_pickable_object(
                    index=idx,
                    cls_name=str(row.get("class") or "물체"),
                    x_mm=float(center[0]),
                    y_mm=float(center[1]),
                    z_top_mm=float(center[2]),
                    height_mm=height_mm,
                    long_mm=max(MIN_WIDTH_MM, side_mm),
                    short_mm=max(MIN_WIDTH_MM, side_mm),
                    yaw_deg=_fold_half_turn(math.degrees(math.atan2(direction[1], direction[0]))),
                    score=float(row.get("score") or 1.0),
                )
            )
    return out


def scan_real_scene(
    root: Path,
    camera_session,
    limits,
    *,
    joints_deg: list[float] | tuple[float, ...] | None = None,
    camera_setup: str = "eye_in_hand",
    fallback_objects_csv: Path | None = None,
    timings: dict | None = None,
) -> dict:
    """실장비 카메라 프레임으로부터 물체·자동 장애물·작업대 Z를 독립 계산한다."""
    extrinsic_path = Path(root) / "config" / "T_base_cam.json"
    if not extrinsic_path.exists():
        raise FileNotFoundError(f"T_base_cam.json이 없습니다: {extrinsic_path}")
    t_data = json.loads(extrinsic_path.read_text(encoding="utf-8"))
    t_base_cam = np.array(t_data.get("T_base_cam"), dtype=float)
    if t_base_cam.shape != (4, 4) or not np.isfinite(t_base_cam).all():
        raise ValueError("T_base_cam.json의 4×4 행렬이 올바르지 않습니다.")

    color, depth, raw_intrinsics = _capture_from_session(camera_session, timings)
    if isinstance(raw_intrinsics, dict):
        intrinsics = {k: float(raw_intrinsics[k]) for k in ("fx", "fy", "cx", "cy")}
    else:
        fx, fy, cx, cy = raw_intrinsics
        intrinsics = {"fx": float(fx), "fy": float(fy), "cx": float(cx), "cy": float(cy)}

    dice_pick = _load_dice_pick(Path(root))
    points, valid = dice_pick.base_points(
        depth,
        (intrinsics["fx"], intrinsics["fy"], intrinsics["cx"], intrinsics["cy"]),
        t_base_cam,
    )
    plane_coef = dice_pick.fit_table(points, valid)

    exclude_arm = (camera_setup == "eye_to_hand") and (joints_deg is not None)
    dh = None
    if exclude_arm:
        rv = _load_robot_view(Path(root))
        if rv is not None:
            dh = rv.load_dh()

    classes = _load_classes(Path(root))
    objects, auto_obstacles, table_z_mm = segment_point_cloud(
        points,
        valid,
        plane_coef,
        limits.workspace_mm,
        dh=dh,
        joints_deg=joints_deg,
        exclude_arm=exclude_arm,
        classes=classes,
    )

    if not objects and fallback_objects_csv is not None and Path(fallback_objects_csv).exists():
        objects = _load_fallback_csv(Path(fallback_objects_csv), intrinsics, t_base_cam, table_z_mm)
        if objects:
            auto_obstacles = [
                obs for obs in auto_obstacles
                if not any(
                    math.hypot(obs["x_mm"] - obj["x_mm"], obs["y_mm"] - obj["y_mm"]) <= max(obj["long_mm"], 40.0) * 0.6
                    for obj in objects
                )
            ]

    return {
        "objects": objects,
        "auto_obstacles": auto_obstacles,
        "table_z_mm": table_z_mm,
        "color": color,
        "depth": depth,
        "intrinsics": intrinsics,
    }


def _write_json_atomic(path: Path, data) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.{uuid4().hex[:6]}.tmp")
    try:
        tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
        tmp.replace(path)
    except Exception:
        tmp.unlink(missing_ok=True)
        raise


def _read_json_list(path: Path) -> list:
    if not path.exists():
        return []
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, json.JSONDecodeError):
        return []
    return data if isinstance(data, list) else []


class ManualObstacleStore:
    """수동 장애물 JSON 저장소. 파일이 없거나 손상되면 빈 목록으로 복구한다."""

    def __init__(self, path: Path) -> None:
        self.path = Path(path)

    def load(self) -> list[dict]:
        items: list[dict] = []
        for raw in _read_json_list(self.path):
            if not isinstance(raw, dict):
                continue
            try:
                items.append(normalize_obstacle(raw, default_source="manual"))
            except ValueError:
                continue
        return items

    def upsert(self, obs: dict) -> list[dict]:
        normalized = normalize_obstacle({**obs, "source": "manual"}, default_source="manual")
        items = self.load()
        for idx, existing in enumerate(items):
            if existing["id"] == normalized["id"]:
                items[idx] = normalized
                break
        else:
            items.append(normalized)
        _write_json_atomic(self.path, items)
        return items

    def delete(self, obs_id: str) -> list[dict]:
        items = [item for item in self.load() if item["id"] != obs_id]
        _write_json_atomic(self.path, items)
        return items

    def toggle(self, obs_id: str, enabled: bool) -> list[dict]:
        items = self.load()
        for item in items:
            if item["id"] == obs_id:
                item["enabled"] = bool(enabled)
        _write_json_atomic(self.path, items)
        return items

    def clear(self) -> list[dict]:
        _write_json_atomic(self.path, [])
        return []


class MacroStore:
    """작업자 매크로 JSON 저장소. 파일이 없거나 손상되면 빈 목록으로 복구한다."""

    def __init__(self, path: Path) -> None:
        self.path = Path(path)

    def load(self) -> list[dict]:
        return [dict(item) for item in _read_json_list(self.path) if isinstance(item, dict)]

    def save(self, macro: dict) -> list[dict]:
        if not isinstance(macro, dict):
            raise ValueError("매크로는 dict여야 합니다.")
        item = dict(macro)
        macro_id = str(item.get("id") or "").strip() or f"macro_{uuid4().hex[:8]}"
        item["id"] = macro_id
        if not str(item.get("name") or "").strip():
            item["name"] = macro_id

        items = self.load()
        for idx, existing in enumerate(items):
            if existing.get("id") == macro_id:
                items[idx] = item
                break
        else:
            items.append(item)
        _write_json_atomic(self.path, items)
        return items

    def delete(self, macro_id: str) -> list[dict]:
        items = [item for item in self.load() if item.get("id") != macro_id]
        _write_json_atomic(self.path, items)
        return items


def normalize_saved_place(raw: dict) -> dict:
    if not isinstance(raw, dict):
        raise ValueError("놓는 위치 형식이 올바르지 않습니다.")
    name = " ".join(str(raw.get("name") or "").split())[:30]
    if not name:
        raise ValueError("놓는 위치의 이름을 입력하세요.")
    try:
        x, y, z = (float(raw[k]) for k in ("x_mm", "y_mm", "z_surface_mm"))
    except (KeyError, TypeError, ValueError):
        raise ValueError("놓는 위치의 좌표가 올바르지 않습니다.") from None
    if not all(math.isfinite(v) for v in (x, y, z)):
        raise ValueError("놓는 위치의 좌표가 올바르지 않습니다.")
    return {
        "id": str(raw.get("id") or "").strip() or f"place_{uuid4().hex[:8]}",
        "name": name,
        "x_mm": round(x, 1),
        "y_mm": round(y, 1),
        "z_surface_mm": round(z, 1),
        "on_obstacle": bool(raw.get("on_obstacle")),
    }


class SavedPlaceStore:
    def __init__(self, path: Path) -> None:
        self.path = Path(path)

    def load(self) -> list[dict]:
        items: list[dict] = []
        for raw in _read_json_list(self.path):
            try:
                items.append(normalize_saved_place(raw))
            except ValueError:
                continue
        return items

    def save(self, place: dict) -> list[dict]:
        item = normalize_saved_place({**place, "id": ""})
        items = self.load()
        for idx, existing in enumerate(items):
            if existing["name"] == item["name"]:
                items[idx] = {**item, "id": existing["id"]}
                break
        else:
            items.append(item)
        _write_json_atomic(self.path, items)
        return items

    def delete(self, place_id: str) -> list[dict]:
        items = [item for item in self.load() if item["id"] != place_id]
        _write_json_atomic(self.path, items)
        return items
