"""D9 디지털 트윈 — 전신 충돌 검사, 표면 인식 배치 및 작업 범위 내 우회 경로 플래너.

- robot_view, robot_io, grasp_check, gripper_io, pick_engine을 읽기 전용으로 재사용한다.
- 모든 목표점·경유점·A* 우회 경유점은 robot.json workspace_mm XY·Z 내부(xy_free=False)로 제한된다.
- 직선 이동(move_linear) 구간만 생성하며, 연속 IK 관절 변화는 JUMP_DEG(10°) 이하를 보장한다.
- PlanVault는 스레드 안전 일회용 토큰 저장소로, 장애물 변경·재스캔 시 invalidate_all()로 폐기한다.
"""

from __future__ import annotations

import heapq
import importlib.util
import math
import secrets
import sys
import threading
from collections import deque
from pathlib import Path
from types import ModuleType

import numpy as np

CODE_ROOT = Path(__file__).resolve().parent.parent

SAFETY_MARGIN_MM = 15.0
CLEARANCE_MM = 55.0
SAMPLE_STEP_MM = 15.0
GRID_STEP_MM = 15.0
ARM_LINK_RADII_MM = (55.0, 55.0, 55.0, 45.0, 45.0, 45.0)

LANDING_Z_TOL_MM = 2.0
INFLATE_RETRY_MM = 30.0
MAX_INFLATE_RETRIES = 2
OVER_CLEAR_EXTRA_MM = 25.0
AUTO_REMAINING_RADIUS_MM = 50.0
JAW_CLEARANCE_MARGIN_MM = 2.0
WRIST_LEAN_DEG = (15.0, 30.0, 45.0)
WRIST_LEAN_HEADINGS_DEG = (0.0, 90.0, -90.0, 180.0)
WRIST_LEAN_COST_MM_PER_DEG = 1.0
BASE_ROUTE_RADIUS_MM = 290.0
WRIST_CAMERA_ENVELOPE_MM = (-185.0, -65.0, 150.0)
WRIST_CAMERA_CHECK_TILT_DEG = 5.0
EPS = 1e-9

_MOD_CACHE: dict[Path, ModuleType] = {}
_IK_REACH_CACHE: dict[tuple, dict] = {}
_IK_REACH_CACHE_LOCK = threading.Lock()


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
    name = f"_d9_tpl_{tag}_{abs(hash(key))}"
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
    gc = _load_mod(_resolve_file(root, "robot/gripper_tools.py"), "grasp_check")
    gio = _load_mod(_resolve_file(root, "robot/gripper_tools.py"), "gripper_io")
    pe = _load_mod(_resolve_file(root, "robot/pick_engine.py"), "pick_engine", (rio_path.parent,))
    return rv, rio, gc, gio, pe


def _obs_params(obs: dict) -> tuple[float, float, float, float, float, float, float, float, str]:
    cx = float(obs["x_mm"])
    cy = float(obs["y_mm"])
    z_base = float(obs["z_base_mm"])
    height = float(obs["height_mm"])
    z_top = z_base + height
    kind = str(obs.get("kind") or "box")
    wx = float(obs["width_x_mm"])
    wy = wx if kind == "cylinder" else float(obs.get("width_y_mm", wx))
    hx = 0.5 * max(0.0, wx)
    hy = 0.5 * max(0.0, wy)
    hz = 0.5 * max(0.0, height)
    yaw_deg = float(obs.get("yaw_deg", 0.0))
    return cx, cy, z_base, z_top, hx, hy, hz, yaw_deg, kind


def _to_local_xy(dx: np.ndarray, dy: np.ndarray, yaw_deg: float) -> tuple[np.ndarray, np.ndarray]:
    if yaw_deg == 0.0:
        return dx, dy
    rad = math.radians(yaw_deg)
    c, s = math.cos(rad), math.sin(rad)
    return dx * c + dy * s, -dx * s + dy * c


def _to_local_pts(pts: np.ndarray, obs: dict) -> tuple[np.ndarray, float, float, float, str]:
    cx, cy, z_base, _z_top, hx, hy, hz, yaw_deg, kind = _obs_params(obs)
    zc = z_base + hz
    dx = pts[..., 0] - cx
    dy = pts[..., 1] - cy
    dz = pts[..., 2] - zc
    lx, ly = _to_local_xy(dx, dy, yaw_deg)
    local = np.stack([lx, ly, dz], axis=-1)
    return local, hx, hy, hz, kind


def _local_point_dist_sq(p: np.ndarray, hx: float, hy: float, hz: float, kind: str) -> float:
    dz = max(abs(float(p[2])) - hz, 0.0)
    if kind == "cylinder":
        dr = max(math.hypot(float(p[0]), float(p[1])) - hx, 0.0)
        return dr * dr + dz * dz
    dx = max(abs(float(p[0])) - hx, 0.0)
    dy = max(abs(float(p[1])) - hy, 0.0)
    return dx * dx + dy * dy + dz * dz


def _obs_xy_distances(xy_pts: np.ndarray, obs: dict) -> np.ndarray:
    cx, cy, _zb, _zt, hx, hy, _hz, yaw_deg, kind = _obs_params(obs)
    lx, ly = _to_local_xy(xy_pts[..., 0] - cx, xy_pts[..., 1] - cy, yaw_deg)
    if kind == "cylinder":
        return np.maximum(np.hypot(lx, ly) - hx, 0.0)
    dx = np.maximum(np.abs(lx) - hx, 0.0)
    dy = np.maximum(np.abs(ly) - hy, 0.0)
    return np.hypot(dx, dy)


def point_obstacle_distance(pts_n3: np.ndarray, obs: dict) -> np.ndarray:
    """장애물 로컬 좌표계(-yaw_deg) 기준 점(N×3)과 장애물 표면 간 유클리드 거리(내부는 0.0)."""
    arr = np.asarray(pts_n3, dtype=float)
    if arr.size == 0:
        return np.zeros(arr.shape[:-1], dtype=float)
    single = arr.ndim == 1
    pts = arr.reshape(1, 3) if single else arr
    local, hx, hy, hz, kind = _to_local_pts(pts, obs)
    dz = np.maximum(np.abs(local[..., 2]) - hz, 0.0)
    if kind == "cylinder":
        dr = np.maximum(np.hypot(local[..., 0], local[..., 1]) - hx, 0.0)
        dist = np.hypot(dr, dz)
    else:
        dx = np.maximum(np.abs(local[..., 0]) - hx, 0.0)
        dy = np.maximum(np.abs(local[..., 1]) - hy, 0.0)
        dist = np.sqrt(dx * dx + dy * dy + dz * dz)
    return dist[0:1] if single else dist


def _segment_aabb_intersects(a: np.ndarray, d: np.ndarray, half: tuple[float, float, float]) -> bool:
    tmin, tmax = 0.0, 1.0
    for i in range(3):
        h = half[i]
        if abs(d[i]) <= 1e-12:
            if a[i] < -h or a[i] > h:
                return False
        else:
            inv = 1.0 / d[i]
            t1 = (-h - a[i]) * inv
            t2 = (h - a[i]) * inv
            if t1 > t2:
                t1, t2 = t2, t1
            tmin = max(tmin, t1)
            tmax = min(tmax, t2)
            if tmin > tmax:
                return False
    return True


def _segment_box_dist_sq(a: np.ndarray, d: np.ndarray, half: tuple[float, float, float]) -> float:
    if _segment_aabb_intersects(a, d, half):
        return 0.0
    ts = [0.0, 1.0]
    for i in range(3):
        if abs(d[i]) > 1e-12:
            for bound in (-half[i], half[i]):
                t = (bound - a[i]) / d[i]
                if 0.0 < t < 1.0:
                    ts.append(float(t))
    ts.sort()
    best = float("inf")
    for t in ts:
        val = _local_point_dist_sq(a + t * d, half[0], half[1], half[2], "box")
        if val < best:
            best = val
    for t0, t1 in zip(ts, ts[1:]):
        if t1 - t0 <= 1e-12:
            continue
        tm = 0.5 * (t0 + t1)
        pm = a + tm * d
        qa = qb = 0.0
        for i in range(3):
            if pm[i] > half[i]:
                c = a[i] - half[i]
                qa += d[i] * d[i]
                qb += 2.0 * d[i] * c
            elif pm[i] < -half[i]:
                c = a[i] + half[i]
                qa += d[i] * d[i]
                qb += 2.0 * d[i] * c
        if qa > 1e-12:
            t_star = max(t0, min(t1, -qb / (2.0 * qa)))
            val = _local_point_dist_sq(a + t_star * d, half[0], half[1], half[2], "box")
            if val < best:
                best = val
    return best


def _segment_cylinder_dist_sq(a: np.ndarray, d: np.ndarray, r: float, hz: float) -> float:
    ts = [0.0, 1.0]
    if abs(d[2]) > 1e-12:
        for bound in (-hz, hz):
            t = (bound - a[2]) / d[2]
            if 0.0 < t < 1.0:
                ts.append(float(t))
    dxy_sq = float(d[0] * d[0] + d[1] * d[1])
    if dxy_sq > 1e-12:
        t_xy = -(float(a[0] * d[0] + a[1] * d[1])) / dxy_sq
        if 0.0 < t_xy < 1.0:
            ts.append(t_xy)
        b_coef = 2.0 * float(a[0] * d[0] + a[1] * d[1])
        c_coef = float(a[0] * a[0] + a[1] * a[1]) - r * r
        disc = b_coef * b_coef - 4.0 * dxy_sq * c_coef
        if disc >= 0.0:
            sdisc = math.sqrt(disc)
            for root_t in ((-b_coef - sdisc) / (2.0 * dxy_sq), (-b_coef + sdisc) / (2.0 * dxy_sq)):
                if 0.0 < root_t < 1.0:
                    ts.append(root_t)

    def eval_t(t: float) -> float:
        return _local_point_dist_sq(a + t * d, r, r, hz, "cylinder")

    best = min(eval_t(t) for t in ts)
    if best <= 1e-12:
        return 0.0
    # g(t)는 [0, 1]에서 볼록 함수이므로 황금분할 탐색으로 전역 최솟값을 정밀 계산한다.
    phi = 0.5 * (math.sqrt(5.0) - 1.0)
    lo, hi = 0.0, 1.0
    x1 = hi - phi * (hi - lo)
    x2 = lo + phi * (hi - lo)
    f1, f2 = eval_t(x1), eval_t(x2)
    best = min(best, f1, f2)
    for _ in range(36):
        if best <= 1e-12 or (hi - lo) <= 1e-7:
            break
        if f1 < f2:
            hi, x2, f2 = x2, x1, f1
            x1 = hi - phi * (hi - lo)
            f1 = eval_t(x1)
            if f1 < best:
                best = f1
        else:
            lo, x1, f1 = x1, x2, f2
            x2 = lo + phi * (hi - lo)
            f2 = eval_t(x2)
            if f2 < best:
                best = f2
    return best


def segment_hits_obstacle(
    p0: np.ndarray,
    p1: np.ndarray,
    radius_mm: float,
    obs: dict,
    margin_mm: float = SAFETY_MARGIN_MM,
) -> bool:
    """선분 캡슐(p0->p1, 반경 radius_mm)과 장애물(box/cylinder, 여유 margin_mm)의 교차 여부."""
    pts = np.vstack([np.asarray(p0, dtype=float), np.asarray(p1, dtype=float)])
    local, hx, hy, hz, kind = _to_local_pts(pts, obs)
    a, b = local[0], local[1]
    d = b - a
    thresh = max(0.0, float(radius_mm)) + max(0.0, float(margin_mm))
    thresh_sq = thresh * thresh
    if float(np.dot(d, d)) <= 1e-12:
        return _local_point_dist_sq(a, hx, hy, hz, kind) < thresh_sq - EPS
    if kind == "cylinder":
        dist_sq = _segment_cylinder_dist_sq(a, d, hx, hz)
    else:
        dist_sq = _segment_box_dist_sq(a, d, (hx, hy, hz))
    return dist_sq < thresh_sq - EPS


def _closest_on_segment(a: np.ndarray, b: np.ndarray) -> tuple[np.ndarray, list[np.ndarray]]:
    ab = b - a
    denom = float(np.dot(ab, ab))
    if denom <= 1e-24:
        return a, [a]
    t = -float(np.dot(a, ab)) / denom
    if t <= 0.0:
        return a, [a]
    if t >= 1.0:
        return b, [b]
    return a + t * ab, [a, b]


def _closest_on_triangle(a: np.ndarray, b: np.ndarray, c: np.ndarray) -> tuple[np.ndarray, list[np.ndarray]]:
    # Ericson Voronoi-region closest-point-to-origin for triangle (a, b, c).
    ab = b - a
    ac = c - a
    ao = -a
    d1 = float(np.dot(ab, ao))
    d2 = float(np.dot(ac, ao))
    if d1 <= 0.0 and d2 <= 0.0:
        return a, [a]

    bo = -b
    d3 = float(np.dot(ab, bo))
    d4 = float(np.dot(ac, bo))
    if d3 >= 0.0 and d4 <= d3:
        return b, [b]

    vc = d1 * d4 - d3 * d2
    if vc <= 0.0 and d1 >= 0.0 and d3 <= 0.0:
        denom = d1 - d3
        w = d1 / denom if denom > 1e-24 else 0.0
        return a + w * ab, [a, b]

    co = -c
    d5 = float(np.dot(ab, co))
    d6 = float(np.dot(ac, co))
    if d6 >= 0.0 and d5 <= d6:
        return c, [c]

    vb = d5 * d2 - d1 * d6
    if vb <= 0.0 and d2 >= 0.0 and d6 <= 0.0:
        denom = d2 - d6
        w = d2 / denom if denom > 1e-24 else 0.0
        return a + w * ac, [a, c]

    va = d3 * d6 - d5 * d4
    if va <= 0.0 and (d4 - d3) >= 0.0 and (d5 - d6) >= 0.0:
        denom = (d4 - d3) + (d5 - d6)
        w = (d4 - d3) / denom if denom > 1e-24 else 0.0
        return b + w * (c - b), [b, c]

    s = va + vb + vc
    rel_tol = 1e-18 * float(np.dot(ab, ab)) * float(np.dot(ac, ac))
    if s > max(1e-24, rel_tol) and va >= 0.0 and vb >= 0.0 and vc >= 0.0:
        inv = 1.0 / s
        return a + (vb * inv) * ab + (vc * inv) * ac, [a, b, c]

    # Degenerate collinear triangle or tiny negative rounding: best of the three edges.
    best_v, best_s = _closest_on_segment(a, b)
    best_d2 = float(np.dot(best_v, best_v))
    for p0, p1 in ((a, c), (b, c)):
        cand_v, cand_s = _closest_on_segment(p0, p1)
        cand_d2 = float(np.dot(cand_v, cand_v))
        if cand_d2 < best_d2:
            best_v, best_s, best_d2 = cand_v, cand_s, cand_d2
    return best_v, best_s


def _closest_on_simplex(simplex: list[np.ndarray]) -> tuple[np.ndarray, list[np.ndarray], bool]:
    k = len(simplex)
    if k == 1:
        return simplex[0], simplex, False
    if k == 2:
        v, kept = _closest_on_segment(simplex[0], simplex[1])
        return v, kept, False
    if k == 3:
        v, kept = _closest_on_triangle(simplex[0], simplex[1], simplex[2])
        return v, kept, False

    a, b, c, d = simplex
    faces = ((a, b, c, d), (a, b, d, c), (a, c, d, b), (b, c, d, a))
    vol6 = float(np.dot(b - a, np.cross(c - a, d - a)))
    scale = float(np.linalg.norm(b - a)) * float(np.linalg.norm(c - a)) * float(np.linalg.norm(d - a))
    degenerate = abs(vol6) <= 1e-12 * max(1.0, scale)

    candidate_faces: list[tuple[np.ndarray, np.ndarray, np.ndarray]] = []
    if degenerate:
        candidate_faces = [(p, q, r) for p, q, r, _s in faces]
    else:
        for p, q, r, s in faces:
            n = np.cross(q - p, r - p)
            if float(np.dot(n, s - p)) > 0.0:
                n = -n
            if float(np.dot(n, -p)) >= 0.0:
                candidate_faces.append((p, q, r))
        if not candidate_faces:
            return np.zeros(3, dtype=float), simplex, True

    best_v, best_s = _closest_on_triangle(*candidate_faces[0])
    best_d2 = float(np.dot(best_v, best_v))
    for p, q, r in candidate_faces[1:]:
        cand_v, cand_s = _closest_on_triangle(p, q, r)
        cand_d2 = float(np.dot(cand_v, cand_v))
        if cand_d2 < best_d2:
            best_v, best_s, best_d2 = cand_v, cand_s, cand_d2
    return best_v, best_s, False


def _tool_cylinder_hits_obstacle(
    top_pt: np.ndarray,
    bottom_pt: np.ndarray,
    radius_mm: float,
    obs: dict,
    margin_mm: float = SAFETY_MARGIN_MM,
) -> bool:
    """수직·기울어진 그리퍼/파지 물체를 평평한 끝단 유한 원기둥으로 취급해 3D GJK로 정확한 최소 거리를 검사한다."""
    pts = np.vstack([np.asarray(top_pt, dtype=float), np.asarray(bottom_pt, dtype=float)])
    local, hx, hy, hz, kind = _to_local_pts(pts, obs)
    a, b = local[0], local[1]
    r = max(0.0, float(radius_mm))
    thresh = max(0.0, float(margin_mm))
    v = b - a
    length = float(np.linalg.norm(v))
    if length <= 1e-9:
        if thresh <= EPS:
            return _local_point_dist_sq(a, hx, hy, hz, kind) <= (r + 1e-6) ** 2
        return _local_point_dist_sq(a, hx, hy, hz, kind) < (r + thresh) ** 2 - EPS

    u = v / length
    c_mid = 0.5 * (a + b)
    hl = 0.5 * length
    if abs(float(u[2])) > 0.999999:
        z_lo = min(float(a[2]), float(b[2]))
        z_hi = max(float(a[2]), float(b[2]))
        dz = max(0.0, z_lo - hz, -hz - z_hi)
        mx, my = float(c_mid[0]), float(c_mid[1])
        if kind == "cylinder":
            d_xy = max(0.0, math.hypot(mx, my) - hx)
        else:
            d_xy = math.hypot(max(abs(mx) - hx, 0.0), max(abs(my) - hy, 0.0))
        d_rad = max(0.0, d_xy - r)
        dist = math.hypot(d_rad, dz)
        return dist <= 1e-6 if thresh <= EPS else dist < thresh - EPS

    def supp_cyl(d: np.ndarray) -> np.ndarray:
        ud = float(np.dot(u, d))
        axial = hl * u if ud >= 0.0 else -hl * u
        perp = d - ud * u
        perp_norm = float(np.linalg.norm(perp))
        radial = perp * (r / perp_norm) if perp_norm > 1e-12 and r > 0.0 else np.zeros(3, dtype=float)
        return c_mid + axial + radial

    def supp_obs(d: np.ndarray) -> np.ndarray:
        sz = hz if float(d[2]) >= 0.0 else -hz
        if kind == "cylinder":
            dx, dy = float(d[0]), float(d[1])
            rho = math.hypot(dx, dy)
            if rho > 1e-12:
                return np.array([hx * dx / rho, hx * dy / rho, sz], dtype=float)
            return np.array([0.0, 0.0, sz], dtype=float)
        return np.array([
            hx if float(d[0]) >= 0.0 else -hx,
            hy if float(d[1]) >= 0.0 else -hy,
            sz,
        ], dtype=float)

    def supp_diff(d: np.ndarray) -> np.ndarray:
        return supp_cyl(d) - supp_obs(-d)

    screen_axes = (
        np.array([1.0, 0.0, 0.0]),
        np.array([-1.0, 0.0, 0.0]),
        np.array([0.0, 1.0, 0.0]),
        np.array([0.0, -1.0, 0.0]),
        np.array([0.0, 0.0, 1.0]),
        np.array([0.0, 0.0, -1.0]),
        u,
        -u,
    )
    lb = -float("inf")
    best_axis = u
    for axis in screen_axes:
        lb_axis = float(np.dot(supp_diff(-axis), axis))
        if thresh <= EPS:
            if lb_axis > 1e-6:
                return False
        elif lb_axis >= thresh - EPS:
            return False
        if lb_axis > lb:
            lb = lb_axis
            best_axis = axis

    # 3D GJK on Minkowski difference C - O with exact separating-plane lower bound.
    simplex: list[np.ndarray] = [supp_diff(-best_axis)]
    for _ in range(96):
        vec, simplex, contains_origin = _closest_on_simplex(simplex)
        if contains_origin:
            return True
        ub = float(np.linalg.norm(vec))
        if thresh <= EPS:
            if ub <= 1e-6:
                return True
        elif ub < thresh - EPS:
            return True

        n = vec / ub
        w = supp_diff(-n)
        cur_lb = float(np.dot(w, n))
        if cur_lb > lb:
            lb = cur_lb
        if thresh <= EPS:
            if lb > 1e-6:
                return False
        elif lb >= thresh - EPS:
            return False

        tol = 1e-5 * max(1.0, ub)
        if ub - lb <= tol:
            return ub <= 1e-6 if thresh <= EPS else ub < thresh - EPS
        if len(simplex) >= 4 or any(float(np.linalg.norm(w - s)) <= 1e-10 for s in simplex):
            return True
        simplex.append(w)

    # Unconverged after iteration cap: fail safe.
    return True


def _point_inside_obs_xy(x_mm: float, y_mm: float, obs: dict, tol_mm: float = 0.0) -> bool:
    cx, cy, _zb, _zt, hx, hy, _hz, yaw_deg, kind = _obs_params(obs)
    lx, ly = _to_local_xy(np.array([x_mm - cx]), np.array([y_mm - cy]), yaw_deg)
    ax, ay = float(lx[0]), float(ly[0])
    if kind == "cylinder":
        return math.hypot(ax, ay) <= hx + tol_mm
    return abs(ax) <= hx + tol_mm and abs(ay) <= hy + tol_mm


def _gripper_volumes(gripper: dict | None, limits, held_obj: dict | None) -> tuple[float, float, float, float, float]:
    """(gripper_length_mm, gripper_radius_mm, held_radius_mm, grip_depth_used_mm, protrude_mm)."""
    g = gripper or {}
    length_mm = float(g.get("length_mm", getattr(limits, "tool_offset_mm", 172.0)))
    open_d = float(g.get("open_mm", 111.9))
    closed_d = float(g.get("closed_mm", 35.0))
    thick = float(g.get("thick_mm", 8.0))
    if held_obj is None:
        return length_mm, 0.5 * open_d + thick, 0.0, 0.0, 0.0
    obj_long = float(held_obj.get("long_mm", held_obj.get("size_mm", 40.0)))
    obj_short = float(held_obj.get("short_mm", obj_long))
    obj_r = 0.5 * max(obj_long, obj_short)
    obj_h = float(held_obj.get("height_mm", 40.0))
    grip_d = float(held_obj.get("grip_depth_mm", 17.0))
    protrude = max(0.0, obj_h - grip_d)
    gripper_r = max(0.5 * closed_d + thick, obj_r)
    return length_mm, gripper_r, obj_r, grip_d, protrude


def _open_gripper_tiers(gripper: dict | None, limits) -> tuple[float, float, float]:
    """열린 그리퍼의 2단 원기둥 치수: (jaw_length_mm, jaw_radius_mm, body_radius_mm)."""
    g = gripper or {}
    open_d = float(g.get("open_mm", 111.9))
    closed_d = float(g.get("closed_mm", 35.0))
    thick = float(g.get("thick_mm", 8.0))
    raw_jaw_len = g.get("jaw_length_mm", 28.0)
    jaw_len = float(raw_jaw_len) if raw_jaw_len is not None else 28.0
    if g.get("body_length_mm") is not None:
        length_mm = float(g.get("length_mm", getattr(limits, "tool_offset_mm", 172.0)))
        jaw_len = max(jaw_len, length_mm - float(g["body_length_mm"]))
    return max(0.0, jaw_len), 0.5 * open_d + thick, 0.5 * closed_d + thick


def _gripper_body_shape(gripper: dict | None, limits) -> tuple[float, float] | None:
    g = gripper or {}
    if g.get("body_length_mm") is None or g.get("body_diameter_mm") is None:
        return None
    length_mm = float(g.get("length_mm", getattr(limits, "tool_offset_mm", 172.0)))
    return min(float(g["body_length_mm"]), length_mm), 0.5 * float(g["body_diameter_mm"])


_ARM_POINTS: dict[str, list[np.ndarray]] = {}


def _arm_points(rv) -> list[np.ndarray]:
    key = str(rv.MODEL_PATH)
    if key not in _ARM_POINTS:
        with np.load(rv.MODEL_PATH) as model:
            _ARM_POINTS[key] = [np.asarray(model[f"v{i}"], dtype=float)[::3] for i in range(4)]
    return _ARM_POINTS[key]


def self_clearance_mm(rv, dh: np.ndarray, q, tool: list[tuple[float, float, float]]) -> float:
    frames = rv.link_frames(dh, q)
    points = np.vstack([p @ f[:3, :3].T + f[:3, 3] for p, f in zip(_arm_points(rv), frames)])
    rel = points - frames[6][:3, 3]
    along = rel @ frames[6][:3, 2]
    radial = np.sqrt(np.maximum(0.0, np.einsum("ij,ij->i", rel, rel) - along**2))
    best = math.inf
    for start, end, radius in tool:
        out = np.maximum(np.maximum(start - along, along - end), 0.0)
        side = radial - radius
        gap = np.where(out > 0.0, np.hypot(out, np.maximum(side, 0.0)), side)
        best = min(best, float(gap.min()))
    return best


def _tool_cylinders(gripper: dict | None, limits, held_obj: dict | None = None) -> list[tuple[float, float, float]]:
    length, radius, _, _, protrude = _gripper_volumes(gripper, limits, held_obj)
    jaw_len, _, _ = _open_gripper_tiers(gripper, limits)
    body_len, body_r = _gripper_body_shape(gripper, limits) or (max(0.0, length - jaw_len), 49.5)
    return [(0.0, body_len, body_r), (max(0.0, length - jaw_len), length + protrude, radius)]


def _point_to_segment_dist_2d(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    ab = b - a
    ab_sq = float(np.dot(ab, ab))
    if ab_sq <= 1e-12:
        return float(np.linalg.norm(p - a))
    t = max(0.0, min(1.0, float(np.dot(p - a, ab) / ab_sq)))
    return float(np.linalg.norm(p - (a + t * ab)))


def _rect_hits_obs_xy(corners_4x2: np.ndarray, obs: dict, margin_mm: float = JAW_CLEARANCE_MARGIN_MM) -> bool:
    cx, cy, _zb, _zt, hx, hy, _hz, yaw_deg, kind = _obs_params(obs)
    lx, ly = _to_local_xy(corners_4x2[:, 0] - cx, corners_4x2[:, 1] - cy, yaw_deg)
    poly = np.column_stack([lx, ly])
    if kind == "cylinder":
        r_eff = hx + margin_mm
        # 원점이 볼록 사각형 안에 있는지(부호 있는 외적 방향 일치) 확인
        signs = []
        for i in range(4):
            a, b = poly[i], poly[(i + 1) % 4]
            cross = (b[0] - a[0]) * (-a[1]) - (b[1] - a[1]) * (-a[0])
            signs.append(cross)
        if all(s >= -1e-9 for s in signs) or all(s <= 1e-9 for s in signs):
            return True
        origin = np.zeros(2, dtype=float)
        return any(_point_to_segment_dist_2d(origin, poly[i], poly[(i + 1) % 4]) < r_eff - EPS for i in range(4))

    # 2D SAT: 장애물 AABB([-hx-m, hx+m] × [-hy-m, hy+m]) vs 회전된 직사각형
    ex, ey = hx + margin_mm, hy + margin_mm
    if poly[:, 0].max() < -ex + EPS or poly[:, 0].min() > ex - EPS:
        return False
    if poly[:, 1].max() < -ey + EPS or poly[:, 1].min() > ey - EPS:
        return False
    box_corners = np.array([[-ex, -ey], [ex, -ey], [ex, ey], [-ex, ey]], dtype=float)
    for edge_idx in (0, 1):
        edge = poly[edge_idx + 1] - poly[edge_idx]
        norm = float(np.hypot(edge[0], edge[1]))
        if norm <= 1e-12:
            continue
        axis = np.array([-edge[1] / norm, edge[0] / norm], dtype=float)
        p_proj = poly @ axis
        b_proj = box_corners @ axis
        if p_proj.max() < b_proj.min() + EPS or b_proj.max() < p_proj.min() + EPS:
            return False
    return True


def _check_jaw_clearance_detail(
    center_xy: tuple[float, float],
    grip_z_mm: float,
    jaw0_deg: float,
    gripper: dict,
    obstacles: list[dict],
    *,
    ignore_ids: set[str] | frozenset[str] = frozenset(),
    margin_mm: float = JAW_CLEARANCE_MARGIN_MM,
) -> tuple[str, list[str]]:
    """3지 턱 열림/닫힘 궤적과 활성 장애물·비목표 물체 간 기하 간섭 상세(사유, 충돌 ID 목록)를 반환한다."""
    g = gripper or {}
    open_d = float(g.get("open_mm", 111.9))
    closed_d = float(g.get("closed_mm", 35.0))
    thick = float(g.get("thick_mm", 8.0))
    width = float(g.get("width_mm", 14.0))
    jaw_len = float(g.get("jaw_length_mm", 28.0))
    x_mm, y_mm = float(center_xy[0]), float(center_xy[1])
    active = [
        o for o in obstacles
        if o.get("enabled", True)
        and o["id"] not in ignore_ids
        and float(o["z_base_mm"]) + float(o["height_mm"]) > grip_z_mm + EPS
        and float(o["z_base_mm"]) < grip_z_mm + jaw_len - EPS
    ]
    if not active:
        return "", []

    jaw_count = 3
    near_open = 0.5 * open_d
    far_open = near_open + thick
    near_closed = 0.5 * closed_d
    half_w = 0.5 * width
    reasons: list[str] = []
    hit_ids: list[str] = []

    for n in range(jaw_count):
        deg = (jaw0_deg + n * 360.0 / jaw_count + 180.0) % 360.0 - 180.0
        rad = math.radians(deg)
        c, s = math.cos(rad), math.sin(rad)

        def corners(r0: float, r1: float) -> np.ndarray:
            return np.array([
                [x_mm + r0 * c + half_w * s, y_mm + r0 * s - half_w * c],
                [x_mm + r1 * c + half_w * s, y_mm + r1 * s - half_w * c],
                [x_mm + r1 * c - half_w * s, y_mm + r1 * s + half_w * c],
                [x_mm + r0 * c - half_w * s, y_mm + r0 * s + half_w * c],
            ], dtype=float)

        open_rect = corners(near_open, far_open)
        sweep_rect = corners(near_closed, near_open)
        for obs in active:
            label = obs.get("label") or obs["id"]
            if _rect_hits_obs_xy(open_rect, obs, margin_mm):
                reasons.append(f"턱 {n + 1}({deg:.0f}° 방향)이 내려갈 자리에 장애물 '{label}'({obs['id']})이 있습니다")
                if obs["id"] not in hit_ids:
                    hit_ids.append(obs["id"])
            elif _rect_hits_obs_xy(sweep_rect, obs, margin_mm):
                reasons.append(f"턱 {n + 1}({deg:.0f}° 방향)이 닫히는 길에 장애물 '{label}'({obs['id']})이 있습니다")
                if obs["id"] not in hit_ids:
                    hit_ids.append(obs["id"])

    return " / ".join(reasons), hit_ids


def check_jaw_clearance(
    center_xy: tuple[float, float],
    grip_z_mm: float,
    jaw0_deg: float,
    gripper: dict,
    obstacles: list[dict],
    *,
    ignore_ids: set[str] | frozenset[str] = frozenset(),
    margin_mm: float = JAW_CLEARANCE_MARGIN_MM,
) -> str:
    """3지 턱 열림/닫힘 궤적과 활성 장애물·비목표 물체 간 기하 간섭을 검사한다. 비었으면 ""."""
    return _check_jaw_clearance_detail(
        center_xy,
        grip_z_mm,
        jaw0_deg,
        gripper,
        obstacles,
        ignore_ids=ignore_ids,
        margin_mm=margin_mm,
    )[0]


def _check_pose_bounds(rio, limits, pose, speed_mm_s: float) -> str:
    try:
        rio.check_pose(limits, pose, speed_mm_s, xy_free=False)
        return ""
    except rio.SafetyError as exc:
        return str(exc)


def _robot_view_and_io():
    return _load_mod(_resolve_file(CODE_ROOT, "robot/robot_view.py"), "robot_view"), _load_mod(
        _resolve_file(CODE_ROOT, "robot/robot_io.py"), "robot_io", (_resolve_file(CODE_ROOT, "robot/robot_io.py").parent,)
    )


def _interp_sample_pose(rv, rio, start_mat: np.ndarray, start_pos: np.ndarray, delta_pos: np.ndarray, turn: np.ndarray, frac: float):
    m = np.eye(4)
    m[:3, :3] = rv.turn_matrix(turn * frac) @ start_mat[:3, :3]
    m[:3, 3] = start_pos + delta_pos * frac
    xyz_rot = rv.matrix_pose(m)
    return m, rio.Pose(xyz_rot[0], xyz_rot[1], xyz_rot[2], (xyz_rot[3], xyz_rot[4], xyz_rot[5]))


def _check_sample_collisions(
    rv,
    dh: np.ndarray,
    to_flange_inv: np.ndarray,
    q: np.ndarray,
    active_obs: list[dict],
    *,
    gripper_len: float,
    gripper_r: float,
    held_r: float,
    grip_d: float,
    protrude: float,
    is_vertical: bool,
    landing_obs_id: str | None,
    landing_z_mm: float | None,
    margin_mm: float,
    jaw_len: float = 0.0,
    body_r: float | None = None,
    body_shape: tuple[float, float] | None = None,
) -> tuple[list[str], list[float] | None]:
    if not active_obs:
        return [], None
    frames = rv.link_frames(dh, q)
    origins = frames[:7, :3, 3]
    tip_frame = frames[6] @ to_flange_inv
    tip_pos = tip_frame[:3, 3]
    tool_z = tip_frame[:3, 2]
    flange_pos = tip_pos - tool_z * gripper_len
    bottom_pos = tip_pos + tool_z * protrude if held_r > 0.0 else tip_pos
    held_top_pos = tip_pos - tool_z * grip_d if held_r > 0.0 else tip_pos

    hit_ids: list[str] = []
    hit_pt: list[float] | None = None

    for obs in active_obs:
        obs_id = obs["id"]
        hit = False
        candidate_pt: np.ndarray | None = None

        exempt_tool = False
        if (
            landing_obs_id is not None
            and obs_id == landing_obs_id
            and is_vertical
            and landing_z_mm is not None
            and float(bottom_pos[2]) >= landing_z_mm - LANDING_Z_TOL_MM
            and _point_inside_obs_xy(float(tip_pos[0]), float(tip_pos[1]), obs, tol_mm=1.0)
        ):
            exempt_tool = True

        if not exempt_tool:
            if held_r <= 0.0 and jaw_len > 0.0 and body_r is not None:
                eff_jaw_len = min(gripper_len, jaw_len)
                jaw_top_pos = tip_pos - tool_z * eff_jaw_len
                if _tool_cylinder_hits_obstacle(jaw_top_pos, tip_pos, gripper_r, obs, margin_mm):
                    hit = True
                    candidate_pt = tip_pos
                elif gripper_len > eff_jaw_len + 1e-6 and _tool_cylinder_hits_obstacle(flange_pos, jaw_top_pos, body_r, obs, margin_mm):
                    hit = True
                    candidate_pt = jaw_top_pos
            else:
                if _tool_cylinder_hits_obstacle(flange_pos, tip_pos, gripper_r, obs, margin_mm):
                    hit = True
                    candidate_pt = tip_pos
                elif held_r > 0.0 and _tool_cylinder_hits_obstacle(held_top_pos, bottom_pos, held_r, obs, margin_mm):
                    hit = True
                    candidate_pt = bottom_pos
            if not hit and body_shape is not None:
                body_len, shape_r = body_shape
                body_end = flange_pos + tool_z * body_len
                if _tool_cylinder_hits_obstacle(flange_pos, body_end, shape_r, obs, margin_mm):
                    hit = True
                    candidate_pt = body_end

        if not hit and float(tool_z[2]) > -math.cos(math.radians(WRIST_CAMERA_CHECK_TILT_DEG)):
            back, front, radius = WRIST_CAMERA_ENVELOPE_MM
            camera_end = flange_pos + tool_z * front
            if _tool_cylinder_hits_obstacle(flange_pos + tool_z * back, camera_end, radius, obs, margin_mm):
                hit = True
                candidate_pt = camera_end

        if not hit:
            for link_idx in range(6):
                a = origins[link_idx]
                b = origins[link_idx + 1]
                if segment_hits_obstacle(a, b, ARM_LINK_RADII_MM[link_idx], obs, margin_mm):
                    hit = True
                    candidate_pt = 0.5 * (a + b)
                    break

        if hit:
            hit_ids.append(obs_id)
            if hit_pt is None and candidate_pt is not None:
                hit_pt = [round(float(v), 2) for v in candidate_pt]

    return hit_ids, hit_pt


def check_linear_segment(
    dh: np.ndarray,
    to_flange: np.ndarray,
    limits,
    start_pose,
    end_pose,
    start_joints: list[float] | tuple[float, ...] | np.ndarray,
    obstacles: list[dict],
    *,
    gripper: dict,
    held_obj: dict | None = None,
    ignore_obs_ids: set[str] | frozenset[str] = frozenset(),
    landing_obs_id: str | None = None,
    landing_z_mm: float | None = None,
    sample_step_mm: float = SAMPLE_STEP_MM,
    margin_mm: float = SAFETY_MARGIN_MM,
) -> dict:
    """직선 구간의 작업 범위(xy_free=False), 연속 IK(JUMP_DEG), 그리퍼+파지물+링크 1~6 충돌을 검사한다."""
    rv, rio = _robot_view_and_io()
    speed_chk = float(limits.speed_max_mm_s)
    for label, pose in (("시작", start_pose), ("목표", end_pose)):
        err = _check_pose_bounds(rio, limits, pose, speed_chk)
        if err:
            return {
                "ok": False,
                "reason": f"{label} 자세 범위 초과: {err}",
                "colliding_ids": [],
                "collision_point": [round(pose.x_mm, 2), round(pose.y_mm, 2), round(pose.z_mm, 2)],
                "joints_seq": [],
                "end_joints": None,
            }

    to_flange_inv = np.linalg.inv(to_flange)
    start_mat = rv.pose_matrix(rv.pose6(start_pose))
    end_mat = rv.pose_matrix(rv.pose6(end_pose))
    start_pos = start_mat[:3, 3]
    delta_pos = end_mat[:3, 3] - start_pos
    dist_mm = float(np.linalg.norm(delta_pos))
    turn = rv.turn_vector(end_mat[:3, :3] @ start_mat[:3, :3].T)
    rot_deg = math.degrees(float(np.linalg.norm(turn)))
    is_vertical = math.hypot(float(delta_pos[0]), float(delta_pos[1])) <= 1.0

    active_obs = [o for o in obstacles if o.get("enabled", True) and o["id"] not in ignore_obs_ids]
    gripper_len, gripper_r, held_r, grip_d, protrude = _gripper_volumes(gripper, limits, held_obj)
    jaw_len, _, body_r = _open_gripper_tiers(gripper, limits) if held_r <= 0.0 else (0.0, 0.0, None)
    body_shape = _gripper_body_shape(gripper, limits)

    seed = np.asarray(start_joints, dtype=float)
    q0 = rv.solve(dh, seed, start_mat @ to_flange)
    if q0 is None:
        return {
            "ok": False,
            "reason": f"시작 자세(X {start_pose.x_mm:.0f}, Y {start_pose.y_mm:.0f}, Z {start_pose.z_mm:.0f} mm)의 IK 해를 찾지 못했습니다.",
            "colliding_ids": [],
            "collision_point": [round(start_pose.x_mm, 2), round(start_pose.y_mm, 2), round(start_pose.z_mm, 2)],
            "joints_seq": [],
            "end_joints": None,
        }
    if float(np.max(np.abs(q0 - seed))) > rv.JUMP_DEG + EPS:
        return {
            "ok": False,
            "reason": "시작 관절값과 시작 자세 사이 관절 변화가 10°를 초과합니다.",
            "colliding_ids": [],
            "collision_point": [round(start_pose.x_mm, 2), round(start_pose.y_mm, 2), round(start_pose.z_mm, 2)],
            "joints_seq": [],
            "end_joints": None,
        }

    tool = _tool_cylinders(gripper, limits, held_obj)
    self_limit = min(SAFETY_MARGIN_MM, self_clearance_mm(rv, dh, q0, tool) - 0.5)

    def eval_sample(frac: float, prev_q: np.ndarray):
        tip_mat, pose = _interp_sample_pose(rv, rio, start_mat, start_pos, delta_pos, turn, frac)
        err = _check_pose_bounds(rio, limits, pose, speed_chk)
        if err:
            return None, pose, f"경로 범위 초과: {err}", [], [round(pose.x_mm, 2), round(pose.y_mm, 2), round(pose.z_mm, 2)]
        q = rv.solve(dh, prev_q, tip_mat @ to_flange)
        if q is None:
            return None, pose, f"도달 불가(IK 실패): X {pose.x_mm:.0f}, Y {pose.y_mm:.0f}, Z {pose.z_mm:.0f} mm", [], [round(pose.x_mm, 2), round(pose.y_mm, 2), round(pose.z_mm, 2)]
        if self_clearance_mm(rv, dh, q, tool) < self_limit:
            return None, pose, f"그리퍼가 로봇 몸에 닿을 수 있습니다: X {pose.x_mm:.0f}, Y {pose.y_mm:.0f}, Z {pose.z_mm:.0f} mm", [], [round(pose.x_mm, 2), round(pose.y_mm, 2), round(pose.z_mm, 2)]
        return q, pose, "", [], None

    joints_seq: list[list[float]] = [np.round(q0, 3).tolist()]
    hit0, pt0 = _check_sample_collisions(
        rv, dh, to_flange_inv, q0, active_obs,
        gripper_len=gripper_len, gripper_r=gripper_r, held_r=held_r,
        grip_d=grip_d, protrude=protrude, is_vertical=is_vertical,
        landing_obs_id=landing_obs_id, landing_z_mm=landing_z_mm, margin_mm=margin_mm,
        jaw_len=jaw_len, body_r=body_r, body_shape=body_shape,
    )
    if hit0:
        return {
            "ok": False,
            "reason": f"장애물 충돌 감지: {', '.join(hit0)}",
            "colliding_ids": hit0,
            "collision_point": pt0,
            "joints_seq": joints_seq,
            "end_joints": None,
        }

    if dist_mm <= 1e-6 and rot_deg <= 1e-6:
        return {
            "ok": True,
            "reason": "",
            "colliding_ids": [],
            "collision_point": None,
            "joints_seq": joints_seq,
            "end_joints": joints_seq[-1],
        }

    n_steps = max(1, int(math.ceil(max(dist_mm / max(1.0, sample_step_mm), rot_deg / 5.0))))
    step_fracs = [i / n_steps for i in range(1, n_steps + 1)]
    prev_q = q0
    prev_frac = 0.0
    stack = list(reversed(step_fracs))

    while stack:
        target_frac = stack.pop()
        q, pose, err, _, err_pt = eval_sample(target_frac, prev_q)
        if err:
            return {
                "ok": False,
                "reason": err,
                "colliding_ids": [],
                "collision_point": err_pt,
                "joints_seq": joints_seq,
                "end_joints": None,
            }
        jump = float(np.max(np.abs(q - prev_q)))
        if jump > rv.JUMP_DEG:
            span_mm = (target_frac - prev_frac) * dist_mm
            span_deg = (target_frac - prev_frac) * rot_deg
            if span_mm > rv.WAYPOINT_MM or span_deg > rv.WAYPOINT_DEG:
                mid = 0.5 * (prev_frac + target_frac)
                stack.append(target_frac)
                stack.append(mid)
                continue
            return {
                "ok": False,
                "reason": f"관절 급변({jump:.1f}° > {rv.JUMP_DEG:.0f}°): X {pose.x_mm:.0f}, Y {pose.y_mm:.0f}, Z {pose.z_mm:.0f} mm",
                "colliding_ids": [],
                "collision_point": [round(pose.x_mm, 2), round(pose.y_mm, 2), round(pose.z_mm, 2)],
                "joints_seq": joints_seq,
                "end_joints": None,
            }

        hit_ids, hit_pt = _check_sample_collisions(
            rv, dh, to_flange_inv, q, active_obs,
            gripper_len=gripper_len, gripper_r=gripper_r, held_r=held_r,
            grip_d=grip_d, protrude=protrude, is_vertical=is_vertical,
            landing_obs_id=landing_obs_id, landing_z_mm=landing_z_mm, margin_mm=margin_mm,
            jaw_len=jaw_len, body_r=body_r, body_shape=body_shape,
        )
        joints_seq.append(np.round(q, 3).tolist())
        if hit_ids:
            return {
                "ok": False,
                "reason": f"장애물 충돌 감지: {', '.join(hit_ids)}",
                "colliding_ids": hit_ids,
                "collision_point": hit_pt,
                "joints_seq": joints_seq,
                "end_joints": None,
            }
        prev_q = q
        prev_frac = target_frac

    return {
        "ok": True,
        "reason": "",
        "colliding_ids": [],
        "collision_point": None,
        "joints_seq": joints_seq,
        "end_joints": joints_seq[-1],
    }


def _grid_axis(lo: float, hi: float, step_mm: float) -> np.ndarray:
    n = max(1, int(math.ceil((hi - lo) / step_mm)))
    return np.linspace(lo, hi, n + 1)


def _xy_occupancy(
    xs: np.ndarray,
    ys: np.ndarray,
    z_mm: float,
    active_obs: list[dict],
    tool_r: float,
    protrude: float,
    gripper_len: float,
    extra_inflate: dict[str, float],
    blocked_zones: list[tuple[float, float, float]],
) -> np.ndarray:
    ny, nx = len(ys), len(xs)
    occ = np.zeros((ny, nx), dtype=bool)
    xg, yg = np.meshgrid(xs, ys)
    xy = np.stack([xg, yg], axis=-1)
    z_lo = z_mm - protrude
    z_hi = z_mm + gripper_len
    for obs in active_obs:
        zb = float(obs["z_base_mm"])
        zt = zb + float(obs["height_mm"])
        if z_hi <= zb - SAFETY_MARGIN_MM or z_lo >= zt + SAFETY_MARGIN_MM:
            continue
        thresh = tool_r + SAFETY_MARGIN_MM + float(extra_inflate.get(obs["id"], 0.0))
        occ |= _obs_xy_distances(xy, obs) < thresh - EPS
    for bx, by, br in blocked_zones:
        occ |= ((xg - bx) ** 2 + (yg - by) ** 2) <= br * br
    return occ


def _xy_segment_clear(
    p0: tuple[float, float],
    p1: tuple[float, float],
    z_mm: float,
    active_obs: list[dict],
    tool_r: float,
    protrude: float,
    gripper_len: float,
    extra_inflate: dict[str, float],
    blocked_zones: list[tuple[float, float, float]] | tuple[tuple[float, float, float], ...] = (),
) -> bool:
    if blocked_zones:
        seg_a = np.array([p0[0], p0[1]], dtype=float)
        seg_b = np.array([p1[0], p1[1]], dtype=float)
        for bx, by, br in blocked_zones:
            if _point_to_segment_dist_2d(np.array([bx, by], dtype=float), seg_a, seg_b) <= float(br) + EPS:
                return False
    z_lo = z_mm - protrude
    z_hi = z_mm + gripper_len
    a = np.array([p0[0], p0[1], z_mm], dtype=float)
    b = np.array([p1[0], p1[1], z_mm], dtype=float)
    for obs in active_obs:
        zb = float(obs["z_base_mm"])
        zt = zb + float(obs["height_mm"])
        if z_hi <= zb - SAFETY_MARGIN_MM or z_lo >= zt + SAFETY_MARGIN_MM:
            continue
        # 수평 구간에서는 장애물 Z 중간 높이에 투영하여 XY 간섭만 정확하게 검사한다.
        zc = 0.5 * (zb + zt)
        pa = np.array([a[0], a[1], zc], dtype=float)
        pb = np.array([b[0], b[1], zc], dtype=float)
        margin = SAFETY_MARGIN_MM + float(extra_inflate.get(obs["id"], 0.0))
        if segment_hits_obstacle(pa, pb, tool_r, obs, margin_mm=margin):
            return False
    return True


def _astar_2d(occ: np.ndarray, xs: np.ndarray, ys: np.ndarray, start_idx: tuple[int, int], goal_idx: tuple[int, int]) -> list[tuple[int, int]] | None:
    ny, nx = occ.shape
    si, sj = start_idx
    gi, gj = goal_idx
    if si == gi and sj == gj:
        return [(si, sj)]
    # 시작/목표 셀이 미세 여유 팽창에 걸린 경우 진입·탈출만 허용하고 최종 검증에서 엄격히 거른다.
    work_occ = occ.copy()
    work_occ[si, sj] = False
    work_occ[gi, gj] = False

    def heur(iy: int, ix: int) -> float:
        return math.hypot(xs[ix] - xs[gj], ys[iy] - ys[gi])

    neighbors = ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1))
    g_score = {(si, sj): 0.0}
    came_from: dict[tuple[int, int], tuple[int, int]] = {}
    open_heap: list[tuple[float, float, int, int]] = [(heur(si, sj), 0.0, si, sj)]
    closed: set[tuple[int, int]] = set()

    while open_heap:
        _f, g, iy, ix = heapq.heappop(open_heap)
        if (iy, ix) in closed:
            continue
        if iy == gi and ix == gj:
            path = [(iy, ix)]
            while (iy, ix) in came_from:
                iy, ix = came_from[(iy, ix)]
                path.append((iy, ix))
            path.reverse()
            return path
        closed.add((iy, ix))
        for dy, dx in neighbors:
            ni, nj = iy + dy, ix + dx
            if not (0 <= ni < ny and 0 <= nj < nx) or work_occ[ni, nj]:
                continue
            if dy != 0 and dx != 0 and (work_occ[iy, nj] or work_occ[ni, ix]):
                continue
            step_cost = math.hypot(xs[nj] - xs[ix], ys[ni] - ys[iy])
            ng = g + step_cost
            if ng < g_score.get((ni, nj), float("inf")):
                g_score[(ni, nj)] = ng
                came_from[(ni, nj)] = (iy, ix)
                heapq.heappush(open_heap, (ng + heur(ni, nj), ng, ni, nj))
    return None


def _string_pull_xy(
    pts: list[tuple[float, float]],
    z_mm: float,
    active_obs: list[dict],
    tool_r: float,
    protrude: float,
    gripper_len: float,
    extra_inflate: dict[str, float],
    blocked_zones: list[tuple[float, float, float]] | tuple[tuple[float, float, float], ...] = (),
) -> list[tuple[float, float]]:
    if len(pts) <= 2:
        return list(pts)
    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        best_j = i + 1
        for j in range(len(pts) - 1, i + 1, -1):
            if _xy_segment_clear(pts[i], pts[j], z_mm, active_obs, tool_r, protrude, gripper_len, extra_inflate, blocked_zones):
                best_j = j
                break
        out.append(pts[best_j])
        i = best_j
    return out


def _astar_3d(
    occ_3d: np.ndarray,
    xs: np.ndarray,
    ys: np.ndarray,
    zs: np.ndarray,
    start_idx: tuple[int, int, int],
    goal_idx: tuple[int, int, int],
) -> list[tuple[int, int, int]] | None:
    nz, ny, nx = occ_3d.shape
    sk, si, sj = start_idx
    gk, gi, gj = goal_idx
    work_occ = occ_3d.copy()
    work_occ[sk, si, sj] = False
    work_occ[gk, gi, gj] = False

    def heur(iz: int, iy: int, ix: int) -> float:
        return math.sqrt((xs[ix] - xs[gj]) ** 2 + (ys[iy] - ys[gi]) ** 2 + (zs[iz] - zs[gk]) ** 2)

    xy_dirs = ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1))
    g_score = {(sk, si, sj): 0.0}
    came_from: dict[tuple[int, int, int], tuple[int, int, int]] = {}
    open_heap: list[tuple[float, float, int, int, int]] = [(heur(sk, si, sj), 0.0, sk, si, sj)]
    closed: set[tuple[int, int, int]] = set()

    while open_heap:
        _f, g, iz, iy, ix = heapq.heappop(open_heap)
        node = (iz, iy, ix)
        if node in closed:
            continue
        if node == (gk, gi, gj):
            path = [node]
            while node in came_from:
                node = came_from[node]
                path.append(node)
            path.reverse()
            return path
        closed.add(node)
        for dy, dx in xy_dirs:
            ni, nj = iy + dy, ix + dx
            if not (0 <= ni < ny and 0 <= nj < nx) or work_occ[iz, ni, nj]:
                continue
            if dy != 0 and dx != 0 and (work_occ[iz, iy, nj] or work_occ[iz, ni, ix]):
                continue
            step = math.hypot(xs[nj] - xs[ix], ys[ni] - ys[iy])
            nxt = (iz, ni, nj)
            ng = g + step
            if ng < g_score.get(nxt, float("inf")):
                g_score[nxt] = ng
                came_from[nxt] = node
                heapq.heappush(open_heap, (ng + heur(*nxt), ng, *nxt))
        for dz in (-1, 1):
            nk = iz + dz
            if not (0 <= nk < nz) or work_occ[nk, iy, ix]:
                continue
            step = abs(float(zs[nk] - zs[iz]))
            nxt = (nk, iy, ix)
            ng = g + step
            if ng < g_score.get(nxt, float("inf")):
                g_score[nxt] = ng
                came_from[nxt] = node
                heapq.heappush(open_heap, (ng + heur(*nxt), ng, *nxt))
    return None


def _seg_clear_3d(
    p0: tuple[float, float, float],
    p1: tuple[float, float, float],
    active_obs: list[dict],
    tool_r: float,
    protrude: float,
    gripper_len: float,
) -> bool:
    a = np.array(p0, dtype=float)
    b = np.array(p1, dtype=float)
    dist = float(np.linalg.norm(b - a))
    n = max(1, int(math.ceil(dist / SAMPLE_STEP_MM)))
    for i in range(n + 1):
        pt = a + (b - a) * (i / n)
        top_pt = np.array([pt[0], pt[1], pt[2] + gripper_len], dtype=float)
        bot_pt = np.array([pt[0], pt[1], pt[2] - protrude], dtype=float)
        for obs in active_obs:
            if _tool_cylinder_hits_obstacle(top_pt, bot_pt, tool_r, obs, SAFETY_MARGIN_MM):
                return False
    return True


def _string_pull_3d(
    pts: list[tuple[float, float, float]],
    active_obs: list[dict],
    tool_r: float,
    protrude: float,
    gripper_len: float,
) -> list[tuple[float, float, float]]:
    if len(pts) <= 2:
        return list(pts)
    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        best_j = i + 1
        for j in range(len(pts) - 1, i + 1, -1):
            if _seg_clear_3d(pts[i], pts[j], active_obs, tool_r, protrude, gripper_len):
                best_j = j
                break
        out.append(pts[best_j])
        i = best_j
    return out


def _dedup_poses(poses: list) -> list:
    if not poses:
        return []
    out = [poses[0]]
    for p in poses[1:]:
        prev = out[-1]
        if math.dist((prev.x_mm, prev.y_mm, prev.z_mm), (p.x_mm, p.y_mm, p.z_mm)) > 0.5 or any(
            abs(a - b) > 0.1 for a, b in zip(prev.rotation_deg, p.rotation_deg)
        ):
            out.append(p)
    return out


def _validate_polyline(
    dh: np.ndarray,
    to_flange: np.ndarray,
    limits,
    poses: list,
    start_joints: list[float] | tuple[float, ...] | np.ndarray,
    obstacles: list[dict],
    *,
    gripper: dict,
    held_obj: dict | None,
    ignore_ids: set[str] | frozenset[str],
) -> tuple[bool, float, list[list[float]], list[float] | None, dict | None]:
    total_len = 0.0
    joints_all: list[list[float]] = []
    cur_q = start_joints
    for p0, p1 in zip(poses, poses[1:]):
        chk = check_linear_segment(
            dh,
            to_flange,
            limits,
            p0,
            p1,
            cur_q,
            obstacles,
            gripper=gripper,
            held_obj=held_obj,
            ignore_obs_ids=ignore_ids,
        )
        if not chk["ok"]:
            return False, total_len, joints_all, None, chk
        total_len += math.dist((p0.x_mm, p0.y_mm, p0.z_mm), (p1.x_mm, p1.y_mm, p1.z_mm))
        if not joints_all:
            joints_all.extend(chk["joints_seq"])
        else:
            joints_all.extend(chk["joints_seq"][1:])
        cur_q = chk["end_joints"]
    if not joints_all:
        joints_all = [np.round(np.asarray(start_joints, dtype=float), 3).tolist()]
    return True, total_len, joints_all, joints_all[-1], None


def _obs_labels(ids: list[str], obstacles: list[dict]) -> str:
    by_id = {o["id"]: o.get("label") or o["id"] for o in obstacles}
    return ", ".join(by_id.get(oid, oid) for oid in ids)


def _lean_pose(rv, rio, pose, lean_deg: float, heading_deg: float = 0.0):
    if lean_deg <= 0.0:
        return pose
    heading = math.atan2(pose.y_mm, pose.x_mm) + math.radians(heading_deg)
    axis = np.cross((0.0, 0.0, -1.0), (math.cos(heading), math.sin(heading), 0.0))
    mat = rv.pose_matrix(rv.pose6(pose))
    mat[:3, :3] = rv.turn_matrix(axis * math.radians(lean_deg)) @ mat[:3, :3]
    return rio.Pose(pose.x_mm, pose.y_mm, pose.z_mm, tuple(float(v) for v in rv.matrix_pose(mat)[3:6]))


def _lean_min_z(limits, tool_r: float, protrude: float, lean_deg: float) -> float:
    z_min = max(float(limits.z_min_mm), float(limits.workspace_mm[2][0]))
    return z_min + tool_r * math.sin(math.radians(lean_deg)) + protrude + SAFETY_MARGIN_MM


def _around_base_poses(rio, limits, start_pose, end_pose, z_mm: float) -> list:
    a0 = math.atan2(start_pose.y_mm, start_pose.x_mm)
    turn = (math.atan2(end_pose.y_mm, end_pose.x_mm) - a0 + math.pi) % (2.0 * math.pi) - math.pi
    count = max(2, int(math.ceil(abs(math.degrees(turn)) / 20.0)))
    (x_lo, x_hi), (y_lo, y_hi), _ = limits.workspace_mm
    poses = []
    for i in range(count + 1):
        angle = a0 + turn * i / count
        x, y = BASE_ROUTE_RADIUS_MM * math.cos(angle), BASE_ROUTE_RADIUS_MM * math.sin(angle)
        poses.append(rio.Pose(max(x_lo, min(x_hi, x)), max(y_lo, min(y_hi, y)), z_mm, end_pose.rotation_deg))
    return poses


def _tool_poses_clear(rv, limits, poses, obstacles, tool, margin_mm: float = SAFETY_MARGIN_MM) -> bool:
    length = float(limits.tool_offset_mm)
    min_tilt = math.cos(math.radians(WRIST_CAMERA_CHECK_TILT_DEG))
    for pose in poses:
        mat = rv.pose_matrix(rv.pose6(pose))
        axis = mat[:3, 2]
        flange = mat[:3, 3] - axis * length
        parts = list(tool)
        if float(axis[2]) > -min_tilt:
            parts.append(WRIST_CAMERA_ENVELOPE_MM)
        for obs in obstacles:
            if any(_tool_cylinder_hits_obstacle(flange + axis * a, flange + axis * b, r, obs, margin_mm) for a, b, r in parts):
                return False
    return True


def _between_poses(rv, rio, poses, step_mm: float = 30.0) -> list:
    out = []
    for p0, p1 in zip(poses, poses[1:]):
        start, end = rv.pose_matrix(rv.pose6(p0)), rv.pose_matrix(rv.pose6(p1))
        delta = end[:3, 3] - start[:3, 3]
        turn = rv.turn_vector(end[:3, :3] @ start[:3, :3].T)
        count = max(1, int(math.ceil(float(np.linalg.norm(delta)) / step_mm)))
        out.extend(_interp_sample_pose(rv, rio, start, start[:3, 3], delta, turn, i / count)[1] for i in range(1, count))
    return out


def _free_wrist_candidate(dh, to_flange, limits, start_pose, end_pose, start_joints, obstacles, routes, *, gripper, held_obj, ignore_ids, tool_r, protrude, max_cost=math.inf, only_lean=None):
    rv, rio = _robot_view_and_io()
    z_hi = float(limits.workspace_mm[2][1])
    best = None
    active = [o for o in obstacles if o.get("enabled", True) and o["id"] not in ignore_ids]
    tool = _tool_cylinders(gripper, limits, held_obj)
    if not _tool_poses_clear(rv, limits, [end_pose], active, tool):
        return None
    if only_lean is not None:
        leans = [only_lean]
    else:
        leans = [(0.0, 0.0)] + [(lean, heading) for lean in WRIST_LEAN_DEG for heading in WRIST_LEAN_HEADINGS_DEG]
    for lean, heading in leans:
        if best is not None and lean > best[0]:
            break
        z_need = _lean_min_z(limits, tool_r, protrude, lean) if lean > 0.0 else 0.0
        for route in routes:
            middle = [
                _lean_pose(rv, rio, rio.Pose(p.x_mm, p.y_mm, min(z_hi, max(p.z_mm, z_need)), p.rotation_deg), lean, heading)
                for p in route
            ]
            if any(p.z_mm < z_need for p in middle):
                continue
            poses = [start_pose, *middle, end_pose]
            planned = sum(math.dist((a.x_mm, a.y_mm, a.z_mm), (b.x_mm, b.y_mm, b.z_mm)) for a, b in zip(poses, poses[1:]))
            cost = planned + 2.0 * lean * WRIST_LEAN_COST_MM_PER_DEG
            if cost >= max_cost or (best is not None and cost >= best[1][0]):
                continue
            if not _tool_poses_clear(rv, limits, middle, active, tool) or not _tool_poses_clear(rv, limits, _between_poses(rv, rio, poses), active, tool):
                continue
            ok, length, j_seq, end_q, _fail = _validate_polyline(
                dh, to_flange, limits, poses, start_joints, obstacles,
                gripper=gripper, held_obj=held_obj, ignore_ids=ignore_ids,
            )
            if ok and end_q is not None:
                label = f"손목을 {lean:.0f}° 기울여 우회" if lean > 0.0 else "로봇 받침을 돌아가는 경로"
                best = (lean, (cost, len(poses), "free_wrist", f"{label} ({len(poses)}점)", poses, j_seq, end_q))
    return None if best is None else best[1]


def plan_transit(
    dh: np.ndarray,
    to_flange: np.ndarray,
    limits,
    start_pose,
    end_pose,
    start_joints: list[float] | tuple[float, ...] | np.ndarray,
    obstacles: list[dict],
    *,
    gripper: dict,
    held_obj: dict | None = None,
    ignore_ids: set[str] | frozenset[str] = frozenset(),
    table_z_mm: float = 0.0,
    only_lean: tuple[float, float] | None = None,
) -> dict:
    """직선 이동을 검사하고, 장애물 충돌 시 상단 통과 -> 2D XY A* -> 3D 다층 A* 순으로 우회 경로를 찾는다."""
    _rv, rio = _robot_view_and_io()
    (x_lo, x_hi), (y_lo, y_hi), (z_lo, z_hi) = limits.workspace_mm
    z_min = max(limits.z_min_mm, z_lo)

    direct_chk = check_linear_segment(
        dh,
        to_flange,
        limits,
        start_pose,
        end_pose,
        start_joints,
        obstacles,
        gripper=gripper,
        held_obj=held_obj,
        ignore_obs_ids=ignore_ids,
    )
    if direct_chk["ok"]:
        return {
            "status": "clear",
            "collision": False,
            "colliding_obstacles": [],
            "collision_point": None,
            "warning": "",
            "detour_summary": "",
            "detour_type": None,
            "direct_waypoints": [start_pose, end_pose],
            "safe_waypoints": [start_pose, end_pose],
            "joints_seq": direct_chk["joints_seq"],
            "end_joints": direct_chk["end_joints"],
            "reason": "",
        }

    hit_ids = list(direct_chk["colliding_ids"])
    hit_pt = direct_chk["collision_point"]
    if not hit_ids:
        _len, gripper_r, held_r, _grip_d, protrude = _gripper_volumes(gripper, limits, held_obj)
        z_route = min(z_hi, max(z_min, start_pose.z_mm, end_pose.z_mm))
        free = _free_wrist_candidate(
            dh, to_flange, limits, start_pose, end_pose, start_joints, obstacles,
            [
                _around_base_poses(rio, limits, start_pose, end_pose, z_route),
                [rio.Pose(p.x_mm, p.y_mm, p.z_mm, end_pose.rotation_deg) for p in (start_pose, end_pose)],
            ],
            gripper=gripper, held_obj=held_obj, ignore_ids=ignore_ids,
            tool_r=max(gripper_r, held_r), protrude=protrude, only_lean=only_lean,
        )
        if free is not None:
            _length, _count, detour_type, detour_summary, safe_poses, j_seq, end_q = free
            return {
                "status": "detour_proposed",
                "collision": False,
                "colliding_obstacles": [],
                "collision_point": None,
                "warning": "",
                "detour_summary": detour_summary,
                "detour_type": detour_type,
                "direct_waypoints": [start_pose, end_pose],
                "safe_waypoints": safe_poses,
                "joints_seq": j_seq,
                "end_joints": end_q,
                "reason": "",
            }
        return {
            "status": "blocked",
            "collision": False,
            "colliding_obstacles": [],
            "collision_point": hit_pt,
            "warning": "",
            "detour_summary": "",
            "detour_type": None,
            "direct_waypoints": [start_pose, end_pose],
            "safe_waypoints": [],
            "joints_seq": [],
            "end_joints": None,
            "reason": direct_chk["reason"],
        }

    active_obs = [o for o in obstacles if o.get("enabled", True) and o["id"] not in ignore_ids]
    gripper_len, gripper_r, held_r, _grip_d, protrude = _gripper_volumes(gripper, limits, held_obj)
    tool_r = max(gripper_r, held_r)
    body_shape = _gripper_body_shape(gripper, limits)
    if body_shape is not None:
        tool_r = max(tool_r, body_shape[1])
    obs_by_id = {o["id"]: o for o in active_obs}
    warning = f"충돌 경고: 장애물 '{_obs_labels(hit_ids, active_obs)}'({', '.join(hit_ids)})과 간섭합니다."

    candidates: list[tuple[float, int, str, str, list, list[list[float]], list[float]]] = []
    last_reason = direct_chk["reason"]
    routes: list[list] = []

    # 후보 A: 상단 통과(Over-the-top)
    hit_tops = [
        float(obs_by_id[oid]["z_base_mm"]) + float(obs_by_id[oid]["height_mm"])
        for oid in hit_ids
        if oid in obs_by_id
    ]
    if hit_tops:
        z_over = max(hit_tops) + protrude + SAFETY_MARGIN_MM + OVER_CLEAR_EXTRA_MM
        if z_min <= z_over <= z_hi:
            rot = end_pose.rotation_deg
            over_poses = _dedup_poses([
                start_pose,
                rio.Pose(start_pose.x_mm, start_pose.y_mm, z_over, rot),
                rio.Pose(end_pose.x_mm, end_pose.y_mm, z_over, rot),
                end_pose,
            ])
            routes.append([rio.Pose(p.x_mm, p.y_mm, z_over, rot) for p in (start_pose, end_pose)])
            ok, length, j_seq, end_q, fail = _validate_polyline(
                dh, to_flange, limits, over_poses, start_joints, obstacles,
                gripper=gripper, held_obj=held_obj, ignore_ids=ignore_ids,
            )
            if ok and end_q is not None:
                candidates.append((
                    length, len(over_poses), "over",
                    f"장애물 위 통과 우회 (Z {z_over:.0f} mm, {len(over_poses)}점)",
                    over_poses, j_seq, end_q,
                ))
            elif fail is not None:
                last_reason = fail["reason"]

    # 후보 B: 작업 범위 XY 내부 2D A* + 시선 단순화 (상부 링크 간섭 시 +30 mm 팽창 최대 2회 재시도)
    xs = _grid_axis(x_lo, x_hi, GRID_STEP_MM)
    ys = _grid_axis(y_lo, y_hi, GRID_STEP_MM)
    z_cruise = max(z_min, min(z_hi, max(start_pose.z_mm, end_pose.z_mm)))
    start_ix = int(np.argmin(np.abs(xs - start_pose.x_mm)))
    start_iy = int(np.argmin(np.abs(ys - start_pose.y_mm)))
    goal_ix = int(np.argmin(np.abs(xs - end_pose.x_mm)))
    goal_iy = int(np.argmin(np.abs(ys - end_pose.y_mm)))

    extra_inflate: dict[str, float] = {}
    blocked_zones: list[tuple[float, float, float]] = []
    for _attempt in range(MAX_INFLATE_RETRIES + 1):
        occ = _xy_occupancy(xs, ys, z_cruise, active_obs, tool_r, protrude, gripper_len, extra_inflate, blocked_zones)
        grid_path = _astar_2d(occ, xs, ys, (start_iy, start_ix), (goal_iy, goal_ix))
        if grid_path is None:
            break
        raw_xy = [(float(xs[ix]), float(ys[iy])) for iy, ix in grid_path]
        raw_xy[0] = (start_pose.x_mm, start_pose.y_mm)
        raw_xy[-1] = (end_pose.x_mm, end_pose.y_mm)
        simp_xy = _string_pull_xy(raw_xy, z_cruise, active_obs, tool_r, protrude, gripper_len, extra_inflate, blocked_zones)
        rot = end_pose.rotation_deg
        xy_poses = _dedup_poses(
            [start_pose]
            + [rio.Pose(x, y, z_cruise, rot) for x, y in simp_xy]
            + [end_pose]
        )
        routes.append(xy_poses[1:-1])
        ok, length, j_seq, end_q, fail = _validate_polyline(
            dh, to_flange, limits, xy_poses, start_joints, obstacles,
            gripper=gripper, held_obj=held_obj, ignore_ids=ignore_ids,
        )
        if ok and end_q is not None:
            candidates.append((
                length, len(xy_poses), "xy_astar",
                f"수평 XY 우회 경로 (Z {z_cruise:.0f} mm, {len(xy_poses)}점)",
                xy_poses, j_seq, end_q,
            ))
            break
        if fail is not None:
            last_reason = fail["reason"]
            if fail["colliding_ids"]:
                for oid in fail["colliding_ids"]:
                    extra_inflate[oid] = extra_inflate.get(oid, 0.0) + INFLATE_RETRY_MM
            elif fail["collision_point"] is not None:
                px, py, _pz = fail["collision_point"]
                blocked_zones.append((float(px), float(py), INFLATE_RETRY_MM))
            else:
                break

    # 후보 C: 4개 높이 층 3D A* (상단 통과와 고정 Z XY 우회가 모두 막힌 경우)
    if not candidates:
        z_low = max(z_min + 20.0, float(table_z_mm) + 40.0)
        z_low = min(z_low, z_hi)
        travel = limits.travel_z_mm if limits.travel_z_mm is not None else 0.5 * (z_low + z_hi)
        travel = max(z_low, min(z_hi, float(travel)))
        if z_low < travel < z_hi:
            zs = np.array([z_low, travel, 0.5 * (travel + z_hi), z_hi], dtype=float)
        else:
            zs = np.linspace(z_low, z_hi, 4)
        occ_3d = np.stack([
            _xy_occupancy(xs, ys, float(z_val), active_obs, tool_r, protrude, gripper_len, {}, [])
            for z_val in zs
        ], axis=0)
        sk = int(np.argmin(np.abs(zs - start_pose.z_mm)))
        gk = int(np.argmin(np.abs(zs - end_pose.z_mm)))
        path_3d = _astar_3d(occ_3d, xs, ys, zs, (sk, start_iy, start_ix), (gk, goal_iy, goal_ix))
        if path_3d is not None:
            raw_xyz = [(float(xs[ix]), float(ys[iy]), float(zs[iz])) for iz, iy, ix in path_3d]
            raw_xyz[0] = (start_pose.x_mm, start_pose.y_mm, start_pose.z_mm)
            raw_xyz[-1] = (end_pose.x_mm, end_pose.y_mm, end_pose.z_mm)
            simp_xyz = _string_pull_3d(raw_xyz, active_obs, tool_r, protrude, gripper_len)
            rot = end_pose.rotation_deg
            poses_3d = _dedup_poses(
                [start_pose]
                + [rio.Pose(x, y, z, rot) for x, y, z in simp_xyz[1:-1]]
                + [end_pose]
            )
            routes.append(poses_3d[1:-1])
            ok, length, j_seq, end_q, fail = _validate_polyline(
                dh, to_flange, limits, poses_3d, start_joints, obstacles,
                gripper=gripper, held_obj=held_obj, ignore_ids=ignore_ids,
            )
            if ok and end_q is not None:
                candidates.append((
                    length, len(poses_3d), "3d_astar",
                    f"3D 다층 우회 경로 ({len(poses_3d)}점)",
                    poses_3d, j_seq, end_q,
                ))
            elif fail is not None:
                last_reason = fail["reason"]

    straight = [
        rio.Pose(*(a + (b - a) * frac for a, b in zip(
            (start_pose.x_mm, start_pose.y_mm, start_pose.z_mm), (end_pose.x_mm, end_pose.y_mm, end_pose.z_mm),
        )), end_pose.rotation_deg)
        for frac in (0.25, 0.75)
    ]
    free = _free_wrist_candidate(
        dh, to_flange, limits, start_pose, end_pose, start_joints, obstacles,
        [straight, *(route for route in routes if route)],
        gripper=gripper, held_obj=held_obj, ignore_ids=ignore_ids, tool_r=tool_r, protrude=protrude,
        max_cost=min((item[0] for item in candidates), default=math.inf), only_lean=only_lean,
    )
    if free is not None:
        candidates.append(free)

    if not candidates:
        return {
            "status": "blocked",
            "collision": True,
            "colliding_obstacles": hit_ids,
            "collision_point": hit_pt,
            "warning": warning,
            "detour_summary": "",
            "detour_type": None,
            "direct_waypoints": [start_pose, end_pose],
            "safe_waypoints": [],
            "joints_seq": [],
            "end_joints": None,
            "reason": f"{warning} 작업 범위 내 안전한 우회 경로를 찾지 못했습니다({last_reason}).",
        }

    candidates.sort(key=lambda item: (item[0], item[1]))
    _len, _cnt, detour_type, detour_summary, safe_poses, j_seq, end_q = candidates[0]
    return {
        "status": "detour_proposed",
        "collision": True,
        "colliding_obstacles": hit_ids,
        "collision_point": hit_pt,
        "warning": warning,
        "detour_summary": detour_summary,
        "detour_type": detour_type,
        "direct_waypoints": [start_pose, end_pose],
        "safe_waypoints": safe_poses,
        "joints_seq": j_seq,
        "end_joints": end_q,
        "reason": "",
    }


def _object_to_obstacle(obj: dict, table_z_mm: float = 0.0) -> dict:
    height = float(obj.get("height_mm", 40.0))
    z_top = float(obj.get("z_top_mm", table_z_mm + height))
    z_base = z_top - height
    long_mm = float(obj.get("long_mm", obj.get("size_mm", 40.0)))
    short_mm = float(obj.get("short_mm", long_mm))
    is_round = bool(obj.get("round", False))
    return {
        "id": str(obj["id"]),
        "source": "auto",
        "kind": "cylinder" if is_round else "box",
        "label": f"{obj.get('class', '물체')} {obj.get('no', obj['id'])}",
        "x_mm": float(obj["x_mm"]),
        "y_mm": float(obj["y_mm"]),
        "z_base_mm": z_base,
        "width_x_mm": max(long_mm, short_mm) if is_round else long_mm,
        "width_y_mm": max(long_mm, short_mm) if is_round else short_mm,
        "height_mm": height,
        "yaw_deg": float(obj.get("yaw_deg", 0.0)),
        "enabled": True,
    }


def _wp_dict(
    name: str,
    pose,
    speed_mm_s: float,
    *,
    gripper_action: str = "",
    step_index: int = 0,
    object_id: str | None = None,
    is_detour: bool = False,
) -> dict:
    return {
        "name": name,
        "x_mm": round(float(pose.x_mm), 2) + 0.0,
        "y_mm": round(float(pose.y_mm), 2) + 0.0,
        "z_mm": round(float(pose.z_mm), 2) + 0.0,
        "rx_deg": round(float(pose.rotation_deg[0]), 2) + 0.0,
        "ry_deg": round(float(pose.rotation_deg[1]), 2) + 0.0,
        "rz_deg": round(float(pose.rotation_deg[2]), 2) + 0.0,
        "speed_mm_s": round(float(speed_mm_s), 3) + 0.0,
        "gripper_action": gripper_action,
        "step_index": int(step_index),
        "object_id": object_id,
        "is_detour": bool(is_detour),
    }


def _compute_estimated_s(waypoints: list[dict]) -> float:
    total = 0.0
    for a, b in zip(waypoints, waypoints[1:]):
        dist = math.dist((a["x_mm"], a["y_mm"], a["z_mm"]), (b["x_mm"], b["y_mm"], b["z_mm"]))
        speed = max(1e-3, float(b["speed_mm_s"]))
        total += dist / speed
    return round(total, 1)


def _compute_detour_midpoint(safe_path: list[dict], status: str) -> list[float] | None:
    if status != "detour_proposed":
        return None
    detour_wps = [wp for wp in safe_path if wp.get("is_detour")]
    if not detour_wps:
        return None
    n = len(detour_wps)
    if n % 2 == 0:
        a, b = detour_wps[n // 2 - 1], detour_wps[n // 2]
        return [
            round(0.5 * (float(a["x_mm"]) + float(b["x_mm"])), 2),
            round(0.5 * (float(a["y_mm"]) + float(b["y_mm"])), 2),
            round(0.5 * (float(a["z_mm"]) + float(b["z_mm"])), 2),
        ]
    mid = detour_wps[n // 2]
    return [round(float(mid["x_mm"]), 2), round(float(mid["y_mm"]), 2), round(float(mid["z_mm"]), 2)]


def _capped_speed(limits, requested=None) -> float:
    cap = float(limits.speed_max_mm_s)
    if requested is None:
        return cap
    try:
        val = float(requested)
    except (TypeError, ValueError):
        return cap
    if not math.isfinite(val) or val <= 0.0:
        return cap
    return min(val, cap)


def _append_wp(target_list: list[dict], wp: dict) -> None:
    if target_list:
        prev = target_list[-1]
        same_pos = math.dist((prev["x_mm"], prev["y_mm"], prev["z_mm"]), (wp["x_mm"], wp["y_mm"], wp["z_mm"])) <= 0.5
        same_rot = (
            abs(prev["rx_deg"] - wp["rx_deg"]) <= 0.1
            and abs(prev["ry_deg"] - wp["ry_deg"]) <= 0.1
            and abs(prev["rz_deg"] - wp["rz_deg"]) <= 0.1
        )
        if same_pos and same_rot and prev["gripper_action"] == "" and wp["gripper_action"] == "":
            return
        if same_pos and same_rot and prev["gripper_action"] == "" and wp["gripper_action"] != "":
            target_list[-1] = wp
            return
    target_list.append(wp)


def _append_joints(target_list: list[list[float]], new_seq: list[list[float]]) -> None:
    if not new_seq:
        return
    if not target_list:
        target_list.extend(new_seq)
    else:
        target_list.extend(new_seq[1:])


def _blocked_response(
    reason: str,
    *,
    colliding_obstacles: list[str] | None = None,
    collision_point: list[float] | None = None,
    warning: str = "",
    direct_path: list[dict] | None = None,
    step_results: list[dict] | None = None,
) -> dict:
    hits = list(colliding_obstacles or [])
    return {
        "ok": False,
        "status": "blocked",
        "collision": bool(hits),
        "colliding_obstacles": hits,
        "collision_point": collision_point,
        "warning": warning or (reason if hits else ""),
        "detour_summary": "",
        "detour_type": None,
        "direct_path": list(direct_path or []),
        "safe_path": [],
        "path_joints": [],
        "detour_midpoint": None,
        "step_results": list(step_results or []),
        "estimated_s": 0.0,
        "token": None,
        "reason": reason,
    }


def _check_landing_footprint(obj: dict, place_x: float, place_y: float, landing_obs: dict) -> str:
    if landing_obs.get("model"):
        return f"STEP 물체 '{landing_obs.get('label') or landing_obs['id']}' 위에는 놓을 수 없습니다. 윗면이 평평한지 앱이 알 수 없습니다."
    raw_long = float(obj.get("long_mm", obj.get("size_mm", 40.0)))
    raw_short = float(obj.get("short_mm", raw_long))
    obj_long, obj_short = max(raw_long, raw_short), min(raw_long, raw_short)
    obs_wx = float(landing_obs["width_x_mm"])
    obs_wy = obs_wx if landing_obs.get("kind") == "cylinder" else float(landing_obs.get("width_y_mm", obs_wx))
    obs_short, obs_long = min(obs_wx, obs_wy), max(obs_wx, obs_wy)
    label = landing_obs.get("label") or landing_obs["id"]
    if obs_short + EPS < obj_short:
        return f"안착 면적 부족: 장애물 '{label}'의 윗면 짧은 변({obs_short:.0f} mm)이 물체 바닥 짧은 변({obj_short:.0f} mm)보다 작습니다."
    if obs_long + EPS < obj_long:
        return f"안착 면적 부족: 장애물 '{label}'의 윗면 긴 변({obs_long:.0f} mm)이 물체 바닥 긴 변({obj_long:.0f} mm)보다 작습니다."

    cx, cy, _zb, _zt, hx, hy, _hz, yaw_deg, kind = _obs_params(landing_obs)
    lx, ly = _to_local_xy(np.array([place_x - cx]), np.array([place_y - cy]), yaw_deg)
    ax, ay = float(lx[0]), float(ly[0])
    is_round = bool(obj.get("round", False))
    if is_round:
        half_r = 0.5 * obj_long
        if kind == "cylinder":
            if math.hypot(ax, ay) > hx - half_r + 1.0:
                return f"안착 면적 부족: 놓을 위치가 장애물 '{label}'의 윗면 가장자리를 벗어납니다."
        else:
            if abs(ax) > hx - half_r + 1.0 or abs(ay) > hy - half_r + 1.0:
                return f"안착 면적 부족: 놓을 위치가 장애물 '{label}'의 윗면 가장자리를 벗어납니다."
        return ""

    # 직사각형 물체: 장애물 로컬 좌표에서 회전을 반영한 네 모서리와 원형 윗면 반경 여유를 모두 확인한다.
    if kind == "cylinder" and math.hypot(ax, ay) > hx - 0.5 * obj_long + 1.0:
        return f"안착 면적 부족: 놓을 위치가 장애물 '{label}'의 윗면 가장자리를 벗어납니다."
    rel_rad = math.radians(float(obj.get("yaw_deg", 0.0)) - yaw_deg)
    cr, sr = math.cos(rel_rad), math.sin(rel_rad)
    hl, hs = 0.5 * obj_long, 0.5 * obj_short
    for sx, sy in ((-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)):
        px = ax + sx * hl * cr - sy * hs * sr
        py = ay + sx * hl * sr + sy * hs * cr
        if kind == "cylinder":
            if math.hypot(px, py) > hx + 1.0:
                return f"안착 면적 부족: 놓을 위치가 장애물 '{label}'의 윗면 가장자리를 벗어납니다."
        elif abs(px) > hx + 1.0 or abs(py) > hy + 1.0:
            return f"안착 면적 부족: 놓을 위치가 장애물 '{label}'의 윗면 가장자리를 벗어납니다."
    return ""


def _parse_rotation(raw: dict | None, fallback: tuple[float, float, float]) -> tuple[float, float, float]:
    if not raw:
        return fallback
    if "rotation_deg" in raw and isinstance(raw["rotation_deg"], (list, tuple)) and len(raw["rotation_deg"]) == 3:
        return tuple(float(v) for v in raw["rotation_deg"])
    if any(k in raw for k in ("rx_deg", "ry_deg", "rz_deg")):
        return (
            float(raw.get("rx_deg", fallback[0])),
            float(raw.get("ry_deg", fallback[1])),
            float(raw.get("rz_deg", fallback[2])),
        )
    return fallback


def _resolve_place(step: dict, table_z_mm: float) -> tuple[float, float, float, str | None]:
    place = step.get("place") if isinstance(step.get("place"), dict) else {}
    px = float(place.get("x_mm", step.get("place_x_mm", step.get("x_mm"))))
    py = float(place.get("y_mm", step.get("place_y_mm", step.get("y_mm"))))
    z_surface = float(place.get("z_surface_mm", place.get("z_mm", step.get("z_surface_mm", step.get("place_z_mm", table_z_mm)))))
    landing_id = place.get("landing_obstacle_id", step.get("landing_obstacle_id"))
    landing_id = str(landing_id) if landing_id else None
    return px, py, z_surface, landing_id


def _plan_pick_place_step(
    step: dict,
    step_index: int,
    *,
    rv,
    rio,
    gc,
    gio,
    dh: np.ndarray,
    to_flange: np.ndarray,
    limits,
    settings: dict,
    gripper: dict,
    current_pose,
    current_joints: list[float],
    objects: list[dict],
    obstacles: list[dict],
    table_z_mm: float,
) -> tuple[dict, object | None, list[float] | None, list[dict]]:
    obj_dict = step.get("object") if isinstance(step.get("object"), dict) else None
    obj_id = str(step.get("object_id") or (obj_dict.get("id") if obj_dict else "") or "")
    target_obj = obj_dict
    if obj_id:
        found = next((o for o in objects if str(o.get("id")) == obj_id), None)
        if found is not None:
            target_obj = found
    if target_obj is None:
        return {"ok": False, "reason": f"선택한 물체({obj_id or '미지정'})를 찾을 수 없습니다.", "object_id": obj_id or None}, None, None, objects
    target_id = str(target_obj["id"])

    try:
        place_x, place_y, z_surface, landing_obs_id = _resolve_place(step, table_z_mm)
    except (TypeError, ValueError):
        return {"ok": False, "reason": "놓을 위치 좌표가 올바르지 않습니다.", "object_id": target_id}, None, None, objects

    obj_h = float(target_obj.get("height_mm", 40.0))
    obj_z_top = float(target_obj.get("z_top_mm", table_z_mm + obj_h))
    obj_long = float(target_obj.get("long_mm", target_obj.get("size_mm", 40.0)))
    obj_short = float(target_obj.get("short_mm", obj_long))
    obj_cls = str(target_obj.get("class") or "물체")

    open_d = float(gripper.get("open_mm", gio.JAW_OPEN_DIAMETER_MM or 111.9))
    closed_d = float(gripper.get("closed_mm", gio.JAW_CLOSED_DIAMETER_MM or 35.0))
    jaw_len = gripper.get("jaw_length_mm", gio.JAW_LENGTH_MM)

    if obj_short <= closed_d or obj_long >= open_d:
        return {
            "ok": False,
            "reason": f"그리퍼 파지 폭({closed_d:.1f}~{open_d:.1f} mm)을 벗어나는 물체입니다(짧은 변 {obj_short:.1f}, 긴 변 {obj_long:.1f} mm).",
            "object_id": target_id,
        }, None, None, objects

    default_depth = settings.get("GRIP_DEPTH_MM")
    if default_depth is None:
        default_depth = gio.GRIP_DEPTH_MM if gio.GRIP_DEPTH_MM is not None else 17.0
    raw_depth = gio.grip_depth(obj_cls, default_depth)
    try:
        grip_depth_used = gc.checked_depth(raw_depth, obj_h, jaw_len, not limits.practice)
    except SystemExit as exc:
        return {"ok": False, "reason": str(exc), "object_id": target_id}, None, None, objects
    grip_depth_val = float(grip_depth_used or 0.0)

    active_obstacles = [dict(o) for o in obstacles if o.get("enabled", True)]
    if landing_obs_id is not None:
        landing_obs = next((o for o in active_obstacles if o["id"] == landing_obs_id), None)
        if landing_obs is None:
            return {"ok": False, "reason": f"놓을 장애물({landing_obs_id})을 찾을 수 없습니다.", "object_id": target_id}, None, None, objects
        z_surface = float(landing_obs["z_base_mm"]) + float(landing_obs["height_mm"])
        fp_err = _check_landing_footprint(target_obj, place_x, place_y, landing_obs)
        if fp_err:
            return {"ok": False, "reason": fp_err, "object_id": target_id}, None, None, objects

    # 비목표 물체들을 충돌 장애물로 합산한다.
    combined_obs = list(active_obstacles)
    existing_ids = {o["id"] for o in combined_obs}
    for obj in objects:
        oid = str(obj["id"])
        if oid == target_id or oid in existing_ids:
            continue
        combined_obs.append(_object_to_obstacle(obj, table_z_mm))

    z_hi = float(limits.workspace_mm[2][1])
    raw_travel = settings.get("SAFE_Z_MM")
    travel_z = float(raw_travel) if raw_travel is not None else (float(limits.travel_z_mm) if limits.travel_z_mm is not None else 140.0)

    pick_z = obj_z_top - grip_depth_val
    place_z = z_surface + obj_h - grip_depth_val
    pick_above_z = min(z_hi, max(travel_z, obj_z_top + CLEARANCE_MM))
    place_above_z = min(z_hi, max(travel_z, z_surface + obj_h + CLEARANCE_MM))

    rot = _parse_rotation(step, limits.tool_rotation_deg)
    speed = _capped_speed(limits, step.get("speed_mm_s"))

    pick_above_pose = rio.Pose(float(target_obj["x_mm"]), float(target_obj["y_mm"]), pick_above_z, rot)
    pick_pose = rio.Pose(float(target_obj["x_mm"]), float(target_obj["y_mm"]), pick_z, rot)
    place_above_pose = rio.Pose(place_x, place_y, place_above_z, rot)
    place_pose = rio.Pose(place_x, place_y, place_z, rot)

    for label, pose in (("집기 위", pick_above_pose), ("집기", pick_pose), ("놓기 위", place_above_pose), ("놓기", place_pose)):
        err = _check_pose_bounds(rio, limits, pose, speed)
        if err:
            return {"ok": False, "reason": f"{label} 위치 안전 범위 초과: {err}", "object_id": target_id}, None, None, objects

    obj_z_base = obj_z_top - obj_h
    support_obs_id = next(
        (
            obs["id"]
            for obs in active_obstacles
            if _point_inside_obs_xy(float(target_obj["x_mm"]), float(target_obj["y_mm"]), obs, tol_mm=1.0)
            and abs((float(obs["z_base_mm"]) + float(obs["height_mm"])) - obj_z_base) <= LANDING_Z_TOL_MM
        ),
        None,
    )

    jaw0_deg = rot[2] + float(gripper.get("jaw_offset_deg", 0.0))
    pick_ignore = {target_id}
    if support_obs_id is not None and pick_z >= obj_z_base - EPS:
        pick_ignore.add(support_obs_id)
    pick_jaw_err, pick_jaw_hits = _check_jaw_clearance_detail(
        (pick_pose.x_mm, pick_pose.y_mm), pick_z, jaw0_deg, gripper, combined_obs, ignore_ids=pick_ignore
    )
    if pick_jaw_err:
        return {
            "ok": False,
            "reason": f"집기 자리 턱 간섭: {pick_jaw_err}",
            "colliding_obstacles": pick_jaw_hits,
            "collision_point": [round(pick_pose.x_mm, 2), round(pick_pose.y_mm, 2), round(pick_z, 2)],
            "object_id": target_id,
        }, None, None, objects

    place_ignore = {target_id}
    if landing_obs_id is not None and place_z >= z_surface - EPS:
        place_ignore.add(landing_obs_id)
    place_jaw_err, place_jaw_hits = _check_jaw_clearance_detail(
        (place_x, place_y), place_z, jaw0_deg, gripper, combined_obs, ignore_ids=place_ignore
    )
    if place_jaw_err:
        return {
            "ok": False,
            "reason": f"놓기 자리 턱 간섭: {place_jaw_err}",
            "colliding_obstacles": place_jaw_hits,
            "collision_point": [round(place_x, 2), round(place_y, 2), round(place_z, 2)],
            "object_id": target_id,
        }, None, None, objects

    via_poses = []
    for raw_via in step.get("via_points") or []:
        try:
            vx, vy, vz = float(raw_via["x_mm"]), float(raw_via["y_mm"]), float(raw_via["z_mm"])
        except (KeyError, TypeError, ValueError):
            return {"ok": False, "reason": "중간 경유점 좌표가 올바르지 않습니다.", "object_id": target_id}, None, None, objects
        vp = rio.Pose(vx, vy, vz, _parse_rotation(raw_via, rot))
        err = _check_pose_bounds(rio, limits, vp, speed)
        if err:
            return {"ok": False, "reason": f"경유점 범위 초과: {err}", "object_id": target_id}, None, None, objects
        via_poses.append(vp)

    held_obj = {**target_obj, "grip_depth_mm": grip_depth_val}

    direct_path: list[dict] = []
    safe_path: list[dict] = []
    path_joints: list[list[float]] = []
    colliding_obs: list[str] = []
    collision_pt: list[float] | None = None
    warnings: list[str] = []
    detour_summaries: list[str] = []
    detour_type: str | None = None
    has_detour = False

    def record_transit(tr: dict, label_prefix: str) -> None:
        nonlocal collision_pt, detour_type, has_detour
        for oid in tr["colliding_obstacles"]:
            if oid not in colliding_obs:
                colliding_obs.append(oid)
        if collision_pt is None and tr["collision_point"] is not None:
            collision_pt = tr["collision_point"]
        if tr["warning"]:
            warnings.append(tr["warning"])
        if tr["status"] == "detour_proposed":
            has_detour = True
            if detour_type is None:
                detour_type = tr["detour_type"]
            if tr["detour_summary"]:
                detour_summaries.append(tr["detour_summary"])
        for i, p in enumerate(tr["direct_waypoints"]):
            _append_wp(direct_path, _wp_dict(f"{label_prefix}" if i == len(tr["direct_waypoints"]) - 1 else f"{label_prefix} 시작", p, speed, step_index=step_index, object_id=target_id))
        for i, p in enumerate(tr["safe_waypoints"]):
            is_det = tr["status"] == "detour_proposed" and 0 < i < len(tr["safe_waypoints"]) - 1
            lbl = f"{label_prefix} 우회 {i}" if is_det else (label_prefix if i == len(tr["safe_waypoints"]) - 1 else f"{label_prefix} 시작")
            _append_wp(safe_path, _wp_dict(lbl, p, speed, step_index=step_index, object_id=target_id, is_detour=is_det))
        _append_joints(path_joints, tr["joints_seq"])

    cur_pose = current_pose
    cur_q = list(current_joints)

    # 1) 현재 -> 집기 위
    tr1 = plan_transit(
        dh, to_flange, limits, cur_pose, pick_above_pose, cur_q, combined_obs,
        gripper=gripper, held_obj=None, ignore_ids={target_id}, table_z_mm=table_z_mm,
    )
    if tr1["status"] == "blocked":
        return {"ok": False, "reason": tr1["reason"], "colliding_obstacles": tr1["colliding_obstacles"], "collision_point": tr1["collision_point"], "warning": tr1["warning"], "object_id": target_id}, None, None, objects
    record_transit(tr1, "집기 위")
    cur_q = tr1["end_joints"]

    # 2) 집기 위 -> 집기 (수직 하강, 닫기)
    chk_down = check_linear_segment(
        dh, to_flange, limits, pick_above_pose, pick_pose, cur_q, combined_obs,
        gripper=gripper, held_obj=None, ignore_obs_ids={target_id},
        landing_obs_id=support_obs_id, landing_z_mm=obj_z_base if support_obs_id is not None else None,
    )
    if not chk_down["ok"]:
        return {"ok": False, "reason": f"집기 수직 하강 실패: {chk_down['reason']}", "colliding_obstacles": chk_down["colliding_ids"], "collision_point": chk_down["collision_point"], "object_id": target_id}, None, None, objects
    wp_pick = _wp_dict("집기(닫기)", pick_pose, speed, gripper_action="close", step_index=step_index, object_id=target_id)
    _append_wp(direct_path, wp_pick)
    _append_wp(safe_path, wp_pick)
    _append_joints(path_joints, chk_down["joints_seq"])
    cur_q = chk_down["end_joints"]

    # 3) 집기 -> 집기 위 (수직 상승, 파지 중)
    chk_up = check_linear_segment(
        dh, to_flange, limits, pick_pose, pick_above_pose, cur_q, combined_obs,
        gripper=gripper, held_obj=held_obj, ignore_obs_ids={target_id},
        landing_obs_id=support_obs_id, landing_z_mm=obj_z_base if support_obs_id is not None else None,
    )
    if not chk_up["ok"]:
        return {"ok": False, "reason": f"집기 수직 상승 실패: {chk_up['reason']}", "colliding_obstacles": chk_up["colliding_ids"], "collision_point": chk_up["collision_point"], "object_id": target_id}, None, None, objects
    wp_pick_up = _wp_dict("집기 후 상승", pick_above_pose, speed, step_index=step_index, object_id=target_id)
    _append_wp(direct_path, wp_pick_up)
    _append_wp(safe_path, wp_pick_up)
    _append_joints(path_joints, chk_up["joints_seq"])
    cur_q = chk_up["end_joints"]

    # 4) 집기 위 -> [경유점...] -> 놓기 위 (파지 중)
    chain = [pick_above_pose, *via_poses, place_above_pose]
    for idx_seg, (p0, p1) in enumerate(zip(chain, chain[1:])):
        lbl = "놓기 위" if idx_seg == len(chain) - 2 else f"경유점 {idx_seg + 1}"
        tr = plan_transit(
            dh, to_flange, limits, p0, p1, cur_q, combined_obs,
            gripper=gripper, held_obj=held_obj, ignore_ids={target_id}, table_z_mm=table_z_mm,
        )
        if tr["status"] == "blocked":
            return {"ok": False, "reason": tr["reason"], "colliding_obstacles": tr["colliding_obstacles"], "collision_point": tr["collision_point"], "warning": tr["warning"], "object_id": target_id}, None, None, objects
        record_transit(tr, lbl)
        cur_q = tr["end_joints"]

    # 5) 놓기 위 -> 놓기 (수직 하강, 열기)
    chk_place = check_linear_segment(
        dh, to_flange, limits, place_above_pose, place_pose, cur_q, combined_obs,
        gripper=gripper, held_obj=held_obj, ignore_obs_ids={target_id},
        landing_obs_id=landing_obs_id, landing_z_mm=z_surface,
    )
    if not chk_place["ok"]:
        return {"ok": False, "reason": f"놓기 수직 하강 실패: {chk_place['reason']}", "colliding_obstacles": chk_place["colliding_ids"], "collision_point": chk_place["collision_point"], "object_id": target_id}, None, None, objects
    wp_place = _wp_dict("놓기(열기)", place_pose, speed, gripper_action="open", step_index=step_index, object_id=target_id)
    _append_wp(direct_path, wp_place)
    _append_wp(safe_path, wp_place)
    _append_joints(path_joints, chk_place["joints_seq"])
    cur_q = chk_place["end_joints"]

    # 6) 놓기 -> 놓기 위 (수직 이탈, 빈 그리퍼)
    chk_retreat = check_linear_segment(
        dh, to_flange, limits, place_pose, place_above_pose, cur_q, combined_obs,
        gripper=gripper, held_obj=None, ignore_obs_ids={target_id},
        landing_obs_id=landing_obs_id, landing_z_mm=z_surface,
    )
    if not chk_retreat["ok"]:
        return {"ok": False, "reason": f"놓기 후 수직 이탈 실패: {chk_retreat['reason']}", "colliding_obstacles": chk_retreat["colliding_ids"], "collision_point": chk_retreat["collision_point"], "object_id": target_id}, None, None, objects
    wp_retreat = _wp_dict("놓기 후 상승", place_above_pose, speed, step_index=step_index, object_id=target_id)
    _append_wp(direct_path, wp_retreat)
    _append_wp(safe_path, wp_retreat)
    _append_joints(path_joints, chk_retreat["joints_seq"])
    cur_q = chk_retreat["end_joints"]

    # 매크로 연쇄를 위해 옮겨진 물체의 위치를 목적지로 갱신한다.
    next_objects = []
    found_in_list = False
    for obj in objects:
        if str(obj["id"]) == target_id:
            found_in_list = True
            next_objects.append({
                **obj,
                "x_mm": round(place_x, 2),
                "y_mm": round(place_y, 2),
                "z_top_mm": round(z_surface + obj_h, 2),
            })
        else:
            next_objects.append(dict(obj))
    if not found_in_list:
        next_objects.append({
            **target_obj,
            "id": target_id,
            "x_mm": round(place_x, 2),
            "y_mm": round(place_y, 2),
            "z_top_mm": round(z_surface + obj_h, 2),
        })

    step_status = "detour_proposed" if has_detour else "clear"
    step_out = {
        "ok": True,
        "step_index": step_index,
        "action": "pick_place",
        "object_id": target_id,
        "status": step_status,
        "collision": has_detour,
        "colliding_obstacles": colliding_obs,
        "collision_point": collision_pt,
        "warning": " / ".join(dict.fromkeys(warnings)),
        "detour_summary": " · ".join(dict.fromkeys(detour_summaries)),
        "detour_type": detour_type,
        "direct_path": direct_path,
        "safe_path": safe_path,
        "path_joints": path_joints,
        "pick_z_mm": round(pick_z, 2),
        "place_x_mm": round(place_x, 2) + 0.0,
        "place_y_mm": round(place_y, 2) + 0.0,
        "place_z_mm": round(place_z, 2),
        "z_surface_mm": round(z_surface, 2),
        "landing_obstacle_id": landing_obs_id,
        "reason": "",
    }
    return step_out, place_above_pose, cur_q, next_objects


def _plan_move_step(
    step: dict,
    step_index: int,
    *,
    rv,
    rio,
    dh: np.ndarray,
    to_flange: np.ndarray,
    limits,
    gripper: dict,
    current_pose,
    current_joints: list[float],
    objects: list[dict],
    obstacles: list[dict],
    table_z_mm: float,
    action: str,
) -> tuple[dict, object | None, list[float] | None]:
    speed = _capped_speed(limits, step.get("speed_mm_s"))
    if action == "home":
        if limits.home_joints_deg is None:
            return {"ok": False, "reason": "robot.json에 홈 포즈가 정의되어 있지 않습니다.", "object_id": None}, None, None
        home_q = np.asarray(limits.home_joints_deg, dtype=float)
        home_tip_mat = rv.link_frames(dh, home_q)[6] @ np.linalg.inv(to_flange)
        xyz_rot = rv.matrix_pose(home_tip_mat)
        z_hi = float(limits.workspace_mm[2][1])
        z_lo = max(float(limits.z_min_mm), float(limits.workspace_mm[2][0]))
        target_pose = rio.Pose(
            float(xyz_rot[0]),
            float(xyz_rot[1]),
            max(z_lo, min(z_hi, float(xyz_rot[2]))),
            tuple(float(v) for v in xyz_rot[3:6]),
        )
        grip_act = str(step.get("gripper_action") or "")
        dest_label = "홈 포즈"
    else:
        tgt = step.get("target") if isinstance(step.get("target"), dict) else step
        try:
            tx, ty, tz = float(tgt["x_mm"]), float(tgt["y_mm"]), float(tgt["z_mm"])
        except (KeyError, TypeError, ValueError):
            return {"ok": False, "reason": "이동 목표 좌표가 올바르지 않습니다.", "object_id": None}, None, None
        rot = _parse_rotation(tgt, limits.tool_rotation_deg)
        target_pose = rio.Pose(tx, ty, tz, rot)
        grip_act = str(step.get("gripper_action") or tgt.get("gripper_action") or "")
        dest_label = "목표 이동"

    if grip_act not in ("", "open", "close"):
        grip_act = ""

    err = _check_pose_bounds(rio, limits, target_pose, speed)
    if err:
        return {"ok": False, "reason": f"목표 위치 안전 범위 초과: {err}", "object_id": None}, None, None

    active_obs = [dict(o) for o in obstacles if o.get("enabled", True)]
    existing_ids = {o["id"] for o in active_obs}
    held_obj = step.get("held_obj") if isinstance(step.get("held_obj"), dict) else None
    held_id = str(held_obj.get("id")) if held_obj and held_obj.get("id") else None
    for obj in objects:
        oid = str(obj["id"])
        if oid == held_id or oid in existing_ids:
            continue
        active_obs.append(_object_to_obstacle(obj, table_z_mm))

    via_poses = []
    for raw_via in step.get("via_points") or []:
        try:
            vx, vy, vz = float(raw_via["x_mm"]), float(raw_via["y_mm"]), float(raw_via["z_mm"])
        except (KeyError, TypeError, ValueError):
            return {"ok": False, "reason": "중간 경유점 좌표가 올바르지 않습니다.", "object_id": None}, None, None
        vp = rio.Pose(vx, vy, vz, _parse_rotation(raw_via, target_pose.rotation_deg))
        verr = _check_pose_bounds(rio, limits, vp, speed)
        if verr:
            return {"ok": False, "reason": f"경유점 범위 초과: {verr}", "object_id": None}, None, None
        via_poses.append(vp)

    chain = [current_pose, *via_poses, target_pose]
    direct_path: list[dict] = []
    safe_path: list[dict] = []
    path_joints: list[list[float]] = []
    colliding_obs: list[str] = []
    collision_pt: list[float] | None = None
    warnings: list[str] = []
    detour_summaries: list[str] = []
    detour_type: str | None = None
    has_detour = False
    cur_q = list(current_joints)

    for idx_seg in range(len(chain) - 1):
        p0, p1 = chain[idx_seg], chain[idx_seg + 1]
        is_last = idx_seg == len(chain) - 2
        lbl = dest_label if is_last else f"경유점 {idx_seg + 1}"
        tr = plan_transit(
            dh, to_flange, limits, p0, p1, cur_q, active_obs,
            gripper=gripper, held_obj=held_obj, table_z_mm=table_z_mm,
        )
        if tr["status"] == "blocked" and action != "home" and not (is_last and grip_act):
            _length, gripper_r, held_r, _grip_d, protrude = _gripper_volumes(gripper, limits, held_obj)
            for lean, heading in [(a, b) for a in WRIST_LEAN_DEG for b in WRIST_LEAN_HEADINGS_DEG]:
                if p1.z_mm < _lean_min_z(limits, max(gripper_r, held_r), protrude, lean):
                    break
                leaned = _lean_pose(rv, rio, p1, lean, heading)
                if not _tool_poses_clear(rv, limits, [leaned], active_obs, _tool_cylinders(gripper, limits, held_obj)):
                    continue
                retry = plan_transit(
                    dh, to_flange, limits, p0, leaned, cur_q, active_obs,
                    gripper=gripper, held_obj=held_obj, table_z_mm=table_z_mm, only_lean=(lean, heading),
                )
                if retry["status"] != "blocked":
                    tr = retry
                    p1 = chain[idx_seg + 1] = leaned
                    break
        if tr["status"] == "blocked":
            return {"ok": False, "reason": tr["reason"], "colliding_obstacles": tr["colliding_obstacles"], "collision_point": tr["collision_point"], "warning": tr["warning"], "object_id": None}, None, None
        for oid in tr["colliding_obstacles"]:
            if oid not in colliding_obs:
                colliding_obs.append(oid)
        if collision_pt is None and tr["collision_point"] is not None:
            collision_pt = tr["collision_point"]
        if tr["warning"]:
            warnings.append(tr["warning"])
        if tr["status"] == "detour_proposed":
            has_detour = True
            if detour_type is None:
                detour_type = tr["detour_type"]
            if tr["detour_summary"]:
                detour_summaries.append(tr["detour_summary"])
        for i, p in enumerate(tr["direct_waypoints"]):
            act = grip_act if (is_last and i == len(tr["direct_waypoints"]) - 1) else ""
            _append_wp(direct_path, _wp_dict(lbl if i == len(tr["direct_waypoints"]) - 1 else "시작", p, speed, gripper_action=act, step_index=step_index))
        for i, p in enumerate(tr["safe_waypoints"]):
            is_det = tr["status"] == "detour_proposed" and 0 < i < len(tr["safe_waypoints"]) - 1
            act = grip_act if (is_last and i == len(tr["safe_waypoints"]) - 1) else ""
            wlbl = f"{lbl} 우회 {i}" if is_det else (lbl if i == len(tr["safe_waypoints"]) - 1 else "시작")
            _append_wp(safe_path, _wp_dict(wlbl, p, speed, gripper_action=act, step_index=step_index, is_detour=is_det))
        _append_joints(path_joints, tr["joints_seq"])
        cur_q = tr["end_joints"]

    step_status = "detour_proposed" if has_detour else "clear"
    step_out = {
        "ok": True,
        "step_index": step_index,
        "action": action,
        "object_id": None,
        "status": step_status,
        "collision": bool(colliding_obs),
        "colliding_obstacles": colliding_obs,
        "collision_point": collision_pt,
        "warning": " / ".join(dict.fromkeys(warnings)),
        "detour_summary": " · ".join(dict.fromkeys(detour_summaries)),
        "detour_type": detour_type,
        "direct_path": direct_path,
        "safe_path": safe_path,
        "path_joints": path_joints,
        "reason": "",
    }
    return step_out, chain[-1], cur_q


class PlanVault:
    """스레드 안전 일회용 실행 토큰 저장소."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._records: dict[str, dict] = {}

    def issue(self, plan_record: dict) -> str:
        token = secrets.token_hex(8)
        with self._lock:
            self._records[token] = dict(plan_record)
        return token

    def peek(self, token: str) -> dict | None:
        if not token or not isinstance(token, str):
            return None
        with self._lock:
            rec = self._records.get(token)
            return dict(rec) if rec is not None else None

    def consume(self, token: str) -> dict | None:
        if not token or not isinstance(token, str):
            return None
        with self._lock:
            rec = self._records.pop(token, None)
            return dict(rec) if rec is not None else None

    def invalidate_all(self) -> None:
        with self._lock:
            self._records.clear()


def _aggregate_and_issue(req: dict, step_outs: list[dict], vault: PlanVault) -> dict:
    direct_path: list[dict] = []
    safe_path: list[dict] = []
    path_joints: list[list[float]] = []
    colliding_obs: list[str] = []
    collision_pt: list[float] | None = None
    warnings: list[str] = []
    detour_summaries: list[str] = []
    detour_type: str | None = None
    has_detour = False
    compact_steps: list[dict] = []

    for sr in step_outs:
        direct_path.extend(sr["direct_path"])
        safe_path.extend(sr["safe_path"])
        _append_joints(path_joints, sr["path_joints"])
        for oid in sr["colliding_obstacles"]:
            if oid not in colliding_obs:
                colliding_obs.append(oid)
        if collision_pt is None and sr["collision_point"] is not None:
            collision_pt = sr["collision_point"]
        if sr["warning"]:
            warnings.append(sr["warning"])
        if sr["detour_summary"]:
            detour_summaries.append(sr["detour_summary"])
        if sr["detour_type"] and detour_type is None:
            detour_type = sr["detour_type"]
        if sr["status"] == "detour_proposed":
            has_detour = True
        compact_steps.append({
            k: v for k, v in sr.items()
            if k not in ("direct_path", "safe_path", "path_joints")
        })

    status = "detour_proposed" if has_detour else "clear"
    estimated_s = _compute_estimated_s(safe_path)
    detour_midpoint = _compute_detour_midpoint(safe_path, status)
    record = {
        "req": dict(req),
        "status": status,
        "safe_path": safe_path,
        "direct_path": direct_path,
        "path_joints": path_joints,
        "step_results": compact_steps,
        "detour_type": detour_type,
        "colliding_obstacles": colliding_obs,
        "estimated_s": estimated_s,
    }
    token = vault.issue(record) if safe_path else None
    return {
        "ok": True,
        "status": status,
        "collision": has_detour,
        "colliding_obstacles": colliding_obs,
        "collision_point": collision_pt,
        "warning": " / ".join(dict.fromkeys(warnings)),
        "detour_summary": " · ".join(dict.fromkeys(detour_summaries)),
        "detour_type": detour_type,
        "direct_path": direct_path,
        "safe_path": safe_path,
        "path_joints": path_joints,
        "detour_midpoint": detour_midpoint,
        "step_results": compact_steps,
        "estimated_s": estimated_s,
        "token": token,
        "reason": "",
    }


def find_free_drop_slot(
    target_obj: dict,
    pref_x: float,
    pref_y: float,
    z_surface: float,
    landing_obs_id: str | None,
    objects: list[dict],
    obstacles: list[dict],
    *,
    root: Path | None = None,
    gripper: dict,
    limits,
    table_z_mm: float = 0.0,
    rot: tuple[float, float, float] | None = None,
    used_drop_slots: list[tuple[float, float]] | tuple[tuple[float, float], ...] = (),
    grip_depth_mm: float | None = None,
) -> tuple[tuple[float, float] | None, str]:
    """목적지 (pref_x, pref_y)가 기존 물체·장애물로 차 있으면 작업 범위 내 인접 빈 적재 자리를 탐색한다."""
    target_id = str(target_obj.get("id") or "")
    obj_h = float(target_obj.get("height_mm", 40.0))
    obj_long = float(target_obj.get("long_mm", target_obj.get("size_mm", 40.0)))
    obj_short = float(target_obj.get("short_mm", obj_long))
    obj_r = 0.5 * max(obj_long, obj_short)

    if grip_depth_mm is None:
        try:
            _rv, _rio, gc, gio, pe = _load_deps(CODE_ROOT if root is None else Path(root))
            try:
                settings = pe.read_settings(CODE_ROOT if root is None else Path(root))
            except SystemExit:
                settings = {}
            default_depth = settings.get("GRIP_DEPTH_MM")
            if default_depth is None:
                default_depth = gio.GRIP_DEPTH_MM if gio.GRIP_DEPTH_MM is not None else 17.0
            raw_depth = gio.grip_depth(str(target_obj.get("class") or "물체"), default_depth)
            jaw_len_cfg = gripper.get("jaw_length_mm", gio.JAW_LENGTH_MM)
            grip_depth_val = float(gc.checked_depth(raw_depth, obj_h, jaw_len_cfg, not limits.practice) or 0.0)
        except Exception:
            grip_depth_val = 17.0
    else:
        grip_depth_val = float(grip_depth_mm)

    open_d = float(gripper.get("open_mm", 111.9))
    thick = float(gripper.get("thick_mm", 8.0))
    gripper_len = float(gripper.get("length_mm", getattr(limits, "tool_offset_mm", 172.0)))
    gripper_clear = 0.5 * open_d + thick + SAFETY_MARGIN_MM
    min_spacing = gripper_clear + obj_r
    protrude = max(0.0, obj_h - grip_depth_val)

    active_obs = [dict(o) for o in obstacles if o.get("enabled", True)]
    landing_obs = None
    if landing_obs_id is not None:
        landing_obs = next((o for o in active_obs if o["id"] == landing_obs_id), None)
        if landing_obs is None:
            return None, f"놓을 장애물({landing_obs_id})을 찾을 수 없습니다."
        z_surface = float(landing_obs["z_base_mm"]) + float(landing_obs["height_mm"])

    place_z = z_surface + obj_h - grip_depth_val
    (x_lo, x_hi), (y_lo, y_hi), (z_lo, z_hi) = limits.workspace_mm
    if place_z < max(float(limits.z_min_mm), float(z_lo)) - EPS or place_z > float(z_hi) + EPS:
        return None, f"놓기 높이(Z {place_z:.1f} mm)가 작업 범위를 벗어납니다."

    use_rot = limits.tool_rotation_deg if rot is None else rot
    jaw0_deg = float(use_rot[2]) + float(gripper.get("jaw_offset_deg", 0.0))

    combined_obs = list(active_obs)
    existing_ids = {o["id"] for o in combined_obs}
    other_objs: list[tuple[float, float, float]] = []
    for obj in objects:
        oid = str(obj.get("id") or "")
        if oid == target_id:
            continue
        other_r = 0.5 * max(
            float(obj.get("long_mm", obj.get("size_mm", 40.0))),
            float(obj.get("short_mm", obj.get("size_mm", 40.0))),
        )
        other_objs.append((float(obj["x_mm"]), float(obj["y_mm"]), other_r))
        if oid not in existing_ids:
            combined_obs.append(_object_to_obstacle(obj, table_z_mm))

    place_ignore = {target_id}
    if landing_obs_id is not None and place_z >= z_surface - EPS:
        place_ignore.add(landing_obs_id)

    blocking_obs = [
        o for o in active_obs
        if o["id"] != landing_obs_id
        and float(o["z_base_mm"]) + float(o["height_mm"]) > place_z - protrude - EPS
        and float(o["z_base_mm"]) < place_z + gripper_len + SAFETY_MARGIN_MM
    ]

    def slot_is_free(cx: float, cy: float) -> bool:
        if not (x_lo - EPS <= cx <= x_hi + EPS and y_lo - EPS <= cy <= y_hi + EPS):
            return False
        if landing_obs is not None and _check_landing_footprint(target_obj, cx, cy, landing_obs):
            return False
        for sx, sy in used_drop_slots:
            if math.hypot(cx - float(sx), cy - float(sy)) < min_spacing - EPS:
                return False
        for ox, oy, other_r in other_objs:
            if math.hypot(cx - ox, cy - oy) < gripper_clear + max(obj_r, other_r) - EPS:
                return False
        if blocking_obs:
            pt = np.array([[cx, cy]], dtype=float)
            for obs in blocking_obs:
                if float(_obs_xy_distances(pt, obs)[0]) < gripper_clear - EPS:
                    return False
        if check_jaw_clearance((cx, cy), place_z, jaw0_deg, gripper, combined_obs, ignore_ids=place_ignore):
            return False
        return True

    if slot_is_free(float(pref_x), float(pref_y)):
        return (round(float(pref_x), 2) + 0.0, round(float(pref_y), 2) + 0.0), ""

    step = math.ceil(min_spacing) + 1.0
    if landing_obs is not None:
        max_span = max(float(landing_obs["width_x_mm"]), float(landing_obs.get("width_y_mm", landing_obs["width_x_mm"])))
    else:
        max_span = max(x_hi - x_lo, y_hi - y_lo)
    max_ring = max(1, int(math.ceil(max_span / step)))
    offsets = [
        (ix, iy)
        for ix in range(-max_ring, max_ring + 1)
        for iy in range(-max_ring, max_ring + 1)
        if not (ix == 0 and iy == 0)
    ]
    offsets.sort(key=lambda pair: (pair[0] * pair[0] + pair[1] * pair[1], abs(pair[1]), abs(pair[0])))

    for ix, iy in offsets:
        cx = round(float(pref_x) + ix * step, 2) + 0.0
        cy = round(float(pref_y) + iy * step, 2) + 0.0
        if slot_is_free(cx, cy):
            return (cx, cy), ""

    return None, (
        f"목적지 ({pref_x:.0f}, {pref_y:.0f} mm) 주변 작업 범위 내에 기존 물체·장애물과 겹치지 않는 "
        f"빈 적재 공간(간격 {min_spacing:.0f} mm 이상)이 없습니다."
    )


def plan_request(
    req: dict,
    *,
    root: Path,
    limits,
    gripper: dict,
    current_pose,
    current_joints: list[float] | tuple[float, ...],
    objects: list[dict],
    obstacles: list[dict],
    table_z_mm: float,
    vault: PlanVault,
) -> dict:
    """단일 동작(pick_place/direct_move/home) 및 매크로(fixed_sequence/auto_remaining) 경로를 계획하고 토큰을 발급한다."""
    if not isinstance(req, dict):
        return _blocked_response("요청 형식이 올바르지 않습니다.")
    rv, rio, gc, gio, pe = _load_deps(Path(root))
    dh = rv.load_dh()
    to_flange, _ = pe._flange_from_tip(rv, dh, not limits.practice, limits)
    try:
        settings = pe.read_settings(Path(root))
    except SystemExit:
        settings = {}

    action = str(req.get("action") or "pick_place")
    cur_pose = current_pose
    cur_joints = [float(v) for v in current_joints]
    sim_objects = [dict(o) for o in objects]
    sim_obstacles = [dict(o) for o in obstacles]

    if action == "pick_place":
        step_out, _end_p, _end_q, _ = _plan_pick_place_step(
            req, 0, rv=rv, rio=rio, gc=gc, gio=gio, dh=dh, to_flange=to_flange,
            limits=limits, settings=settings, gripper=gripper,
            current_pose=cur_pose, current_joints=cur_joints,
            objects=sim_objects, obstacles=sim_obstacles, table_z_mm=table_z_mm,
        )
        if not step_out["ok"]:
            return _blocked_response(
                step_out["reason"],
                colliding_obstacles=step_out.get("colliding_obstacles"),
                collision_point=step_out.get("collision_point"),
                warning=step_out.get("warning", ""),
                step_results=[step_out],
            )
        return _aggregate_and_issue(req, [step_out], vault)

    if action in ("direct_move", "home"):
        step_out, _end_p, _end_q = _plan_move_step(
            req, 0, rv=rv, rio=rio, dh=dh, to_flange=to_flange,
            limits=limits, gripper=gripper,
            current_pose=cur_pose, current_joints=cur_joints,
            objects=sim_objects, obstacles=sim_obstacles, table_z_mm=table_z_mm,
            action=action,
        )
        if not step_out["ok"]:
            return _blocked_response(
                step_out["reason"],
                colliding_obstacles=step_out.get("colliding_obstacles"),
                collision_point=step_out.get("collision_point"),
                warning=step_out.get("warning", ""),
                step_results=[step_out],
            )
        return _aggregate_and_issue(req, [step_out], vault)

    if action == "macro":
        loop_mode = str(req.get("loop_mode") or "fixed_sequence")
        if loop_mode == "auto_remaining":
            try:
                px, py, z_surface, landing_id = _resolve_place(req, table_z_mm)
            except (TypeError, ValueError):
                return _blocked_response("자동 감지 루프의 목적지 좌표가 올바르지 않습니다.")
            remaining = [
                o for o in sim_objects
                if math.hypot(float(o["x_mm"]) - px, float(o["y_mm"]) - py) > AUTO_REMAINING_RADIUS_MM
            ]
            if not remaining:
                return {
                    "ok": True,
                    "status": "clear",
                    "collision": False,
                    "colliding_obstacles": [],
                    "collision_point": None,
                    "warning": "",
                    "detour_summary": "",
                    "detour_type": None,
                    "direct_path": [],
                    "safe_path": [],
                    "path_joints": [],
                    "detour_midpoint": None,
                    "step_results": [],
                    "estimated_s": 0.0,
                    "token": None,
                    "reason": "남은 물체가 없습니다.",
                }
            remaining.sort(key=lambda o: (math.hypot(float(o["x_mm"]), float(o["y_mm"])), float(o["x_mm"]), float(o["y_mm"])))
            first_obj = remaining[0]
            slot_x, slot_y = px, py
            if req.get("auto_offset_place", False):
                free_slot, slot_err = find_free_drop_slot(
                    first_obj, px, py, z_surface, landing_id, sim_objects, sim_obstacles,
                    root=Path(root), gripper=gripper, limits=limits, table_z_mm=table_z_mm,
                    rot=_parse_rotation(req, limits.tool_rotation_deg),
                    used_drop_slots=req.get("used_drop_slots") or (),
                )
                if free_slot is None:
                    return _blocked_response(slot_err)
                slot_x, slot_y = free_slot
            preview_step = {
                "action": "pick_place",
                "object_id": str(first_obj["id"]),
                "object": first_obj,
                "place": {"x_mm": slot_x, "y_mm": slot_y, "z_surface_mm": z_surface, "landing_obstacle_id": landing_id},
                "via_points": req.get("via_points") or [],
                "speed_mm_s": req.get("speed_mm_s"),
            }
            step_out, _end_p, _end_q, _ = _plan_pick_place_step(
                preview_step, 0, rv=rv, rio=rio, gc=gc, gio=gio, dh=dh, to_flange=to_flange,
                limits=limits, settings=settings, gripper=gripper,
                current_pose=cur_pose, current_joints=cur_joints,
                objects=sim_objects, obstacles=sim_obstacles, table_z_mm=table_z_mm,
            )
            if not step_out["ok"]:
                return _blocked_response(
                    step_out["reason"],
                    colliding_obstacles=step_out.get("colliding_obstacles"),
                    collision_point=step_out.get("collision_point"),
                    warning=step_out.get("warning", ""),
                    step_results=[step_out],
                )
            return _aggregate_and_issue(req, [step_out], vault)

        steps = req.get("steps") or []
        if not isinstance(steps, list) or not steps:
            return _blocked_response("실행할 매크로 단계가 비어 있습니다.")

        step_outs: list[dict] = []
        for idx, raw_step in enumerate(steps):
            if not isinstance(raw_step, dict):
                return _blocked_response(f"단계 {idx + 1} 형식이 올바르지 않습니다.", step_results=step_outs)
            st_action = str(raw_step.get("action") or "pick_place")
            if st_action == "pick_place":
                step_out, end_p, end_q, sim_objects = _plan_pick_place_step(
                    raw_step, idx, rv=rv, rio=rio, gc=gc, gio=gio, dh=dh, to_flange=to_flange,
                    limits=limits, settings=settings, gripper=gripper,
                    current_pose=cur_pose, current_joints=cur_joints,
                    objects=sim_objects, obstacles=sim_obstacles, table_z_mm=table_z_mm,
                )
            elif st_action in ("direct_move", "move", "home"):
                norm_act = "direct_move" if st_action == "move" else st_action
                step_out, end_p, end_q = _plan_move_step(
                    raw_step, idx, rv=rv, rio=rio, dh=dh, to_flange=to_flange,
                    limits=limits, gripper=gripper,
                    current_pose=cur_pose, current_joints=cur_joints,
                    objects=sim_objects, obstacles=sim_obstacles, table_z_mm=table_z_mm,
                    action=norm_act,
                )
            else:
                return _blocked_response(f"단계 {idx + 1}: 지원하지 않는 동작({st_action})입니다.", step_results=step_outs)

            if not step_out["ok"]:
                compact_prev = [
                    {k: v for k, v in s.items() if k not in ("direct_path", "safe_path", "path_joints")}
                    for s in step_outs
                ] + [step_out]
                return _blocked_response(
                    f"단계 {idx + 1}: {step_out['reason']}",
                    colliding_obstacles=step_out.get("colliding_obstacles"),
                    collision_point=step_out.get("collision_point"),
                    warning=step_out.get("warning", ""),
                    step_results=compact_prev,
                )
            step_outs.append(step_out)
            cur_pose = end_p
            cur_joints = list(end_q)
        return _aggregate_and_issue(req, step_outs, vault)

    return _blocked_response(f"지원하지 않는 요청 동작입니다: {action}")


def flange_pose_from_joints(root: Path | str, joints_deg: list[float] | tuple[float, ...]) -> list[float]:
    """관절값 6개(°)로부터 HCR-3A 플랜지 자세 [x, y, z, rx, ry, rz] (mm, °)를 계산한다."""
    rv, _rio, _gc, _gio, _pe = _load_deps(Path(root))
    dh = rv.load_dh()
    flange_mat = rv.link_frames(dh, joints_deg)[6]
    return [round(float(v), 2) + 0.0 for v in rv.matrix_pose(flange_mat)]


def compute_ik_reach_map(
    root: Path | str,
    limits,
    table_z_mm: float = 0.0,
    step_mm: float = 15.0,
) -> dict:
    """작업 범위 XY 격자별 바닥 놓기 + 접근 높이(travel_z) 통합 IK 도달 가능 맵을 1회 계산·캐시한다."""
    rv, rio, _gc, _gio, pe = _load_deps(Path(root))
    dh = rv.load_dh()
    to_flange, home_q_arr = pe._flange_from_tip(rv, dh, not limits.practice, limits)
    home_q = np.asarray(home_q_arr if home_q_arr is not None else limits.home_joints_deg, dtype=float)

    (x_lo, x_hi), (y_lo, y_hi), (z_lo, z_hi) = limits.workspace_mm
    x_min, x_max = float(min(x_lo, x_hi)), float(max(x_lo, x_hi))
    y_min, y_max = float(min(y_lo, y_hi)), float(max(y_lo, y_hi))
    step = max(5.0, float(step_mm))
    z_floor = min(float(z_hi), max(float(limits.z_min_mm), float(z_lo), float(table_z_mm) + 23.0))
    raw_travel = float(limits.travel_z_mm) if limits.travel_z_mm is not None else 140.0
    z_travel = min(float(z_hi), max(z_floor, raw_travel))
    z_mid = 0.5 * (z_floor + z_travel)
    rot = tuple(float(a) for a in limits.tool_rotation_deg)

    cache_key = (
        str(Path(root).resolve()),
        round(x_min, 2), round(x_max, 2), round(y_min, 2), round(y_max, 2),
        round(z_floor, 2), round(z_travel, 2),
        round(float(getattr(limits, "tool_offset_mm", 0.0)), 2),
        tuple(round(a, 3) for a in rot),
        tuple(round(float(j), 3) for j in home_q),
        round(step, 2),
    )
    with _IK_REACH_CACHE_LOCK:
        cached = _IK_REACH_CACHE.get(cache_key)
        if cached is not None:
            return {**cached, "reachable": list(cached["reachable"])}

    cols = max(1, int(math.ceil((x_max - x_min) / step)))
    rows = max(1, int(math.ceil((y_max - y_min) / step)))
    xs = [0.5 * ((x_min + c * step) + min(x_max, x_min + (c + 1) * step)) for c in range(cols)]
    ys = [0.5 * ((y_min + r * step) + min(y_max, y_min + (r + 1) * step)) for r in range(rows)]

    tool = _tool_cylinders(pe.gripper_shape(Path(root), not limits.practice, limits)[0], limits)

    rot_mat = rv.rotation(*rot)
    flange_rot_offset = rot_mat @ to_flange[:3, 3]
    flange_r = rot_mat @ to_flange[:3, :3]

    def solve_at(x: float, y: float, z: float, seed: np.ndarray) -> np.ndarray | None:
        m = np.eye(4)
        m[:3, :3] = flange_r
        m[0, 3] = x + flange_rot_offset[0]
        m[1, 3] = y + flange_rot_offset[1]
        m[2, 3] = z + flange_rot_offset[2]
        return rv.solve(dh, seed, m)

    # 1) Find an interior reachable seed near workspace center, then warm-start BFS for z_travel
    q_travel_map: dict[tuple[int, int], np.ndarray] = {}
    dq: deque[tuple[int, int]] = deque()
    center_c, center_r = cols // 2, rows // 2
    candidates = sorted(
        ((c, r) for r in range(rows) for c in range(cols)),
        key=lambda cr: (cr[0] - center_c) ** 2 + (cr[1] - center_r) ** 2,
    )
    for c, r in candidates:
        q = solve_at(xs[c], ys[r], z_travel, home_q)
        if q is not None:
            q_travel_map[(c, r)] = q
            dq.append((c, r))
            break

    while dq:
        c, r = dq.popleft()
        seed_q = q_travel_map[(c, r)]
        for dc, dr in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nc, nr = c + dc, r + dr
            if 0 <= nc < cols and 0 <= nr < rows and (nc, nr) not in q_travel_map:
                q = solve_at(xs[nc], ys[nr], z_travel, seed_q)
                if q is not None and float(np.max(np.abs(q - seed_q))) <= 25.0:
                    q_travel_map[(nc, nr)] = q
                    dq.append((nc, nr))

    # 2) Fallback direct check from home_q for any disconnected islands, then check z_floor & z_mid
    reachable = [0] * (rows * cols)
    for r in range(rows):
        for c in range(cols):
            qt = q_travel_map.get((c, r))
            if qt is None:
                qt = solve_at(xs[c], ys[r], z_travel, home_q)
            if qt is None:
                continue
            qm = solve_at(xs[c], ys[r], z_mid, qt)
            if qm is None:
                continue
            qf = solve_at(xs[c], ys[r], z_floor, qm)
            if qf is None:
                continue
            if min(self_clearance_mm(rv, dh, q, tool) for q in (qt, qm, qf)) < SAFETY_MARGIN_MM:
                continue
            reachable[r * cols + c] = 1

    result = {
        "x_min": round(x_min, 2) + 0.0,
        "x_max": round(x_max, 2) + 0.0,
        "y_min": round(y_min, 2) + 0.0,
        "y_max": round(y_max, 2) + 0.0,
        "step_mm": round(step, 2) + 0.0,
        "cols": cols,
        "rows": rows,
        "reachable": reachable,
        "z_floor_mm": round(z_floor, 2) + 0.0,
        "z_travel_mm": round(z_travel, 2) + 0.0,
    }
    with _IK_REACH_CACHE_LOCK:
        _IK_REACH_CACHE[cache_key] = {**result, "reachable": list(reachable)}
    return result


def plan_jog(
    mode: str,
    target: list[float] | tuple[float, ...],
    *,
    root: Path | str,
    limits,
    gripper: dict,
    current_pose,
    current_joints: list[float] | tuple[float, ...],
    objects: list[dict],
    obstacles: list[dict],
    table_z_mm: float = 0.0,
    held_obj: dict | None = None,
) -> dict:
    """로봇 탭의 플랜지 직교 이동(flange) 또는 관절 이동(joint)을 범위·IK·전신 충돌 검사 후 반환한다."""
    norm_mode = str(mode or "").strip().lower()
    if norm_mode not in ("flange", "joint"):
        return {
            "ok": False, "mode": norm_mode, "path_joints": [], "end_joints": None,
            "end_tip_pose": None, "end_flange_pose": None,
            "collision": False, "colliding_obstacles": [], "collision_point": None,
            "reason": f"지원하지 않는 조그 모드입니다: {mode}",
        }
    if not isinstance(target, (list, tuple)) or len(target) != 6:
        return {
            "ok": False, "mode": norm_mode, "path_joints": [], "end_joints": None,
            "end_tip_pose": None, "end_flange_pose": None,
            "collision": False, "colliding_obstacles": [], "collision_point": None,
            "reason": "목표 좌표 또는 관절값 6개가 필요합니다.",
        }
    try:
        vals = [float(v) for v in target]
    except (TypeError, ValueError):
        return {
            "ok": False, "mode": norm_mode, "path_joints": [], "end_joints": None,
            "end_tip_pose": None, "end_flange_pose": None,
            "collision": False, "colliding_obstacles": [], "collision_point": None,
            "reason": "목표 숫자가 올바르지 않습니다.",
        }
    if not all(math.isfinite(v) for v in vals):
        return {
            "ok": False, "mode": norm_mode, "path_joints": [], "end_joints": None,
            "end_tip_pose": None, "end_flange_pose": None,
            "collision": False, "colliding_obstacles": [], "collision_point": None,
            "reason": "목표 값에 유한하지 않은 숫자가 포함되어 있습니다.",
        }

    rv, rio, _gc, _gio, pe = _load_deps(Path(root))
    dh = rv.load_dh()
    to_flange, _ = pe._flange_from_tip(rv, dh, not limits.practice, limits)
    to_flange_inv = np.linalg.inv(to_flange)

    active_obs = [dict(o) for o in obstacles if o.get("enabled", True)]
    existing_ids = {o["id"] for o in active_obs}
    held_id = str(held_obj.get("id")) if isinstance(held_obj, dict) and held_obj.get("id") else None
    for obj in objects:
        oid = str(obj.get("id") or "")
        if oid == held_id or oid in existing_ids:
            continue
        active_obs.append(_object_to_obstacle(obj, table_z_mm))

    cur_q = [float(v) for v in current_joints]

    if norm_mode == "flange":
        flange_mat = rv.pose_matrix(vals)
        tip_xyz_rot = rv.matrix_pose(flange_mat @ to_flange_inv)
        target_pose = rio.Pose(
            float(tip_xyz_rot[0]), float(tip_xyz_rot[1]), float(tip_xyz_rot[2]),
            (float(tip_xyz_rot[3]), float(tip_xyz_rot[4]), float(tip_xyz_rot[5])),
        )
        chk = check_linear_segment(
            dh, to_flange, limits, current_pose, target_pose, cur_q, active_obs,
            gripper=gripper, held_obj=held_obj,
        )
        if not chk["ok"]:
            has_col = bool(chk["colliding_ids"])
            return {
                "ok": False, "mode": "flange", "path_joints": [], "end_joints": None,
                "end_tip_pose": None, "end_flange_pose": None,
                "collision": has_col,
                "colliding_obstacles": list(chk["colliding_ids"]),
                "collision_point": chk["collision_point"],
                "reason": chk["reason"],
            }
        end_q = list(chk["end_joints"])
        end_flange = [round(float(v), 2) + 0.0 for v in rv.matrix_pose(rv.link_frames(dh, end_q)[6])]
        end_tip = [round(float(v), 2) + 0.0 for v in rv.matrix_pose(rv.link_frames(dh, end_q)[6] @ to_flange_inv)]
        return {
            "ok": True, "mode": "flange",
            "path_joints": chk["joints_seq"],
            "end_joints": end_q,
            "end_tip_pose": end_tip,
            "end_flange_pose": end_flange,
            "collision": False, "colliding_obstacles": [], "collision_point": None,
            "reason": "",
        }

    # norm_mode == "joint"
    if any(abs(v) > 360.0 for v in vals):
        return {
            "ok": False, "mode": "joint", "path_joints": [], "end_joints": None,
            "end_tip_pose": None, "end_flange_pose": None,
            "collision": False, "colliding_obstacles": [], "collision_point": None,
            "reason": "관절 각도는 -360° ~ +360° 범위여야 합니다.",
        }

    raw_path = rv.joint_path(cur_q, vals)
    if len(raw_path) < 2:
        raw_path = [np.asarray(cur_q, dtype=float), np.asarray(vals, dtype=float)]
    # Cap intermediate sampling density to every <= 2 deg while always including start & end
    step_stride = max(1, int(math.floor(2.0 / max(0.5, float(rv.WAYPOINT_DEG)))))
    sampled = [raw_path[i] for i in range(0, len(raw_path), step_stride)]
    if not np.allclose(sampled[-1], raw_path[-1]):
        sampled.append(raw_path[-1])

    gripper_len, gripper_r, held_r, grip_d, protrude = _gripper_volumes(gripper, limits, held_obj)
    jaw_len, _, body_r = _open_gripper_tiers(gripper, limits) if held_r <= 0.0 else (0.0, 0.0, None)
    speed_chk = float(limits.speed_max_mm_s)

    for idx_q, q_vec in enumerate(sampled):
        frames = rv.link_frames(dh, q_vec)
        tip_mat = frames[6] @ to_flange_inv
        tip_xyz_rot = rv.matrix_pose(tip_mat)
        tip_pose = rio.Pose(
            float(tip_xyz_rot[0]), float(tip_xyz_rot[1]), float(tip_xyz_rot[2]),
            (float(tip_xyz_rot[3]), float(tip_xyz_rot[4]), float(tip_xyz_rot[5])),
        )
        if tip_pose.z_mm < float(limits.z_min_mm) - EPS:
            return {
                "ok": False, "mode": "joint", "path_joints": [], "end_joints": None,
                "end_tip_pose": None, "end_flange_pose": None,
                "collision": False, "colliding_obstacles": [],
                "collision_point": [round(tip_pose.x_mm, 2), round(tip_pose.y_mm, 2), round(tip_pose.z_mm, 2)],
                "reason": f"끝단 높이(Z {tip_pose.z_mm:.1f} mm)가 최저 안전 높이({limits.z_min_mm:.1f} mm)보다 낮습니다.",
            }
        if idx_q == len(sampled) - 1:
            bound_err = _check_pose_bounds(rio, limits, tip_pose, speed_chk)
            if bound_err:
                return {
                    "ok": False, "mode": "joint", "path_joints": [], "end_joints": None,
                    "end_tip_pose": None, "end_flange_pose": None,
                    "collision": False, "colliding_obstacles": [],
                    "collision_point": [round(tip_pose.x_mm, 2), round(tip_pose.y_mm, 2), round(tip_pose.z_mm, 2)],
                    "reason": f"목표 자세가 작업 범위를 벗어납니다: {bound_err}",
                }
        hit_ids, hit_pt = _check_sample_collisions(
            rv, dh, to_flange_inv, q_vec, active_obs,
            gripper_len=gripper_len, gripper_r=gripper_r, held_r=held_r,
            grip_d=grip_d, protrude=protrude, is_vertical=False,
            landing_obs_id=None, landing_z_mm=None,
            margin_mm=SAFETY_MARGIN_MM, jaw_len=jaw_len, body_r=body_r, body_shape=_gripper_body_shape(gripper, limits),
        )
        if hit_ids:
            return {
                "ok": False, "mode": "joint", "path_joints": [], "end_joints": None,
                "end_tip_pose": None, "end_flange_pose": None,
                "collision": True,
                "colliding_obstacles": hit_ids,
                "collision_point": hit_pt,
                "reason": f"장애물 충돌 감지: {_obs_labels(hit_ids, active_obs)}",
            }

    joints_seq = [[round(float(j), 3) + 0.0 for j in q] for q in sampled]
    end_q = joints_seq[-1]
    end_frames = rv.link_frames(dh, end_q)
    end_flange = [round(float(v), 2) + 0.0 for v in rv.matrix_pose(end_frames[6])]
    end_tip = [round(float(v), 2) + 0.0 for v in rv.matrix_pose(end_frames[6] @ to_flange_inv)]
    return {
        "ok": True, "mode": "joint",
        "path_joints": joints_seq,
        "end_joints": end_q,
        "end_tip_pose": end_tip,
        "end_flange_pose": end_flange,
        "collision": False, "colliding_obstacles": [], "collision_point": None,
        "reason": "",
    }
