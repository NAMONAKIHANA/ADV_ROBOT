import argparse
import csv
import json
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


CODE = Path(__file__).resolve().parent.parent
DEFAULT_DATASET = CODE / "captures" / "eye_to_hand"
REPLACED_FILES = ("config/T_base_cam.json", "config/eye_in_hand.json", "config/offset.json", "captures/base_target.json")


def rx_(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def ry_(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rz_(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


CONVENTIONS = {
    "fixed XYZ (R = Rz(rz) Ry(ry) Rx(rx))": lambda a, b, c: rz_(c) @ ry_(b) @ rx_(a),
    "moving XYZ (R = Rx(rx) Ry(ry) Rz(rz))": lambda a, b, c: rx_(a) @ ry_(b) @ rz_(c),
    "moving ZYZ (R = Rz(rx) Ry(ry) Rz(rz))": lambda a, b, c: rz_(a) @ ry_(b) @ rz_(c),
    "rotation vector (deg)": lambda a, b, c: cv2.Rodrigues(np.array([a, b, c], float))[0],
}

METHODS = {
    "TSAI": cv2.CALIB_HAND_EYE_TSAI,
    "PARK": cv2.CALIB_HAND_EYE_PARK,
    "HORAUD": cv2.CALIB_HAND_EYE_HORAUD,
    "ANDREFF": cv2.CALIB_HAND_EYE_ANDREFF,
    "DANIILIDIS": cv2.CALIB_HAND_EYE_DANIILIDIS,
}


def make_T(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.ravel(t)
    return T


def inv_T(T):
    R, t = T[:3, :3], T[:3, 3]
    return make_T(R.T, -R.T @ t)


def rot_angle_deg(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1.0, 1.0))))


def robot_T(pose, conv):
    x, y, z, a, b, c = pose
    return make_T(CONVENTIONS[conv](*np.radians([a, b, c])), [x, y, z])


def load_dataset(root):
    meta = json.loads((root / "meta.json").read_text(encoding="utf-8"))
    intr = json.loads((root / "camera_intrinsics.json").read_text(encoding="utf-8"))
    with open(root / "poses.csv", newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    return meta, intr, rows


def make_board(meta):
    b = meta["board"]
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, b["dictionary"]))
    board = cv2.aruco.CharucoBoard((b["squares_x"], b["squares_y"]), b["square_length_mm"],
                                   b["marker_length_mm"], dictionary)
    board.setLegacyPattern(bool(b.get("legacy_pattern", False)))
    return board


def board_observation(board, detector, img, K, dist):
    gray = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    corners, ids, _, _ = detector.detectBoard(gray)
    if ids is None or len(ids) < 6:
        return None
    corners = np.asarray(corners, np.float32).reshape(-1, 1, 2)
    ids = np.asarray(ids).reshape(-1, 1)
    obj, imgp = board.matchImagePoints(corners, ids)
    obj = obj.reshape(-1, 3).astype(np.float64)
    imgp = imgp.reshape(-1, 2).astype(np.float64)
    ok, rvec, tvec = cv2.solvePnP(obj, imgp, K, dist, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return None
    rvec, tvec = cv2.solvePnPRefineLM(obj, imgp, K, dist, rvec, tvec)
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, dist)
    err = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - imgp) ** 2, axis=1))))
    return {"obj": obj, "img": imgp, "T": make_T(cv2.Rodrigues(rvec)[0], tvec), "reproj": err}


def average_T(Ts):
    M = sum(T[:3, :3] for T in Ts)
    U, _, Vt = np.linalg.svd(M)
    R = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
    t = np.mean([T[:3, 3] for T in Ts], axis=0)
    return make_T(R, t)


def solve_hand_eye(M, T_cam_board, method):
    T_tcp_base = [inv_T(T) for T in M]
    R, t = cv2.calibrateHandEye(
        [T[:3, :3] for T in T_tcp_base], [T[:3, 3] for T in T_tcp_base],
        [T[:3, :3] for T in T_cam_board], [T[:3, 3] for T in T_cam_board],
        method=method)
    X = make_T(R, t)
    Y = average_T([inv_T(Tb) @ X @ Tc for Tb, Tc in zip(M, T_cam_board)])
    return X, Y


def residuals_3d(X, Y, M, obs):
    trans, rots = [], []
    for Tb, o in zip(M, obs):
        A = X @ o["T"]
        B = Tb @ Y
        P = np.c_[o["obj"], np.ones(len(o["obj"]))].T
        trans.append(float(np.mean(np.linalg.norm((A @ P - B @ P)[:3], axis=0))))
        rots.append(rot_angle_deg(A[:3, :3].T @ B[:3, :3]))
    return np.array(trans), np.array(rots)


def chain_reprojection(X, Y, M, obs, K, dist):
    errs = []
    Xi = inv_T(X)
    for Tb, o in zip(M, obs):
        T = Xi @ Tb @ Y
        proj, _ = cv2.projectPoints(o["obj"], cv2.Rodrigues(T[:3, :3])[0], T[:3, 3], K, dist)
        errs.append(float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - o["img"]) ** 2, axis=1)))))
    return np.array(errs)


def pack(T):
    return np.r_[Rotation.from_matrix(T[:3, :3]).as_rotvec(), T[:3, 3]]


def unpack(v):
    return make_T(Rotation.from_rotvec(v[:3]).as_matrix(), v[3:6])


def refine(X, Y, M, obs, K, dist):
    def fun(v):
        Xi = inv_T(unpack(v[:6]))
        Yv = unpack(v[6:])
        out = []
        for Tb, o in zip(M, obs):
            T = Xi @ Tb @ Yv
            proj, _ = cv2.projectPoints(o["obj"], cv2.Rodrigues(T[:3, :3])[0], T[:3, 3], K, dist)
            out.append((proj.reshape(-1, 2) - o["img"]).ravel())
        return np.concatenate(out)

    res = least_squares(fun, np.r_[pack(X), pack(Y)], method="lm")
    return unpack(res.x[:6]), unpack(res.x[6:])


def evaluate(X, Y, M, obs, K, dist):
    tr, rot = residuals_3d(X, Y, M, obs)
    rp = chain_reprojection(X, Y, M, obs, K, dist)
    return {"trans_mm": tr, "rot_deg": rot, "reproj_px": rp}


def diversity(T_base_tcp):
    Rs = [T[:3, :3] for T in T_base_tcp]
    angs = [rot_angle_deg(Rs[i].T @ Rs[j]) for i in range(len(Rs)) for j in range(i + 1, len(Rs))]
    t = np.array([T[:3, 3] for T in T_base_tcp])
    return max(angs), t.max(axis=0) - t.min(axis=0)


def draw_gizmo(ax, T, length, label, lw=3):
    o = T[:3, 3]
    for k, c in enumerate(("r", "g", "b")):
        d = T[:3, k] * length
        ax.plot([o[0], o[0] + d[0]], [o[1], o[1] + d[1]], [o[2], o[2] + d[2]], c, lw=lw)
        ax.text(*(o + d * 1.12), "XYZ"[k], color=c, fontsize=9, fontweight="bold")
    ax.text(*(o + np.array([0, 0, -length * 0.45])), label, fontsize=10, fontweight="bold", ha="center")


def draw_camera(ax, T, size):
    w, h, d = size * 0.6, size * 0.45, size
    pts = np.array([[0, 0, 0], [-w, -h, d], [w, -h, d], [w, h, d], [-w, h, d]], float)
    P = (T[:3, :3] @ pts.T).T + T[:3, 3]
    for i in range(1, 5):
        ax.plot(*zip(P[0], P[i]), color="k", lw=1)
        ax.plot(*zip(P[i], P[1 + i % 4]), color="k", lw=1)


def draw_robot_base(ax, size):
    th = np.linspace(0, 2 * np.pi, 40)
    r = size * 0.5
    for z in (-size * 0.6, 0):
        ax.plot(r * np.cos(th), r * np.sin(th), np.full_like(th, z), color="gray", lw=1)
    for a in np.linspace(0, 2 * np.pi, 8, endpoint=False):
        ax.plot([r * np.cos(a)] * 2, [r * np.sin(a)] * 2, [-size * 0.6, 0], color="gray", lw=1)


def set_equal(ax, pts):
    c = (pts.max(axis=0) + pts.min(axis=0)) / 2
    r = (pts.max(axis=0) - pts.min(axis=0)).max() / 2 * 1.15
    ax.set_xlim(c[0] - r, c[0] + r)
    ax.set_ylim(c[1] - r, c[1] + r)
    ax.set_zlim(c[2] - r, c[2] + r)
    ax.set_box_aspect((1, 1, 1))


def make_figure(X, T_base_tcp, T_board_list, out_path, conv):
    t = X[:3, 3]
    gsize = max(np.linalg.norm(t) * 0.15, 80.0)
    tcp = np.array([T[:3, 3] for T in T_base_tcp])
    boards = np.array([T[:3, 3] for T in T_board_list])
    pts = np.vstack([np.zeros(3), t, tcp, boards])
    fig = plt.figure(figsize=(16, 8))
    views = [(25, -60, "perspective"), (90, -90, "top view (base XY)")]
    for i, (elev, azim, name) in enumerate(views, 1):
        ax = fig.add_subplot(1, 2, i, projection="3d", proj_type="ortho" if i == 2 else "persp")
        draw_robot_base(ax, gsize)
        draw_gizmo(ax, np.eye(4), gsize, "{B} robot base")
        draw_camera(ax, X, gsize * 0.8)
        draw_gizmo(ax, X, gsize, "{C} camera (optical)")
        ax.plot([0, t[0]], [0, t[1]], [0, t[2]], "m--", lw=1.5)
        ax.text(*(t / 2), f"t = ({t[0]:.1f}, {t[1]:.1f}, {t[2]:.1f}) mm\n|t| = {np.linalg.norm(t):.1f} mm",
                color="m", fontsize=9)
        ax.scatter(*tcp.T, c="orange", s=18, label="TCP poses")
        ax.scatter(*boards.T, c="c", s=12, marker="s", label="board origin (from camera)")
        ax.set_xlabel("X_base (mm)")
        ax.set_ylabel("Y_base (mm)")
        if i == 2:
            ax.set_zticks([])
        else:
            ax.set_zlabel("Z_base (mm)")
        ax.set_title(name)
        set_equal(ax, pts)
        ax.view_init(elev=elev, azim=azim)
        if i == 1:
            ax.legend(loc="upper left", fontsize=8)
    R = X[:3, :3]
    rpy = Rotation.from_matrix(R).as_euler("xyz", degrees=True)
    txt = ("T_base_cam (camera optical frame in robot base frame, mm)\n"
           + "\n".join("[" + "  ".join(f"{v:10.4f}" for v in row) + " ]" for row in X)
           + f"\nfixed XYZ rx,ry,rz = ({rpy[0]:.2f}, {rpy[1]:.2f}, {rpy[2]:.2f}) deg"
           + f"\nrobot pose convention used: {conv}")
    fig.text(0.5, 0.01, txt, ha="center", va="bottom", family="monospace", fontsize=9)
    fig.subplots_adjust(bottom=0.2, top=0.95, wspace=0.05)
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def draw_flange(ax, T, radius):
    th = np.linspace(0, 2 * np.pi, 60)
    ring = np.c_[radius * np.cos(th), radius * np.sin(th), np.zeros_like(th)]
    P = (T[:3, :3] @ ring.T).T + T[:3, 3]
    ax.plot(*P.T, color="gray", lw=1.5)


def draw_board(ax, T, size_xy):
    w, h = size_xy
    rect = np.array([[0, 0, 0], [w, 0, 0], [w, h, 0], [0, h, 0], [0, 0, 0]], float)
    P = (T[:3, :3] @ rect.T).T + T[:3, 3]
    ax.plot(*P.T, color="c", lw=1.5)


def make_figure_eih(X, T_base_tcp, Y, board_size, out_path, conv):
    t = X[:3, 3]
    fig = plt.figure(figsize=(16, 8))

    ax = fig.add_subplot(1, 2, 1, projection="3d")
    g = max(np.linalg.norm(t) * 0.6, 40.0)
    draw_flange(ax, np.eye(4), 32.0)
    draw_gizmo(ax, np.eye(4), g, "{T} TCP")
    draw_camera(ax, X, g * 0.6)
    draw_gizmo(ax, X, g, "{C} camera (optical)")
    ax.plot([0, t[0]], [0, t[1]], [0, t[2]], "m--", lw=1.5)
    ax.text(*(t / 2), f"t = ({t[0]:.1f}, {t[1]:.1f}, {t[2]:.1f}) mm\n|t| = {np.linalg.norm(t):.1f} mm",
            color="m", fontsize=9)
    ax.set_xlabel("X_tcp (mm)")
    ax.set_ylabel("Y_tcp (mm)")
    ax.set_zlabel("Z_tcp (mm)")
    ax.set_title("camera in TCP frame (T_tcp_cam)")
    set_equal(ax, np.vstack([np.zeros(3), t, t + X[:3, :3] @ np.array([0, 0, g]), np.array([g, g, g]) * 0.3]))
    ax.view_init(elev=25, azim=-60)

    ax = fig.add_subplot(1, 2, 2, projection="3d")
    cams = [T @ X for T in T_base_tcp]
    tcp = np.array([T[:3, 3] for T in T_base_tcp])
    cam_pts = np.array([C[:3, 3] for C in cams])
    gs = max(np.ptp(np.vstack([tcp, Y[:3, 3][None]]), axis=0).max() * 0.12, 50.0)
    draw_robot_base(ax, gs)
    draw_gizmo(ax, np.eye(4), gs, "{B} robot base")
    draw_board(ax, Y, board_size)
    draw_gizmo(ax, Y, gs * 0.8, "board", lw=2)
    ax.scatter(*tcp.T, c="orange", s=18, label="TCP poses")
    ax.scatter(*cam_pts.T, c="k", s=10, label="camera (TCP pose x T_tcp_cam)")
    for C in cams:
        ax.plot(*zip(C[:3, 3], C[:3, 3] + C[:3, 2] * gs * 0.8), color="b", lw=0.7)
    ax.set_xlabel("X_base (mm)")
    ax.set_ylabel("Y_base (mm)")
    ax.set_zlabel("Z_base (mm)")
    ax.set_title("all poses in base frame (blue: camera viewing direction)")
    set_equal(ax, np.vstack([np.zeros(3), tcp, cam_pts, Y[:3, 3][None]]))
    ax.view_init(elev=25, azim=-60)
    ax.legend(loc="upper left", fontsize=8)

    rpy = Rotation.from_matrix(X[:3, :3]).as_euler("xyz", degrees=True)
    txt = ("T_tcp_cam (camera optical frame in TCP frame, mm)\n"
           + "\n".join("[" + "  ".join(f"{v:10.4f}" for v in row) + " ]" for row in X)
           + f"\nfixed XYZ rx,ry,rz = ({rpy[0]:.2f}, {rpy[1]:.2f}, {rpy[2]:.2f}) deg"
           + f"\nrobot pose convention used: {conv}")
    fig.text(0.5, 0.01, txt, ha="center", va="bottom", family="monospace", fontsize=9)
    fig.subplots_adjust(bottom=0.2, top=0.95, wspace=0.05)
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def make_contact_sheet(root, rows, out_path, cols=5, width=320):
    tiles = []
    for r in rows:
        p = root / "images_detected" / Path(r["image"]).name
        if not p.exists():
            p = root / r["image"]
        img = cv2.imread(str(p))
        h = int(img.shape[0] * width / img.shape[1])
        img = cv2.resize(img, (width, h))
        cv2.putText(img, f"#{r['index']}", (8, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 4)
        cv2.putText(img, f"#{r['index']}", (8, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
        tiles.append(img)
    h = max(t.shape[0] for t in tiles)
    tiles = [cv2.copyMakeBorder(t, 0, h - t.shape[0], 0, 0, cv2.BORDER_CONSTANT) for t in tiles]
    while len(tiles) % cols:
        tiles.append(np.zeros_like(tiles[0]))
    grid = np.vstack([np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)])
    cv2.imwrite(str(out_path), grid)


SETUPS = {
    "eye-to-hand": {
        "X": "T_base_cam", "Y": "T_tcp_board",
        "meaning": "T_base_cam maps points in the camera optical frame {C} to the robot base frame {B}: p_B = T_base_cam @ p_C",
        "desc": "카메라 광학 좌표계 -> 로봇 베이스 좌표계",
        "where": "베이스",
    },
    "eye-in-hand": {
        "X": "T_tcp_cam", "Y": "T_base_board",
        "meaning": "T_tcp_cam maps points in the camera optical frame {C} to the TCP frame {T}: p_T = T_tcp_cam @ p_C",
        "desc": "카메라 광학 좌표계 -> TCP 좌표계",
        "where": "TCP",
    },
}


def detect_setup(meta):
    return "eye-in-hand" if str(meta.get("setup", "")).startswith("eye-in-hand") else "eye-to-hand"


def chain(T_base_tcp, setup):
    return list(T_base_tcp) if setup == "eye-to-hand" else [inv_T(T) for T in T_base_tcp]


def parse_args():
    p = argparse.ArgumentParser(description="hand-eye calibration: dataset -> T_base_cam (eye-to-hand) / T_tcp_cam (eye-in-hand)")
    p.add_argument("dataset", nargs="?", default=str(DEFAULT_DATASET), help="데이터셋 폴더 (기본: code/captures/eye_to_hand)")
    p.add_argument("--setup", default="auto", choices=["auto"] + list(SETUPS),
                   help="auto: dataset/meta.json 의 setup 값을 따름")
    p.add_argument("--out", default=None, help="결과 폴더 (기본: <dataset>/result)")
    p.add_argument("--convention", default="auto", choices=["auto"] + list(CONVENTIONS))
    p.add_argument("--no-refine", action="store_true")
    p.add_argument("--apply", action="store_true",
                   help="eye-to-hand 결과를 앱의 config/T_base_cam.json으로 저장. 옛 파일은 captures/calib_backup_<날짜시각>으로 옮김")
    return p.parse_args()


def apply_to_app(X, code=CODE):
    now = datetime.now()
    backup = code / "captures" / f"calib_backup_{now:%Y%m%d_%H%M%S}"
    target = code / "config" / "T_base_cam.json"
    target.parent.mkdir(parents=True, exist_ok=True)
    data = {"practice": False, "setup": "eye_to_hand", "date": f"{now:%Y-%m-%d}", "T_base_cam": X.tolist()}
    draft = target.with_suffix(".tmp")
    draft.write_text(json.dumps(data, indent=2), encoding="utf-8")
    for name in REPLACED_FILES:
        old = code / name
        if old.exists():
            backup.mkdir(parents=True, exist_ok=True)
            old.replace(backup / old.name)
            print(f"  옛 파일 이동: {name} -> {backup / old.name}")
    draft.replace(target)
    print(f"앱에 적용: {target}")


def main():
    args = parse_args()
    root = Path(args.dataset)
    out = Path(args.out) if args.out else root / "result"
    out.mkdir(parents=True, exist_ok=True)
    meta, intr, rows = load_dataset(root)
    setup = detect_setup(meta) if args.setup == "auto" else args.setup
    if args.apply and setup != "eye-to-hand":
        raise SystemExit("--apply는 eye-to-hand 데이터셋에만 쓸 수 있습니다. 손목 카메라는 tools/setup_tools.py handeye를 쓰세요.")
    S = SETUPS[setup]
    print(f"설정: {setup} -> 구할 행렬 {S['X']}")
    K = np.array(intr["camera_matrix"], float)
    dist = np.array(intr["dist_coeffs"], float)
    board = make_board(meta)
    detector = cv2.aruco.CharucoDetector(board)

    used, obs = [], []
    for r in rows:
        img = cv2.imread(str(root / r["image"]), cv2.IMREAD_UNCHANGED)
        o = None if img is None else board_observation(board, detector, img, K, dist)
        if o is None:
            print(f"#{r['index']}: 보드 자세를 구하지 못해 제외")
            continue
        used.append(r)
        obs.append(o)
    print(f"사용한 쌍: {len(used)} / {len(rows)}")
    if len(used) < 3:
        raise SystemExit("쌍이 너무 적습니다.")
    poses = [[float(r[k]) for k in ("x", "y", "z", "rx", "ry", "rz")] for r in used]
    T_cam_board = [o["T"] for o in obs]

    convs = list(CONVENTIONS) if args.convention == "auto" else [args.convention]
    results = []
    print("\n회전 기준 / 풀이법별 잔차 (보드 코너 3D 불일치 평균 mm, 회전 불일치 평균 deg)")
    for conv in convs:
        M = chain([robot_T(p, conv) for p in poses], setup)
        for mname, m in METHODS.items():
            try:
                X, Y = solve_hand_eye(M, T_cam_board, m)
            except (cv2.error, np.linalg.LinAlgError):
                continue
            if not np.all(np.isfinite(X)):
                continue
            ev = evaluate(X, Y, M, obs, K, dist)
            results.append((ev["trans_mm"].mean(), conv, mname, X, Y))
            print(f"  {conv:40s} {mname:10s} {ev['trans_mm'].mean():9.2f} mm {ev['rot_deg'].mean():7.3f} deg")
    results.sort(key=lambda r: r[0])
    _, conv, mname, X, Y = results[0]
    print(f"\n선택: {conv}, {mname}")
    if len(convs) > 1:
        best_other = next((r for r in results if r[1] != conv), None)
        if best_other is not None:
            print(f"  다음으로 좋은 회전 기준: {best_other[1]} ({best_other[0]:.2f} mm). "
                  f"차이가 크면 회전 기준 판정이 확실한 것입니다.")

    T_base_tcp = [robot_T(p, conv) for p in poses]
    M = chain(T_base_tcp, setup)
    ev0 = evaluate(X, Y, M, obs, K, dist)
    if not args.no_refine:
        X, Y = refine(X, Y, M, obs, K, dist)
    ev = evaluate(X, Y, M, obs, K, dist)
    print(f"선형 해: 3D {ev0['trans_mm'].mean():.2f} mm, 재투영 {ev0['reproj_px'].mean():.2f} px")
    if not args.no_refine:
        print(f"재투영 최적화 후: 3D {ev['trans_mm'].mean():.2f} mm, 재투영 {ev['reproj_px'].mean():.2f} px")

    max_ang, span = diversity(T_base_tcp)
    print(f"\n자세 다양성: 최대 회전 차 {max_ang:.1f} deg, 이동 범위 x {span[0]:.0f} / y {span[1]:.0f} / z {span[2]:.0f} mm")

    np.set_printoptions(precision=4, suppress=True)
    print(f"\n{S['X']} ({S['desc']}, 이동 단위 mm)")
    print(X)
    rpy = Rotation.from_matrix(X[:3, :3]).as_euler("xyz", degrees=True)
    print(f"카메라 위치 ({S['where']} 기준): x {X[0, 3]:.2f}, y {X[1, 3]:.2f}, z {X[2, 3]:.2f} mm, "
          f"거리 {np.linalg.norm(X[:3, 3]):.2f} mm")
    print(f"카메라 회전 (고정축 XYZ, R = Rz Ry Rx): rx {rpy[0]:.3f}, ry {rpy[1]:.3f}, rz {rpy[2]:.3f} deg")

    table = []
    print("\n쌍별 결과")
    print("  idx  PnP재투영px  체인재투영px  3D불일치mm  회전불일치deg")
    for r, o, a, b, c in zip(used, obs, ev["reproj_px"], ev["trans_mm"], ev["rot_deg"]):
        print(f"  {r['index']:>3}  {o['reproj']:10.3f}  {a:11.3f}  {b:10.3f}  {c:12.3f}")
        table.append({"index": r["index"], "image": r["image"],
                      **{k: r[k] for k in ("x", "y", "z", "rx", "ry", "rz")},
                      "pnp_reproj_px": round(o["reproj"], 4), "chain_reproj_px": round(float(a), 4),
                      "err_3d_mm": round(float(b), 4), "err_rot_deg": round(float(c), 4)})
    worst = int(np.argmax(ev["trans_mm"]))
    if ev["trans_mm"][worst] > 3 * np.median(ev["trans_mm"]):
        print(f"  [주의] #{used[worst]['index']} 의 오차가 다른 쌍보다 큽니다. 빼고 다시 계산해 보세요.")

    with open(out / "per_pose.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(table[0]))
        w.writeheader()
        w.writerows(table)
    result = {
        "setup": setup,
        S["X"]: X.tolist(),
        "meaning": S["meaning"],
        "camera_frame": "optical frame: origin at optical center, Z forward, X image right, Y image down",
        "translation_unit": "mm",
        "camera_rotation_fixed_xyz_deg": rpy.tolist(),
        "camera_rotation_convention": "fixed axes X-Y-Z, R = Rz(rz) @ Ry(ry) @ Rx(rx), degrees",
        "robot_pose_convention": conv,
        "hand_eye_method": mname + ("" if args.no_refine else " + reprojection LM refinement"),
        S["Y"]: Y.tolist(),
        "pairs_used": len(used),
        "mean_err_3d_mm": float(ev["trans_mm"].mean()),
        "mean_err_rot_deg": float(ev["rot_deg"].mean()),
        "mean_chain_reproj_px": float(ev["reproj_px"].mean()),
        "max_rotation_spread_deg": max_ang,
    }
    (out / f"{S['X']}.json").write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
    np.savetxt(out / f"{S['X']}.txt", X, fmt="%.6f", header=f"{S['X']} ({S['meaning']}), translation mm")

    if setup == "eye-to-hand":
        make_figure(X, T_base_tcp, [X @ T for T in T_cam_board], out / "layout.png", conv)
    else:
        b = meta["board"]
        size = ((b["squares_x"]) * b["square_length_mm"], (b["squares_y"]) * b["square_length_mm"])
        make_figure_eih(X, T_base_tcp, Y, size, out / "layout.png", conv)
    make_contact_sheet(root, used, out / "images_overview.png")
    print(f"\n저장: {out.resolve()}")
    print(f"  {S['X']}.json / {S['X']}.txt / per_pose.csv / layout.png / images_overview.png")
    if args.apply:
        apply_to_app(X)
    elif setup == "eye-to-hand":
        print("앱에는 아직 적용하지 않았습니다. 오차를 확인한 뒤 --apply를 붙여 다시 실행하세요.")


if __name__ == "__main__":
    main()
