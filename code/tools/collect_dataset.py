import argparse
import csv
import json
import re
import socket
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from mecheye.shared import show_error
from mecheye.area_scan_3d_camera import (
    Camera,
    CameraInfo,
    CameraIntrinsics,
    Frame2D,
    ColorTypeOf2DCamera_Monochrome,
)
from mecheye.area_scan_3d_camera_utils import find_and_connect


DEFAULT_DATASET = Path(__file__).resolve().parent.parent / "captures" / "eye_to_hand"
BOARD_SQUARES = (7, 5)
SQUARE_MM = 48.0
MARKER_MM = 36.0
ARUCO_DICT_NAME = "DICT_4X4_50"
ARUCO_DICT = getattr(cv2.aruco, ARUCO_DICT_NAME)
ROTATION_CONVENTION = "extrinsic X-Y-Z (fixed axes), R = Rz(rz) @ Ry(ry) @ Rx(rx)"

FLOAT_RE = re.compile(r"[-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?")
CSV_FIELDS = ["index", "image", "x", "y", "z", "rx", "ry", "rz", "n_corners", "timestamp", "raw"]


def make_board(squares=BOARD_SQUARES, legacy=False):
    dictionary = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
    board = cv2.aruco.CharucoBoard(squares, SQUARE_MM, MARKER_MM, dictionary)
    board.setLegacyPattern(legacy)
    return board


def detect_charuco(detector, gray):
    corners, ids, marker_corners, marker_ids = detector.detectBoard(gray)
    if ids is not None and len(ids) > 0:
        corners = corners.reshape(-1, 1, 2)
        ids = ids.reshape(-1, 1)
    else:
        corners, ids = None, None
    n = 0 if ids is None else len(ids)
    return corners, ids, marker_corners, marker_ids, n


def rpy_to_matrix(rx, ry, rz):
    a, b, c = np.radians([rx, ry, rz])
    Rx = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    Ry = np.array([[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]])
    Rz = np.array([[np.cos(c), -np.sin(c), 0], [np.sin(c), np.cos(c), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def rotation_angle_deg(R1, R2):
    cos_t = (np.trace(R1.T @ R2) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(cos_t, -1.0, 1.0))))


class RobotPoseReceiver:
    def __init__(self, mode, host, port, request_cmd=None):
        self.mode = mode
        self.host = host
        self.port = port
        self.request_cmd = request_cmd
        self.lock = threading.Lock()
        self.pose = None
        self.steady = None
        self.raw = ""
        self.stamp = 0.0
        self.seq = 0
        self.conn = None
        self.connected = False
        self.running = True
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while self.running:
            try:
                conn = self._open()
            except OSError as e:
                print(f"[robot] 연결 실패: {e}. 2초 뒤 다시 시도")
                time.sleep(2.0)
                continue
            self.conn = conn
            self.connected = True
            print("[robot] 연결됨")
            self._read_loop(conn)
            self.connected = False
            self.conn = None
            print("[robot] 연결 끊김")

    def _open(self):
        if self.mode == "client":
            return socket.create_connection((self.host, self.port), timeout=3.0)
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as srv:
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            srv.bind((self.host, self.port))
            srv.listen(1)
            print(f"[robot] {self.host}:{self.port} 에서 로봇 접속 대기")
            conn, addr = srv.accept()
            print(f"[robot] 로봇 접속: {addr}")
            return conn

    def _read_loop(self, conn):
        conn.settimeout(0.1)
        buf = ""
        while self.running:
            try:
                data = conn.recv(4096)
                if not data:
                    break
                buf += data.decode("ascii", errors="ignore")
                *lines, buf = re.split(r"[\r\n]+", buf)
                for line in lines:
                    self._parse(line)
            except socket.timeout:
                if buf.strip():
                    self._parse(buf)
                    buf = ""
            except OSError:
                break
        conn.close()

    @staticmethod
    def _pose_from_json(text):
        try:
            obj = json.loads(text)
        except ValueError:
            return None
        if not isinstance(obj, dict) or "pose" not in obj:
            return None
        p = obj["pose"]
        if isinstance(p, dict):
            if isinstance(p.get("pose"), (list, dict)):
                p = p["pose"]
            if isinstance(p, dict):
                p = [p.get(k) for k in ("x", "y", "z", "rx", "ry", "rz")]
        if not isinstance(p, list) or len(p) < 6 or any(v is None for v in p[:6]):
            print(f"[robot] pose 형식을 알 수 없습니다: {text.strip()}")
            return None
        s = obj.get("steady")
        return [float(v) for v in p[:6]], (None if s is None else bool(s))

    def _parse(self, text):
        parsed = self._pose_from_json(text) if text.lstrip().startswith("{") else None
        if parsed is not None:
            pose, steady = parsed
        else:
            nums = FLOAT_RE.findall(text)
            if len(nums) < 6:
                return
            pose = [float(v) for v in nums[:6]]
            steady = (float(nums[6]) != 0.0) if len(nums) >= 7 else None
        with self.lock:
            self.pose = pose
            self.steady = steady
            self.raw = text.strip()
            self.stamp = time.time()
            self.seq += 1

    def latest(self):
        with self.lock:
            return self.pose, self.raw, self.stamp

    def get_fresh_pose(self, timeout=2.0):
        if self.conn is None:
            print("[robot] 로봇이 연결되어 있지 않습니다.")
            return None, "", 0.0
        with self.lock:
            seq0 = self.seq
        t0 = time.time()
        if self.request_cmd:
            try:
                self.conn.sendall(self.request_cmd.encode("ascii"))
            except OSError as e:
                print(f"[robot] 요청 전송 실패: {e}")
                return None, "", 0.0
        while time.time() - t0 < timeout:
            with self.lock:
                if self.seq > seq0:
                    return self.pose, self.raw, self.stamp
            time.sleep(0.02)
        print("[robot] 새 pose 수신 시간 초과")
        return None, "", 0.0

    def stop(self):
        self.running = False


class ManualPose:
    connected = True
    steady = True

    def latest(self):
        return None, "", 0.0

    def get_fresh_pose(self, timeout=0.0):
        print("펜던트의 pose를 입력하세요: x y z rx ry rz")
        text = input("> ")
        nums = FLOAT_RE.findall(text)
        if len(nums) < 6:
            print("숫자 6개가 필요합니다.")
            return None, "", 0.0
        return [float(v) for v in nums[:6]], text.strip(), time.time()

    def stop(self):
        pass


class Dataset:
    def __init__(self, root: Path):
        self.root = root
        self.img_dir = root / "images"
        self.vis_dir = root / "images_detected"
        self.img_dir.mkdir(parents=True, exist_ok=True)
        self.vis_dir.mkdir(parents=True, exist_ok=True)
        self.csv_path = root / "poses.csv"
        self.rows = []
        if self.csv_path.exists():
            with open(self.csv_path, newline="", encoding="utf-8") as f:
                self.rows = list(csv.DictReader(f))
            print(f"기존 데이터셋에 이어서 저장합니다: {len(self.rows)}쌍")

    def next_index(self):
        return max((int(r["index"]) for r in self.rows), default=0) + 1

    def write_csv(self):
        with open(self.csv_path, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=CSV_FIELDS)
            w.writeheader()
            w.writerows(self.rows)

    def add(self, image, vis, pose, raw, n_corners):
        idx = self.next_index()
        name = f"{idx:03d}.png"
        cv2.imwrite(str(self.img_dir / name), image)
        cv2.imwrite(str(self.vis_dir / name), vis)
        row = {"index": idx, "image": f"images/{name}", "n_corners": n_corners,
               "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"), "raw": raw}
        row.update(dict(zip(["x", "y", "z", "rx", "ry", "rz"], pose)))
        self.rows.append(row)
        self.write_csv()
        return idx

    def remove_last(self):
        if not self.rows:
            return None
        row = self.rows.pop()
        for p in (self.root / row["image"], self.vis_dir / Path(row["image"]).name):
            if p.exists():
                p.unlink()
        self.write_csv()
        return row["index"]

    def poses(self):
        return [[float(r[k]) for k in ("x", "y", "z", "rx", "ry", "rz")] for r in self.rows]


def save_intrinsics(camera: Camera, root: Path, image_shape):
    intr = CameraIntrinsics()
    show_error(camera.get_camera_intrinsics(intr))
    m = intr.texture.camera_matrix
    d = intr.texture.camera_distortion
    info = CameraInfo()
    show_error(camera.get_camera_info(info))
    data = {
        "source": "Mech-Eye texture(2D) camera intrinsics",
        "camera_model": info.model,
        "serial_number": info.serial_number,
        "image_width": int(image_shape[1]),
        "image_height": int(image_shape[0]),
        "camera_matrix": [[m.fx, 0.0, m.cx], [0.0, m.fy, m.cy], [0.0, 0.0, 1.0]],
        "dist_coeffs": [d.k1, d.k2, d.p1, d.p2, d.k3],
    }
    with open(root / "camera_intrinsics.json", "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)
    print("카메라 내부 파라미터 저장:", root / "camera_intrinsics.json")
    return np.array(data["camera_matrix"]), np.array(data["dist_coeffs"])


SETUP_TEXT = {
    "eye-to-hand": "eye-to-hand (camera fixed, board on flange)",
    "eye-in-hand": "eye-in-hand (camera on flange, board fixed on table)",
}


def save_meta(root: Path, args):
    meta = {
        "setup": SETUP_TEXT[args.setup],
        "board": {
            "type": "ChArUco (calib.io)",
            "squares_x": BOARD_SQUARES[0],
            "squares_y": BOARD_SQUARES[1],
            "square_length_mm": SQUARE_MM,
            "marker_length_mm": MARKER_MM,
            "dictionary": ARUCO_DICT_NAME,
            "legacy_pattern": False,
        },
        "robot_pose": {
            "meaning": "T_base_tcp (TCP pose in robot base frame)",
            "columns": "x, y, z, rx, ry, rz",
            "translation_unit": args.pose_unit,
            "rotation_unit": "deg",
            "rotation_convention": ROTATION_CONVENTION,
        },
    }
    with open(root / "meta.json", "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=2, ensure_ascii=False)


def capture_image(camera: Camera):
    frame = Frame2D()
    status = camera.capture_2d(frame)
    if not status.is_ok():
        show_error(status)
        return None
    if frame.color_type() == ColorTypeOf2DCamera_Monochrome:
        img = frame.get_gray_scale_image().data().copy()
    else:
        img = frame.get_color_image().data().copy()
    return img


def to_gray(img):
    return img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


def check_board_variants(gray):
    print("\n보드 설정 후보별 검출 결과 (코너 수가 가장 많은 설정이 맞습니다)")
    for squares in (BOARD_SQUARES, BOARD_SQUARES[::-1]):
        for legacy in (False, True):
            det = cv2.aruco.CharucoDetector(make_board(squares, legacy))
            n = detect_charuco(det, gray)[4]
            print(f"  squares={squares}, legacy={legacy}: corners={n}")


def similar_pose_warning(new_pose, old_poses, min_deg, min_mm):
    if not old_poses:
        return
    Rn = rpy_to_matrix(*new_pose[3:])
    tn = np.array(new_pose[:3])
    for i, p in enumerate(old_poses, 1):
        dang = rotation_angle_deg(Rn, rpy_to_matrix(*p[3:]))
        dpos = float(np.linalg.norm(tn - np.array(p[:3])))
        if dang < min_deg and dpos < min_mm:
            print(f"[주의] {i}번째 자세와 거의 같습니다 (회전 차 {dang:.1f}deg, 이동 차 {dpos:.1f}). 다른 자세를 권장합니다.")
            return


def print_diversity(poses):
    if len(poses) < 2:
        return
    Rs = [rpy_to_matrix(*p[3:]) for p in poses]
    max_ang = max(rotation_angle_deg(Rs[i], Rs[j]) for i in range(len(Rs)) for j in range(i + 1, len(Rs)))
    t = np.array([p[:3] for p in poses])
    span = t.max(axis=0) - t.min(axis=0)
    print(f"  모은 자세: {len(poses)}쌍, 자세 간 최대 회전 차 {max_ang:.1f}deg, "
          f"이동 범위 x {span[0]:.1f} / y {span[1]:.1f} / z {span[2]:.1f}")


def robot_label(robot_ok, steady):
    if not robot_ok:
        return "robot: waiting", (0, 0, 255)
    if steady is False:
        return "robot: connected / MOVING", (0, 165, 255)
    if steady is True:
        return "robot: connected / steady", (0, 255, 0)
    return "robot: connected", (0, 255, 0)


def draw_overlay(img, detection, pose, robot_ok, n_saved, min_corners, status=None, steady=None):
    vis = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR) if img.ndim == 2 else img.copy()
    corners, ids, marker_corners, marker_ids, n = detection
    if marker_ids is not None:
        cv2.aruco.drawDetectedMarkers(vis, marker_corners, marker_ids)
    if ids is not None:
        cv2.aruco.drawDetectedCornersCharuco(vis, corners, ids, (0, 255, 0))
    ok = n >= min_corners
    lines = [
        (f"corners: {n}/{(BOARD_SQUARES[0] - 1) * (BOARD_SQUARES[1] - 1)}", (0, 255, 0) if ok else (0, 0, 255)),
        robot_label(robot_ok, steady),
        ("pose: " + ("-" if pose is None else ", ".join(f"{v:.2f}" for v in pose)), (255, 255, 0)),
        (f"saved: {n_saved}   [SPACE/Enter]save [d]undo [b]board check [q/ESC]quit", (255, 255, 255)),
    ]
    if status:
        lines.append(status)
    scale = max(vis.shape[1] / 1600.0, 0.6)
    for i, (text, color) in enumerate(lines):
        y = int((40 + i * 40) * scale)
        cv2.putText(vis, text, (int(20 * scale), y), cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), int(4 * scale) + 1)
        cv2.putText(vis, text, (int(20 * scale), y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, int(2 * scale))
    return vis


def parse_args():
    p = argparse.ArgumentParser(description="Mech-Eye NANO GL hand-eye 데이터셋 수집")
    p.add_argument("--out", default=str(DEFAULT_DATASET), help="데이터셋 폴더 (기본: code/captures/eye_to_hand)")
    p.add_argument("--setup", choices=list(SETUP_TEXT), default="eye-to-hand",
                   help="eye-to-hand: 카메라 고정, 보드는 플랜지 / eye-in-hand: 카메라는 플랜지, 보드는 책상")
    p.add_argument("--robot-mode", choices=["server", "client", "manual"], default="server",
                   help="server: PC가 접속을 기다림, client: PC가 로봇에 접속, manual: 키보드 입력")
    p.add_argument("--robot-host", default="0.0.0.0", help="server 모드는 바인드 주소, client 모드는 로봇 IP")
    p.add_argument("--robot-port", type=int, default=12345)
    p.add_argument("--request-cmd", default=None,
                   help="저장할 때 로봇에 보내 pose를 요청할 문자열 (예: 'GET_POSE\\n'). 없으면 마지막 수신값 사용")
    p.add_argument("--pose-unit", default="mm", help="로봇 pose 이동 단위 (메타데이터 기록용)")
    p.add_argument("--min-corners", type=int, default=8, help="저장에 필요한 최소 ChArUco 코너 수")
    p.add_argument("--window-width", type=int, default=1280)
    return p.parse_args()


def main():
    args = parse_args()
    if args.request_cmd:
        args.request_cmd = args.request_cmd.encode().decode("unicode_escape")
    root = Path(args.out)
    dataset = Dataset(root)
    save_meta(root, args)

    camera = Camera()
    if not find_and_connect(camera):
        return

    if args.robot_mode == "manual":
        robot = ManualPose()
    else:
        robot = RobotPoseReceiver(args.robot_mode, args.robot_host, args.robot_port, args.request_cmd)

    detector = cv2.aruco.CharucoDetector(make_board())
    intrinsics_saved = False
    win = "hand-eye collect"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)

    print("\n미리보기 창을 마우스로 한 번 클릭한 뒤 키를 누르세요. 한/영 키는 영문 상태여야 합니다.")
    print("로봇을 펜던트로 옮겨 보드가 카메라에 다 보이게 한 뒤 SPACE로 저장하세요.")
    print("회전을 크게 바꿔가며 최소 10쌍(권장 15쌍 이상)을 모으세요.")
    print("모으는 동안 카메라나 보드 고정이 움직이면 처음부터 다시 수집해야 합니다.\n")

    status = None
    status_until = 0.0

    def say(msg, text, ok):
        nonlocal status, status_until
        print(msg)
        status = (text, (0, 255, 0) if ok else (0, 0, 255))
        status_until = time.time() + 4.0

    try:
        while True:
            img = capture_image(camera)
            if img is None:
                if cv2.waitKey(500) & 0xFF in (ord("q"), 27):
                    break
                continue
            if not intrinsics_saved:
                save_intrinsics(camera, root, img.shape)
                intrinsics_saved = True
                h, w = img.shape[:2]
                cv2.resizeWindow(win, args.window_width, int(args.window_width * h / w))

            gray = to_gray(img)
            detection = detect_charuco(detector, gray)
            pose, _, _ = robot.latest()
            shown = status if time.time() < status_until else None
            vis = draw_overlay(img, detection, pose, robot.connected, len(dataset.rows), args.min_corners, shown,
                               robot.steady)
            cv2.imshow(win, vis)

            key = cv2.waitKey(50) & 0xFF
            if key in (ord("q"), ord("Q"), 27):
                break
            if key in (ord("b"), ord("B")):
                check_board_variants(gray)
                say("", "board check: see terminal", True)
            elif key in (ord("d"), ord("D")):
                removed = dataset.remove_last()
                if removed is None:
                    say("삭제할 데이터가 없습니다.", "nothing to undo", False)
                else:
                    say(f"{removed}번 쌍 삭제", f"deleted #{removed}", True)
            elif key in (ord(" "), 13):
                say("저장 시도 중...", "saving...", True)
                if detection[4] < args.min_corners:
                    say(f"코너가 {detection[4]}개뿐입니다 (최소 {args.min_corners}개). 저장하지 않습니다.",
                        f"NOT saved: corners {detection[4]} < {args.min_corners}", False)
                    continue
                pose, raw, _ = robot.get_fresh_pose()
                if pose is None:
                    say("로봇 pose가 없습니다. 저장하지 않습니다.",
                        "NOT saved: no robot pose (robot not connected?)", False)
                    continue
                if robot.steady is False:
                    say("로봇이 움직이는 중입니다. 완전히 멈춘 뒤 다시 저장하세요.",
                        "NOT saved: robot moving", False)
                    continue
                img = capture_image(camera)
                if img is None:
                    say("촬영 실패. 저장하지 않습니다.", "NOT saved: capture failed", False)
                    continue
                gray = to_gray(img)
                detection = detect_charuco(detector, gray)
                if detection[4] < args.min_corners:
                    say("다시 찍은 사진에서 코너가 부족합니다. 저장하지 않습니다.",
                        "NOT saved: board lost on re-capture", False)
                    continue
                similar_pose_warning(pose, dataset.poses(), 5.0, 20.0)
                vis = draw_overlay(img, detection, pose, True, len(dataset.rows) + 1, args.min_corners)
                idx = dataset.add(img, vis, pose, raw, detection[4])
                say(f"{idx}번 쌍 저장: pose={pose}, corners={detection[4]}",
                    f"SAVED #{idx} (corners {detection[4]})", True)
                print_diversity(dataset.poses())
    finally:
        robot.stop()
        cv2.destroyAllWindows()
        camera.disconnect()
        print(f"\n종료. 저장된 쌍: {len(dataset.rows)} -> {root.resolve()}")


if __name__ == "__main__":
    main()
