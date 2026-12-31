"""로봇과 카메라의 보정·설정 도구. code에서 실행한다.

  python tools/setup_tools.py robot                dice_pick 값으로 실제 장비 설정 파일을 만든다
  python tools/setup_tools.py intrinsics           카메라 내부값을 intrinsics.json에 저장한다
  python tools/setup_tools.py floor                빈 작업대를 찍어 captures/floor_depth.tiff에 저장한다
  python tools/setup_tools.py handeye [real|solve] 손목 카메라 위치를 구해 eye_in_hand.json에 저장한다
  python tools/setup_tools.py home [real]          촬영 대기 자세와 T_base_cam.json을 저장한다
  python tools/setup_tools.py place [class]        놓을 곳을 place.json에 저장한다
  python tools/setup_tools.py move [real ...]      물체 위로 로봇을 보낸다. real이면 실제 로봇이 움직인다
  python tools/setup_tools.py offset [sample]      자로 잰 오차로 offset.json을 만든다
  python tools/setup_tools.py help 도구이름        그 도구의 자세한 설명을 보여 준다
"""

import csv
import json
import math
import sys
from datetime import date, datetime
from pathlib import Path

import cv2
import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parent.parent / folder) for folder in ("camera", "robot")]
import dice_pick
import robot_io

HAND_EYE_PATH = Path("config/eye_in_hand.json")  # 있으면 카메라가 손목에 달린 것으로 보고 real 실행에서 T_base_cam.json도 만든다
EXTRINSIC_PATH = Path("config/T_base_cam.json")
BASE_PATH = Path("captures/base_target.json")  # 2_to_base.py가 T_base_cam.json으로 계산한 물체 자리. T_base_cam.json을 새로 저장하면 지운다
OFFSET_PATH = Path("config/offset.json")  # setup_tools.py offset가 그 자리로 간 5회의 오차로 만든 보정값. base_target.json과 함께 지운다
MOVE_LOG = Path("captures") / "move_log.csv"  # setup_tools.py move의 이동 기록. setup_tools.py offset가 여기서 5회를 읽으므로 T_base_cam.json을 새로 저장하면 이름을 바꿔 둔다
TEMPLATE_PATH = Path("config/robot_template.json")  # 실제 장비 robot.json 양식. real 실행에서 robot.json이 없거나 연습 파일이면 이것으로 만든다
INTRINSICS_PATH = Path("config/intrinsics.json")
FLOOR_PATH = Path("captures/floor_depth.tiff")  # setup_tools.py floor가 홈 포즈에서 찍은 빈 작업대 depth
TABLE_MARGIN_MM = 40.0  # 손가락 끝은 작업대 면에서 이만큼 위까지만 내려간다. 강사 장비 값(z_min 38 mm, 작업대 면 −2 mm)의 차이
VERTICAL_TOL_DEG = 2.0  # 끝단 Z축이 바로 아래(−Z)에서 이 각도 안이면 수직으로 본다
TOOL_CAM_MIN_MM = 10.0  # 카메라는 끝단에서 이보다 멀리 달려 있다. 이동 성분이 모두 이보다 작으면 m 단위로 적힌 것으로 본다


def pose_matrix(pose: robot_io.Pose) -> np.ndarray:
    """끝단 위치·자세 → 4×4 T_base_tool. 자세는 베이스 X, Y, Z축 차례로 rx, ry, rz만큼 돈다(R = Rz @ Ry @ Rx). D9 setup_tools.py가 보정 계산에 쓴다."""
    rx, ry, rz = (math.radians(a) for a in pose.rotation_deg)
    cx, sx, cy, sy, cz, sz = math.cos(rx), math.sin(rx), math.cos(ry), math.sin(ry), math.cos(rz), math.sin(rz)
    r_x = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    r_y = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    r_z = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    t = np.eye(4)
    t[:3, :3] = r_z @ r_y @ r_x
    t[:3, 3] = (pose.x_mm, pose.y_mm, pose.z_mm)
    return t


def load_flange_cam(joints) -> np.ndarray:
    """eye_in_hand.json의 T_flange_cam을 지금 6번 축 각도(joints[5])에 맞춰 낸다. 6번 축 값이 없는 옛 파일은 그대로 낸다."""
    try:
        data = json.loads(HAND_EYE_PATH.read_text(encoding="utf-8"))
    except ValueError:
        raise SystemExit("eye_in_hand.json이 깨져 있습니다. 받은 파일을 다시 복사하세요. 저장하지 않았습니다.") from None
    t = np.array(data.get("T_flange_cam"), dtype=float)
    if t.shape != (4, 4) or not np.allclose(t[3], [0, 0, 0, 1]):
        raise SystemExit("eye_in_hand.json의 T_flange_cam은 4×4 행렬이고 마지막 줄이 [0, 0, 0, 1]이어야 합니다. 저장하지 않았습니다.")
    if not np.allclose(t[:3, :3] @ t[:3, :3].T, np.eye(3), atol=1e-3) or not np.isclose(np.linalg.det(t[:3, :3]), 1.0, atol=1e-3):
        raise SystemExit("eye_in_hand.json의 T_flange_cam 방향 R(왼쪽 위 3×3)이 회전 행렬이 아닙니다. 저장하지 않았습니다.")
    if np.abs(t[:3, 3]).max() < TOOL_CAM_MIN_MM:
        raise SystemExit(f"eye_in_hand.json의 T_flange_cam 이동 성분이 모두 {TOOL_CAM_MIN_MM:.0f}보다 작습니다. m 단위로 보입니다. 이동 성분이 mm인 파일이 필요합니다. 저장하지 않았습니다.")
    sign, ref, span = data.get("joint6_sign"), data.get("joint6_deg"), data.get("joint6_range_deg")
    if sign is None:
        print("eye_in_hand.json에 6번 축 값(joint6_sign)이 없습니다. 카메라가 플랜지와 함께 도는 것으로 계산합니다. 카메라가 6번 축 앞 링크에 달려 있으면 python tools/setup_tools.py handeye real로 다시 보정하세요.")
        return t
    if sign not in (1, -1, 0) or not isinstance(ref, (int, float)) or not isinstance(span, list) or len(span) != 2:
        raise SystemExit("eye_in_hand.json의 joint6_sign, joint6_deg, joint6_range_deg를 읽지 못했습니다. python tools/setup_tools.py handeye solve로 파일을 다시 만드세요. 저장하지 않았습니다.")
    if sign == 0:
        return t
    joint6 = joints[5]
    if not span[0] - robot_io.HOME_TOL_DEG <= joint6 <= span[1] + robot_io.HOME_TOL_DEG:
        raise SystemExit(f"지금 6번 축 각도 {joint6:.1f}°가 보정 때 찍은 범위 {span[0]:.1f}~{span[1]:.1f}° 밖입니다. 이 각도에서는 카메라 위치를 확인하지 못했습니다. 6번 축을 범위 안으로 돌리거나, 이 각도에서 쌍을 더 찍어 python tools/setup_tools.py handeye real로 다시 보정하세요. 저장하지 않았습니다.")
    turn = math.radians(-sign * (joint6 - ref))  # 6번 축이 보정 때보다 더 돈 만큼 플랜지만 돌았다. 카메라는 그대로다
    back = np.eye(4)
    back[:2, :2] = [[math.cos(turn), -math.sin(turn)], [math.sin(turn), math.cos(turn)]]
    print(f"6번 축: 보정 때 {ref:.1f}°, 지금 {joint6:.1f}°. 그 차이만큼 T_flange_cam을 플랜지 Z축으로 돌려 씁니다(카메라는 6번 축을 따라 돌지 않는다).")
    return back @ t


def wrist_extrinsic(pose: robot_io.Pose, joints) -> np.ndarray:
    """손목 카메라의 T_base_cam = T_base_tool(홈 포즈) @ T_flange_cam. 고정 카메라 보정 파일이 함께 있으면 어느 쪽이 맞는지 알 수 없어 멈춘다."""
    old = json.loads(EXTRINSIC_PATH.read_text(encoding="utf-8")) if EXTRINSIC_PATH.exists() else {}
    if old.get("practice") is False and old.get("setup") == "eye_to_hand":
        raise SystemExit("eye_in_hand.json(손목 카메라)과 고정 카메라로 만든 T_base_cam.json이 함께 있습니다. 카메라가 손목에 달려 있으면 T_base_cam.json을, 고정돼 있으면 eye_in_hand.json을 지운 뒤 다시 실행하세요. 저장하지 않았습니다.")
    t_base_tool = pose_matrix(pose)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, -t_base_tool[2, 2]))))  # 끝단 Z축과 바로 아래(−Z) 사이 각도
    if tilt > VERTICAL_TOL_DEG:
        raise SystemExit(f"끝단이 수직에서 {tilt:.1f}° 기울어 있습니다(허용 {VERTICAL_TOL_DEG:.0f}°). 강사가 펜던트로 rx 180, ry 0에 맞춘 뒤 다시 실행하세요. 저장하지 않았습니다.")
    t_base_cam = np.round(t_base_tool @ load_flange_cam(joints), 6) + 0.0  # + 0.0은 -0.0을 0.0으로 바꾼다
    print(f"손목 카메라: T_base_cam = T_base_tool(홈) @ T_flange_cam. 카메라 위치(베이스) X {t_base_cam[0, 3]:.1f}  Y {t_base_cam[1, 3]:.1f}  Z {t_base_cam[2, 3]:.1f} mm")
    return t_base_cam


def lab_robot_json() -> tuple[dict, bool]:
    """real 실행에서 쓸 robot.json 내용과, 실제 장비 양식에서 새로 만든 것인지. 없거나 연습 파일이면 양식을 쓰고 실제 장비 파일(practice가 true가 아닌 것)은 그대로 쓴다."""
    path = robot_io.ROBOT_PATH
    try:
        data = json.loads(path.read_text(encoding="utf-8")) if path.exists() else None
    except ValueError:
        raise SystemExit("robot.json이 깨져 있습니다. 파일을 지운 뒤 python tools/setup_tools.py home real을 다시 실행하세요.") from None
    fresh = data is None or data.get("practice") is True
    if fresh:
        data = json.loads(TEMPLATE_PATH.read_text(encoding="utf-8"))
    if not data.get("ip"):
        raise SystemExit("robot.json의 ip가 비어 있습니다. 펜던트 SW Configuration → Network에 나오는 로봇 IP를 넣으세요.")
    return data, fresh


def read_real(ip: str) -> tuple[robot_io.Pose, tuple[float, ...]]:
    """실제 로봇의 끝단 자세와 관절값을 읽는다. 로봇은 움직이지 않으므로 robot.json의 안전값이 아직 비어 있어도 읽는다."""
    try:
        robot = robot_io.RealRobot(ip, False)
        try:
            robot.wait_ready()
            return robot.tool_pose(), robot.joints_deg()
        finally:
            robot.close()
    except robot_io.SafetyError as e:
        raise SystemExit(f"로봇 연결 실패: {e} robot.json의 ip({ip})가 펜던트 SW Configuration → Network의 로봇 IP와 같은지 보세요.") from None


def detect_limits(t_base_cam: np.ndarray, pose: robot_io.Pose, tool_offset_mm: float) -> dict | None:
    """손목 카메라가 홈 포즈에서 찍은 빈 작업대로 손가락 끝의 최저 높이와 작업 범위를 정한다. 재료가 없거나 값이 맞지 않으면 None.

    X, Y = 사진 네 귀퉁이가 작업대에 닿는 점을 감싸는 범위. Z = 작업대 면 + TABLE_MARGIN_MM부터 홈 포즈의 손가락 끝 높이까지.
    빈 작업대 depth를 지금 홈 포즈가 아닌 자세에서 찍었으면 값이 틀린다. 코드는 이 차이를 잡지 못한다.
    """
    k = json.loads(INTRINSICS_PATH.read_text(encoding="utf-8")) if INTRINSICS_PATH.exists() else {}
    floor = cv2.imread(str(FLOOR_PATH), cv2.IMREAD_UNCHANGED) if FLOOR_PATH.exists() else None
    if k.get("practice") is not False or floor is None or floor.ndim != 2:
        print(f"작업 범위를 정하지 못했습니다: 실제 카메라의 intrinsics.json(python tools/setup_tools.py intrinsics)과 빈 작업대 depth({FLOOR_PATH.as_posix()}, python tools/setup_tools.py floor)가 필요합니다.")
        return None
    v, u = np.mgrid[0 : floor.shape[0] : 8, 0 : floor.shape[1] : 8]
    z = floor[v, u].astype(float)
    keep = np.isfinite(z) & (z > 0)
    if not keep.any():
        print(f"작업 범위를 정하지 못했습니다: {FLOOR_PATH.as_posix()}에 잰 depth가 없습니다. 빈 작업대를 다시 찍으세요.")
        return None

    def to_base(u, v, z) -> np.ndarray:  # 픽셀과 depth(mm) → 베이스 좌표 (3×N)
        cam = np.stack([(u - k["cx"]) * z / k["fx"], (v - k["cy"]) * z / k["fy"], z, np.ones_like(z)])
        return (t_base_cam @ cam)[:3]

    table_z = float(np.median(to_base(u[keep], v[keep], z[keep])[2]))
    h, w = floor.shape
    corners = to_base(np.array([0.0, w - 1, 0, w - 1]), np.array([0.0, 0, h - 1, h - 1]), np.full(4, float(np.median(z[keep]))))
    z_min, z_max = table_z + TABLE_MARGIN_MM, pose.z_mm - tool_offset_mm
    if z_max <= z_min:
        print(f"작업 범위를 정하지 못했습니다: 홈 포즈의 손가락 끝 높이 Z {z_max:.1f} mm가 최저 높이 Z {z_min:.1f} mm(작업대 면 Z {table_z:.1f} + {TABLE_MARGIN_MM:.0f}) 이하입니다. robot.json의 tool_offset_mm({tool_offset_mm:.0f})과 빈 작업대 depth를 찍은 자세를 확인하세요.")
        return None
    box = {"x": [round(float(corners[0].min()), 1), round(float(corners[0].max()), 1)], "y": [round(float(corners[1].min()), 1), round(float(corners[1].max()), 1)], "z": [round(z_min, 1), round(z_max, 1)]}
    print(f"작업대 면 Z {table_z:.1f} mm → 최저 높이 {box['z'][0]} mm, 작업 범위 X {box['x'][0]}~{box['x'][1]}  Y {box['y'][0]}~{box['y'][1]}  Z {box['z'][0]}~{box['z'][1]} mm (손가락 끝 기준, tool_offset_mm {tool_offset_mm:.0f})")
    return {"z_min_mm": box["z"][0], "workspace_mm": box}


def save_home(real: bool, joints: tuple[float, ...], pose: robot_io.Pose, vertical: bool, found: dict | None = None) -> None:
    """robot.json에 홈 포즈를 저장한다. 연습 실행은 실제 장비 값 파일(practice가 true가 아닌 것)을 덮지 않는다.

    vertical(끝단이 수직인 것을 확인했다)이면 tool_rotation_deg를 지금 자세로 바꾼다(홈 포즈를 다시 저장하면 경로 자세도 새 홈 포즈를 따른다). found(detect_limits 결과)가 있으면 함께 적는다.
    """
    robot_path = robot_io.ROBOT_PATH
    data = json.loads(robot_path.read_text(encoding="utf-8"))
    if not real and data.get("practice") is not True:
        print(f"저장하지 않음: {robot_path.as_posix()} (실제 장비 값 파일입니다. 연습 자세의 값으로 덮지 않습니다. 실제 로봇에서 저장하려면 python tools/setup_tools.py home real)")
        return
    old_home = data.get("home_joints_deg")
    if old_home and max(abs(a - b) for a, b in zip(joints, old_home)) > robot_io.HOME_TOL_DEG:
        print("홈 포즈가 바뀌었습니다. 손목 카메라면 D5 바닥 depth와 촬영부터 다시 하고, 고정 카메라면 새 자세에서 로봇 팔이 사진에 찍히지 않는지 확인하세요.")
    data["home_joints_deg"] = [round(a, 3) for a in joints]
    data["home_tool_pose"] = [round(a, 2) for a in (pose.x_mm, pose.y_mm, pose.z_mm, *pose.rotation_deg)]
    if vertical:
        data["tool_rotation_deg"] = [round(a, 2) for a in pose.rotation_deg]
    data.update(found or {})
    robot_path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"저장: {robot_path.as_posix()} (home_joints_deg, home_tool_pose)")
    if real and (data.get("z_min_mm") is None or None in (data.get("workspace_mm") or {}).get("x", [None])):
        print("robot.json의 z_min_mm, workspace_mm이 아직 비어 있습니다. 이 값을 채우기 전에는 실제 로봇이 움직이지 않습니다. 위 안내대로 준비한 뒤 python tools/setup_tools.py home real을 다시 실행하세요.")


def remove_stale() -> None:
    """옛 T_base_cam.json으로 만든 base_target.json과 offset.json을 지우고, 옛 이동 기록 move_log.csv는 이름을 바꿔 둔다. 못 하면 멈춘다.

    이동 기록을 그대로 두면 setup_tools.py offset가 옛 5회로 offset.json을 다시 만든다.
    """
    if MOVE_LOG.exists():  # 먼저 한다. 여기서 멈추면 아무 파일도 지우지 않은 상태다
        kept = MOVE_LOG.with_name(f"move_log_old_{datetime.now():%m%d_%H%M%S}.csv")
        try:
            MOVE_LOG.rename(kept)
        except OSError:
            raise SystemExit(f"{MOVE_LOG.as_posix()}의 이름을 바꾸지 못했습니다. 이 파일을 연 프로그램(엑셀 등)을 닫고 다시 실행하세요. 저장하지 않았습니다.") from None
        print(f"옮김: {MOVE_LOG.as_posix()} → {kept.name} (옛 T_base_cam.json으로 한 이동 기록입니다. 저장이 끝나면 실습 4의 5회를 다시 하고 setup_tools.py의 ERROR_DX_MM, ERROR_DY_MM도 새로 잰 값으로 바꾸세요.)")
    for path, redo in ((BASE_PATH, "python robot/2_to_base.py를 다시 실행하세요"), (OFFSET_PATH, "실습 4의 5회 측정과 python tools/setup_tools.py offset를 다시 하세요")):
        if not path.exists():
            continue
        try:
            path.unlink()
        except OSError:
            raise SystemExit(f"{path.name}을 지우지 못했습니다. 이 파일을 연 프로그램을 닫고 다시 실행하세요. 저장하지 않았습니다.") from None
        print(f"지움: {path.name} (옛 T_base_cam.json으로 만든 값입니다. 저장이 끝나면 {redo}.)")

def main_home() -> None:
    """D6 실습 1 — 지금 로봇 자세를 홈 포즈로 robot.json에 저장한다.

홈 포즈 = 사진을 찍는 로봇 자세. 카메라는 로봇 손목에 달려 있어(eye-in-hand) 로봇이 움직이면 카메라도 움직인다.
그래서 사진과 T_base_cam은 같은 로봇 자세(홈 포즈)에서 찍고 계산한 것이어야 한다. 이동은 늘 이 자세에서 시작하고 끝난다.
강사가 펜던트로 끝단이 수직으로 아래를 보고 작업 범위가 화면에 다 들어오는 자세를 잡아 두었다.
손-눈 보정 결과 eye_in_hand.json(python tools/setup_tools.py handeye real이 만든다)을 code에 두고 real로 실행하면
T_base_cam = T_base_tool(홈 포즈) @ T_flange_cam을 계산해 T_base_cam.json도 만든다("setup": "eye_in_hand").
T_flange_cam은 카메라 → 플랜지 행렬(mm)이다. 펜던트의 TCP 설정이 0이라 로봇이 보고하는 끝단 자세가 플랜지 자세이므로 T_tcp_cam이 아니라 이 값을 쓴다.
카메라는 6번 축 앞 링크에 달려 있어 6번 축을 돌려도 따라 돌지 않는다. 그래서 홈 포즈의 6번 축 각도가 보정 때(joint6_deg)와 다르면
그 차이만큼 T_flange_cam을 플랜지 Z축으로 되돌려 쓴다(joint6_sign). 홈 포즈의 6번 축 각도는 보정 때 찍은 범위(joint6_range_deg) 안이어야 한다.

실행: python tools/setup_tools.py home         연습 로봇이 서 있는 자세로 저장
      python tools/setup_tools.py home real    실제 로봇 (상태만 읽는다. 로봇은 움직이지 않고 펜던트 스크립트도 필요 없다)
필요: robot.json (연습이면 0_make_sample.py가 만든다. real이면 robot_template.json으로 이 코드가 만든다)
결과: robot.json의 home_joints_deg, home_tool_pose. eye_in_hand.json이 있고 real이면 T_base_cam.json도
      T_base_cam.json을 새로 저장하기 전에 옛 base_target.json과 offset.json을 지운다. 옛 T_base_cam으로 계산한 자리와 보정값으로 로봇이 가지 않게 2_to_base.py부터 다시 하게 한다
      그때 intrinsics.json과 D5 빈 작업대 depth(captures/floor_depth.tiff)가 있으면 robot.json의 z_min_mm, workspace_mm도 채운다
연습 실행(인자 없음)은 실제 장비 값 파일(practice가 false인 robot.json)을 덮어쓰지 않는다. 화면에 읽은 값만 보여 준다.
    """
    if sys.argv[1:] not in ([], ["real"]):
        raise SystemExit(f"모드는 소문자 real만 쓴다. '{' '.join(sys.argv[1:])}'는 쓸 수 없다. 연습은 python tools/setup_tools.py home, 실제 장비는 python tools/setup_tools.py home real")
    real = sys.argv[1:] == ["real"]
    if not Path("tools/setup_tools.py").exists():
        raise SystemExit("터미널이 code 폴더가 아닙니다. cd code로 옮긴 뒤 다시 실행하세요.")
    if real:
        data, fresh = lab_robot_json()
        pose, joints = read_real(data["ip"])
    else:
        pose, joints = robot_io.read_now(False, robot_io.load_limits())
    print(f"지금 끝단: X {pose.x_mm:.1f}  Y {pose.y_mm:.1f}  Z {pose.z_mm:.1f} mm  자세 ({', '.join(f'{a:.1f}' for a in pose.rotation_deg)})°")
    print(f"지금 관절: ({', '.join(f'{a:.1f}' for a in joints)})°")
    old = json.loads(EXTRINSIC_PATH.read_text(encoding="utf-8")) if EXTRINSIC_PATH.exists() else {}
    if real and not HAND_EYE_PATH.exists() and old.get("setup") == "eye_in_hand":  # 홈 포즈만 바꾸고 옛 행렬을 남기지 않게 막는다
        raise SystemExit("T_base_cam.json은 손목 카메라로 만든 파일인데 code에 eye_in_hand.json이 없습니다. 홈 포즈를 다시 저장하면 이 행렬도 다시 만들어야 합니다. eye_in_hand.json을 code에 두고 다시 실행하세요. 저장하지 않았습니다.")
    t_base_cam = wrist_extrinsic(pose, joints) if real and HAND_EYE_PATH.exists() else None
    if t_base_cam is not None:  # 새 값을 저장하기 전에 지운다. 지우지 못하면 여기서 멈춰 새 행렬과 옛 자리, 옛 보정값이 함께 남지 않는다
        remove_stale()
    if real and fresh:  # 로봇에 연결되고 검사를 통과한 뒤에만 연습 파일을 실제 장비 파일로 바꾼다
        robot_io.ROBOT_PATH.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"robot.json을 실제 장비 양식(robot_template.json)으로 만들었습니다. 로봇 IP {data['ip']}")
    found = detect_limits(t_base_cam, pose, float(data.get("tool_offset_mm") or 0.0)) if t_base_cam is not None else None
    save_home(real, joints, pose, t_base_cam is not None, found)
    if t_base_cam is not None:
        EXTRINSIC_PATH.write_text(json.dumps({"practice": False, "setup": "eye_in_hand", "date": date.today().isoformat(), "T_base_cam": t_base_cam.tolist()}, indent=2), encoding="utf-8")
        print("저장: T_base_cam.json (손목 카메라, setup eye_in_hand)")


APP_DIR = Path(__file__).resolve().parent.parent
CALIB_DIR = APP_DIR / "config" / "calib"
BOARD_PATH = Path("config/calib_board.json")
MIN_PAIRS = 3
ROTATION_MIN_DEG = 10.0  # 앞 자세와 회전 차이가 이보다 작으면 경고(측정 제안)
JOINT6_SIGNS = (1, -1, 0)  # 6번 축 각도가 늘 때 플랜지가 플랜지 Z축으로 도는 방향(+, −). 0은 카메라가 플랜지와 함께 도는 경우
CHARUCO_DICTS = ("DICT_5X5_1000", "DICT_4X4_1000", "DICT_6X6_1000", "DICT_7X7_1000")  # 작은 사전(_50, _100, _250)은 _1000의 앞부분이라 함께 찾는다
CHARUCO_MIN_CORNERS = 6
SWAP_XY = np.array([[0.0, 1, 0, 0], [1, 0, 0, 0], [0, 0, -1, 0], [0, 0, 0, 1]])  # 가로와 세로를 바꿔 찾은 보드 좌표를 입력한 방향으로 돌린다


def load_board(path: Path = BOARD_PATH) -> dict:
    """calib_board.json을 읽는다. 칸 수와 칸 크기가 양수가 아니면 멈춘다."""
    if not path.exists():
        raise ValueError(f"{path.name}이 없습니다. 보드의 안쪽 모서리 수(cols, rows)와 칸 한 변 mm(square_mm)를 적어 두세요.")
    board = json.loads(path.read_text(encoding="utf-8"))
    if board.get("type") not in ("chessboard", "charuco"):
        raise ValueError(f"{path.name}의 type은 chessboard나 charuco여야 합니다.")
    if not (isinstance(board.get("cols"), int) and isinstance(board.get("rows"), int) and board["cols"] >= 3 and board["rows"] >= 3):
        raise ValueError(f"{path.name}의 cols, rows는 3 이상의 정수여야 합니다(체스보드는 안쪽 모서리 수, ChArUco는 칸 수).")
    if not isinstance(board.get("square_mm"), (int, float)) or board["square_mm"] <= 0:
        raise ValueError(f"{path.name}의 square_mm는 0보다 큰 숫자(mm)여야 합니다.")
    if board["type"] == "charuco" and not (isinstance(board.get("marker_mm"), (int, float)) and 0 < board["marker_mm"] < board["square_mm"]):
        raise ValueError(f"{path.name}의 marker_mm는 0보다 크고 square_mm보다 작은 숫자(mm)여야 합니다.")
    return board


def corner_grid(board: dict) -> tuple[int, int]:
    """안쪽 모서리 수(가로, 세로). ChArUco의 cols, rows는 칸 수라 하나씩 적다."""
    less = 1 if board.get("type") == "charuco" else 0
    return board["cols"] - less, board["rows"] - less


def _charuco_points(gray: np.ndarray, board: dict) -> tuple[np.ndarray, np.ndarray, bool] | None:
    """ChArUco 보드에서 보이는 모서리의 (보드 좌표 mm, 사진 좌표, 가로와 세로를 바꿔 찾았는가). 6개가 안 보이면 None.

    마커 번호가 놓인 방향은 보드를 봐서는 알 수 없어 입력한 가로, 세로와 바꾼 것을 모두 찾아본다.
    """
    square = board["square_mm"]
    for name in CHARUCO_DICTS:
        for swap in (False, True):
            size = (board["rows"], board["cols"]) if swap else (board["cols"], board["rows"])
            grid = cv2.aruco.CharucoBoard(size, square, board["marker_mm"], cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name)))
            for legacy in (False, True):
                grid.setLegacyPattern(legacy)
                corners, ids, _, _ = cv2.aruco.CharucoDetector(grid).detectBoard(gray)
                if ids is not None and len(ids) >= CHARUCO_MIN_CORNERS:
                    return (grid.getChessboardCorners()[ids.ravel()] - (square, square, 0)).astype(np.float32), corners, swap
    return None


def _pose_matrix(flange_pose) -> np.ndarray:
    """플랜지 자세 [x, y, z, rx, ry, rz] → 4×4 T_base_flange. D6 setup_tools.py home의 pose_matrix를 그대로 쓴다."""
    x, y, z, rx, ry, rz = (float(v) for v in flange_pose)
    return pose_matrix(robot_io.Pose(x, y, z, (rx, ry, rz)))


def find_board(gray: np.ndarray, board: dict, k: np.ndarray, dist: np.ndarray | None = None) -> np.ndarray | None:
    """회색 사진에서 보드를 찾아 T_cam_board(4×4, 이동 mm)를 낸다. 못 찾으면 None.

    보드 좌표는 첫 안쪽 모서리가 원점, X는 cols 방향, Y는 rows 방향, Z는 보드 면에 수직이다.
    체스보드는 모든 안쪽 모서리가 보여야 하고, ChArUco는 보이는 모서리만 쓴다.
    """
    swap = False
    if board.get("type") == "charuco":
        seen = _charuco_points(gray, board)
        if seen is None:
            return None
        obj, corners, swap = seen
    else:
        size = (board["cols"], board["rows"])
        found, corners = cv2.findChessboardCorners(gray, size)
        if not found:
            return None
        corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
        obj = np.zeros((size[0] * size[1], 3), np.float32)
        obj[:, :2] = np.mgrid[0 : size[0], 0 : size[1]].T.reshape(-1, 2) * board["square_mm"]
    dist = np.zeros(5) if dist is None else dist
    ok, rvec, tvec = cv2.solvePnP(obj, corners, np.asarray(k, dtype=float), dist)
    if not ok:
        return None
    t = np.eye(4)
    t[:3, :3] = cv2.Rodrigues(rvec)[0]
    t[:3, 3] = tvec.ravel()
    return t @ SWAP_XY if swap else t


def save_pair(flange_pose, t_cam_board: np.ndarray, image: np.ndarray | None = None, calib_dir: Path = CALIB_DIR, joints_deg=None) -> str:
    """한 쌍을 pair_NNN.json(과 pair_NNN.png)으로 저장하고 이름(pair_NNN)을 돌려준다. joints_deg(관절 6개 °)는 손목 카메라 보정에서만 넣는다."""
    calib_dir.mkdir(parents=True, exist_ok=True)
    number = max((int(p.stem[5:]) for p in calib_dir.glob("pair_[0-9][0-9][0-9]*.json")), default=0) + 1
    name = f"pair_{number:03d}"
    if image is not None:
        cv2.imwrite(str(calib_dir / f"{name}.png"), image)
    data = {"flange_pose": [float(v) for v in flange_pose], "T_cam_board": np.asarray(t_cam_board, dtype=float).tolist()}
    if joints_deg is not None:
        data["joints_deg"] = [float(v) for v in joints_deg]
    (calib_dir / f"{name}.json").write_text(json.dumps(data, indent=2), encoding="utf-8")
    return name


def load_pairs(calib_dir: Path = CALIB_DIR) -> list[dict]:
    """저장된 쌍을 이름순으로 읽는다. 각 쌍은 {name, flange_pose(6), T_cam_board(4×4 배열)}. 파일에 joints_deg가 있으면 그것도 넣는다."""
    pairs = []
    for path in sorted(calib_dir.glob("pair_*.json")):
        data = json.loads(path.read_text(encoding="utf-8"))
        pair = {"name": path.stem, "flange_pose": data["flange_pose"], "T_cam_board": np.array(data["T_cam_board"], dtype=float)}
        if "joints_deg" in data:
            pair["joints_deg"] = data["joints_deg"]
        pairs.append(pair)
    return pairs


def _inv(t: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = t[:3, :3].T
    out[:3, 3] = -t[:3, :3].T @ t[:3, 3]
    return out


def _angle_deg(r: np.ndarray) -> float:
    return float(np.degrees(np.arccos(np.clip((np.trace(r) - 1) / 2, -1.0, 1.0))))


def _mean_rotation(rs: list[np.ndarray]) -> np.ndarray:
    u, _, vt = np.linalg.svd(sum(rs))
    return u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt


def _calibrate(gripper: list[np.ndarray], pairs: list[dict]) -> np.ndarray:
    """cv2.calibrateHandEye(PARK) 한 번. gripper는 쌍마다의 「손」 자세(4×4), 결과는 카메라 → 손이 붙은 쪽 행렬.

    방법은 PARK. 기본값 TSAI는 모사 잡음(0.5 mm, 0.2°) 15쌍에서 위치가 12~141 mm 어긋났고 PARK는 1.3 mm 안이었다.
    """
    r_cam, t_cam = cv2.calibrateHandEye(
        [g[:3, :3] for g in gripper],
        [g[:3, 3].reshape(3, 1) for g in gripper],
        [p["T_cam_board"][:3, :3] for p in pairs],
        [p["T_cam_board"][:3, 3].reshape(3, 1) for p in pairs],
        method=cv2.CALIB_HAND_EYE_PARK,
    )
    t = np.eye(4)
    t[:3, :3] = r_cam
    t[:3, 3] = t_cam.ravel()
    return t


def _spread(pairs: list[dict], poses: list[np.ndarray]) -> list[dict]:
    """모든 쌍에서 같아야 하는 자세(poses)가 평균에서 벗어난 정도를 쌍마다 [{name, mm, deg}]로 낸다."""
    mean_t = np.mean([t[:3, 3] for t in poses], axis=0)
    mean_r = _mean_rotation([t[:3, :3] for t in poses])
    return [
        {"name": p.get("name", f"pair_{i + 1:03d}"), "mm": float(np.linalg.norm(t[:3, 3] - mean_t)), "deg": _angle_deg(mean_r.T @ t[:3, :3])}
        for i, (p, t) in enumerate(zip(pairs, poses, strict=True))
    ]


def _rz(deg: float) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = cv2.Rodrigues(np.array([0.0, 0.0, np.radians(deg)]))[0]
    return t


def _joint6(pairs: list[dict]) -> list[float]:
    if any(len(p.get("joints_deg") or ()) != 6 for p in pairs):
        raise ValueError("손목 카메라 보정에는 쌍마다 관절 각도 6개(joints_deg)가 필요합니다. D6에서 python tools/setup_tools.py handeye real로 찍은 쌍을 쓰세요.")
    return [float(p["joints_deg"][5]) for p in pairs]


def solve_wrist(pairs: list[dict]) -> dict:
    """손목 카메라(eye-in-hand) 보정. 쌍 3개 이상으로 카메라 자세와 쌍별 보드 자세(T_base_board), 오차를 구한다.

    보드는 작업대에 놓여 움직이지 않고 카메라가 로봇과 함께 움직인다. 카메라가 6번 축 앞 링크에 달려 있으면
    6번 축을 돌려도 카메라는 그대로고 플랜지만 돈다. 그래서 쌍마다 6번 축이 첫 쌍보다 더 돈 각도를 플랜지 자세에서
    되돌린 자세(T_base_flange @ Rz(−부호 × 각도 차))를 「손」으로 쓴다. 플랜지 Z축이 6번 축이라고 본다.
    부호는 JOINT6_SIGNS 세 가지를 모두 계산해 보정 오차가 가장 작은 것을 고른다. by_sign은 부호마다의 오차(mm)다.
    T_flange_cam은 6번 축이 joint6_deg(첫 쌍의 각도)일 때의 카메라 → 플랜지 행렬이다.
    보정 오차 = 쌍마다 T_base_board = 손 @ T_flange_cam @ T_cam_board를 다시 계산했을 때 평균에서 흩어진 정도(이동 mm, 회전 °).
    similar = 앞 쌍과 카메라 방향 차이가 ROTATION_MIN_DEG 미만인 쌍 [{name, deg}].
    """
    if len(pairs) < MIN_PAIRS:
        raise ValueError(f"보정에는 쌍이 {MIN_PAIRS}개 이상 필요합니다. 지금 {len(pairs)}개입니다. 자세를 바꿔 더 찍으세요.")
    q6 = _joint6(pairs)
    flanges = [_pose_matrix(p["flange_pose"]) for p in pairs]
    tried = {}
    for sign in JOINT6_SIGNS:
        hands = [f @ _rz(-sign * (q - q6[0])) for f, q in zip(flanges, q6, strict=True)]
        x = _calibrate(hands, pairs)
        boards = [h @ x @ p["T_cam_board"] for h, p in zip(hands, pairs, strict=True)]
        tried[sign] = (x, boards, _spread(pairs, boards))
    by_sign = {sign: max(q["mm"] for q in per_pair) for sign, (_, _, per_pair) in tried.items()}
    sign = min(by_sign, key=by_sign.get)
    x, boards, per_pair = tried[sign]
    turns = [_angle_deg(a["T_cam_board"][:3, :3] @ b["T_cam_board"][:3, :3].T) for a, b in zip(pairs, pairs[1:])]
    return {
        "T_flange_cam": x,
        "T_base_board": boards,
        "joint6_deg": q6[0],
        "joint6_sign": sign,
        "joint6_range_deg": [min(q6), max(q6)],
        "by_sign": by_sign,
        "err_mm": by_sign[sign],
        "err_deg": max(q["deg"] for q in per_pair),
        "per_pair": per_pair,
        "similar": [{"name": p.get("name", f"pair_{i + 2:03d}"), "deg": deg} for i, (p, deg) in enumerate(zip(pairs[1:], turns)) if deg < ROTATION_MIN_DEG],
    }


def save_wrist_result(result: dict, folder: Path = APP_DIR) -> Path:
    """eye_in_hand.json을 쓴다. 옛 파일이 있으면 먼저 eye_in_hand_<YYYYmmdd_HHMMSS>.json으로 이름을 바꿔 남긴다."""
    path = Path(folder) / "config" / "eye_in_hand.json"
    now = datetime.now()
    if path.exists():
        path.rename(path.with_name(f"eye_in_hand_{now:%Y%m%d_%H%M%S}.json"))
    data = {
        "units": "mm",
        "date": now.isoformat(timespec="seconds"),
        "T_flange_cam": np.asarray(result["T_flange_cam"], dtype=float).tolist(),
        "joint6_deg": result["joint6_deg"],
        "joint6_sign": result["joint6_sign"],
        "joint6_range_deg": result["joint6_range_deg"],
        "err_mm": result["err_mm"],
        "err_deg": result["err_deg"],
        "n_pairs": len(result["per_pair"]),
    }
    path.write_text(json.dumps(data, indent=2), encoding="utf-8")
    return path


def _rot_xyz_deg(rng: np.random.Generator, sigma_deg: float) -> np.ndarray:
    """작은 무작위 회전 행렬(축 방향 무작위, 각도 표준편차 sigma_deg)."""
    return cv2.Rodrigues(np.radians(rng.normal(0, sigma_deg, 3)))[0]


def synthetic_wrist_pairs(
    t_flange_cam: np.ndarray, t_base_board: np.ndarray, n: int, sign: int = 1, noise_mm: float = 0.0, noise_deg: float = 0.0, seed: int = 0
) -> list[dict]:
    """손목 카메라 모사 쌍 n개(시험과 연습 모드용). t_flange_cam은 6번 축이 첫 쌍의 각도일 때의 값이다.

    플랜지는 보드 위 300~400 mm에서 아래를 보며 무작위로 기울고(±25°), 6번 축 각도는 쌍마다 ±60° 안에서 다르다.
    카메라 자세 = T_base_flange @ Rz(−sign × 6번 축 각도 차) @ t_flange_cam, T_cam_board = inv(카메라 자세) @ t_base_board에 잡음을 더한다.
    """
    rng = np.random.default_rng(seed)
    center = np.asarray(t_base_board, dtype=float)[:3, 3]
    pairs = []
    for i in range(n):
        x, y, z = center + rng.uniform(-80, 80, 3) + [0.0, 0.0, 350.0]
        rx, ry, rz, q6 = 180.0 + rng.uniform(-25, 25), rng.uniform(-25, 25), rng.uniform(-180, 180), rng.uniform(-60, 60)
        flange_pose = [float(x), float(y), float(z), float(rx), float(ry), float(rz)]
        joints = [0.0, 0.0, 0.0, 0.0, 0.0, float(q6)]
        camera = _pose_matrix(flange_pose) @ _rz(-sign * (q6 - (pairs[0]["joints_deg"][5] if pairs else q6))) @ np.asarray(t_flange_cam, dtype=float)
        t = _inv(camera) @ np.asarray(t_base_board, dtype=float)
        if noise_mm or noise_deg:
            t[:3, :3] = t[:3, :3] @ _rot_xyz_deg(rng, noise_deg)
            t[:3, 3] += rng.normal(0, noise_mm, 3)
        pairs.append({"name": f"pair_{i + 1:03d}", "flange_pose": flange_pose, "joints_deg": joints, "T_cam_board": t})
    return pairs


PAIR_DIR = Path("config/handeye")
PRACTICE_T_FLANGE_CAM = np.array([[0.0, -1.0, 0.0, -100.0], [1.0, 0.0, 0.0, 30.0], [0.0, 0.0, 1.0, 60.0], [0.0, 0.0, 0.0, 1.0]])  # 연습용 정답
PRACTICE_T_BASE_BOARD = np.array([[1.0, 0.0, 0.0, 400.0], [0.0, 1.0, 0.0, 50.0], [0.0, 0.0, 1.0, 5.0], [0.0, 0.0, 0.0, 1.0]])
SIGN_TEXT = {1: "6번 축 각도가 늘면 플랜지가 +Z로 돈다", -1: "6번 축 각도가 늘면 플랜지가 −Z로 돈다", 0: "카메라가 플랜지와 함께 돈다"}


def report(pairs: list[dict]) -> dict:
    """계산하고 쌍마다의 오차, 6번 축 방향마다의 오차, 고른 방향을 찍는다."""
    try:
        result = solve_wrist(pairs)
    except ValueError as e:
        raise SystemExit(str(e)) from None
    print("글로벌 정합: 보드 첫 안쪽 모서리의 로봇 베이스 좌표(mm)")
    print(f"{'쌍':<10}{'6번 축 °':>10}{'X':>10}{'Y':>10}{'Z':>10}{'어긋남 mm':>12}{'°':>8}")
    for p, q, pose in zip(pairs, result["per_pair"], result["T_base_board"], strict=True):
        x, y, z = pose[:3, 3]
        print(f"{q['name']:<10}{p['joints_deg'][5]:>10.1f}{x:>10.2f}{y:>10.2f}{z:>10.2f}{q['mm']:>12.2f}{q['deg']:>8.2f}")
    for sign, mm in result["by_sign"].items():
        print(f"  {SIGN_TEXT[sign]}고 보면: 보정 오차 {mm:.2f} mm")
    low, high = result["joint6_range_deg"]
    print(f"고른 것: {SIGN_TEXT[result['joint6_sign']]}. 보정 오차 {result['err_mm']:.2f} mm, {result['err_deg']:.2f}° ({len(pairs)}쌍)")
    print(f"찍은 6번 축 범위 {low:.1f}~{high:.1f}°. 홈 포즈의 6번 축 각도가 이 범위 안이어야 tools/setup_tools.py home real이 저장한다.")
    for w in result["similar"]:
        print(f"  {w['name']}: 앞 쌍과 카메라 방향 차이가 {w['deg']:.1f}°뿐이다. 더 기울이거나 돌린 자세로 찍으면 오차가 줄어든다.")
    return result


def board_overlay(result: dict, board: dict) -> np.ndarray:
    """쌍별 보드의 안쪽 모서리를 같은 베이스 좌표와 축척으로 겹친다. 쌍별로 중심을 맞추지 않는다."""
    cols, rows = corner_grid(board)
    corners = np.zeros((3, rows * cols))
    corners[:2] = np.mgrid[0:cols, 0:rows].reshape(2, -1) * board["square_mm"]
    poses = np.asarray(result["T_base_board"])
    points = poses[:, :3, :3] @ corners + poses[:, :3, 3:4]
    low, high = points.min(axis=(0, 2)), points.max(axis=(0, 2))
    center = (low + high) / 2
    scale = 540 / max(high - low)
    pixels = np.rint((points - center[:, None]) * scale).astype(np.int32)
    worst = max(range(len(poses)), key=lambda i: result["per_pair"][i]["mm"])
    blue, red = (176, 100, 20), (35, 55, 210)
    image = np.full((680, 1800, 3), 255, np.uint8)
    label = f"Robot base   |   {len(poses)} pairs   |   {scale:.2f} px/mm   |   ring = first corner"
    cv2.putText(image, label, (30, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (40, 40, 40), 2, cv2.LINE_AA)
    label = f"Max position error: {result['per_pair'][worst]['name']}  ({result['err_mm']:.2f} mm)"
    cv2.putText(image, label, (1120, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.8, red, 2, cv2.LINE_AA)
    order = [i for i in range(len(poses)) if i != worst] + [worst]  # 위치 오차가 가장 큰 쌍을 맨 위에 그린다
    for panel, (a, b) in enumerate(((0, 1), (0, 2), (1, 2))):
        left = 600 * panel
        label = f"+{'XYZ'[a]} right, +{'XYZ'[b]} up"
        cv2.putText(image, label, (left + 30, 83), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (40, 40, 40), 2, cv2.LINE_AA)
        for i in order:
            color = red if i == worst else blue
            xy = np.column_stack((left + 300 + pixels[i, a], 380 - pixels[i, b]))
            cv2.polylines(image, [xy[[0, -rows, -1, rows - 1]]], True, color, 1, cv2.LINE_AA)
            for point in xy:
                cv2.circle(image, tuple(point), 2, color, -1, cv2.LINE_AA)
            cv2.circle(image, tuple(xy[0]), 7, color, 2, cv2.LINE_AA)
    return image


def ask_board() -> dict:
    """조에게 보드 종류와 값을 묻는다. 1, 2나 숫자가 아니면 ValueError."""
    kind = input("보드 종류 (1 = ChArUco: 흰 칸마다 마커가 있다, 2 = 체스보드) > ").strip()
    if kind == "1":
        return {"type": "charuco", "cols": int(input("가로 칸 수 > ")), "rows": int(input("세로 칸 수 > ")), "square_mm": float(input("칸 한 변 (mm) > ")), "marker_mm": float(input("마커 한 변 (mm) > "))}
    if kind == "2":
        return {"type": "chessboard", "cols": int(input("안쪽 모서리 가로 수 > ")), "rows": int(input("안쪽 모서리 세로 수 > ")), "square_mm": float(input("칸 한 변 (mm) > "))}
    raise ValueError(kind)


def board_text(board: dict) -> str:
    if board["type"] == "charuco":
        return f"ChArUco 가로 {board['cols']}칸, 세로 {board['rows']}칸, 칸 한 변 {board['square_mm']:g} mm, 마커 한 변 {board['marker_mm']:g} mm"
    return f"체스보드 안쪽 모서리 가로 {board['cols']}, 세로 {board['rows']}, 칸 한 변 {board['square_mm']:g} mm"


def team_board() -> dict:
    """우리 조 보드 값. calib_board.json이 없으면 조에게 보드 종류와 값을 물어 저장하고, 틀린 값이면 다시 묻는다."""
    if BOARD_PATH.exists():
        try:
            board = load_board(BOARD_PATH)
        except (OSError, ValueError) as e:
            raise SystemExit(f"보드 값 파일 {BOARD_PATH.as_posix()}을 읽지 못했습니다({e}). 파일을 지우고 다시 실행하면 값을 다시 묻습니다.") from None
        print(f"보드 값: {board_text(board)}. 우리 조 보드와 다르면 {BOARD_PATH.as_posix()}과 {PAIR_DIR.as_posix()}/의 pair_ 파일을 지우고 다시 실행해 처음부터 찍으세요.")
        return board
    old = len(list(PAIR_DIR.glob("pair_*.json")))
    if old:  # 이 쌍들을 찍을 때의 보드 값을 알 수 없다. 새 값과 섞으면 보정이 틀린다
        raise SystemExit(f"{PAIR_DIR.as_posix()}/에 이미 찍은 쌍이 {old}개 있는데 보드 값 파일이 없습니다. 다른 보드 값이나 옛 카메라 위치에서 찍은 쌍일 수 있어 새 값과 섞어 쓰지 못합니다. pair_ 파일을 지우거나 다른 폴더로 옮긴 뒤 다시 실행해 처음부터 찍으세요.")
    print("우리 조 보정 보드 값을 입력하세요. 칸 수는 세고 길이는 자로 잽니다. 체스보드의 안쪽 모서리 수는 칸 수 − 1입니다.")
    while True:
        try:
            board = ask_board()
        except ValueError:
            print("보드 종류는 1이나 2, 나머지는 숫자만 입력하세요. 칸 수와 모서리 수는 정수입니다.")
            continue
        BOARD_PATH.write_text(json.dumps(board, indent=2), encoding="utf-8")
        try:
            board = load_board(BOARD_PATH)
        except ValueError as e:
            BOARD_PATH.unlink()
            print(f"{e} 다시 입력하세요.")
            continue
        print(f"보드 값 저장: {BOARD_PATH.as_posix()} ({board_text(board)})")
        return board


def camera_matrix() -> np.ndarray:
    k = json.loads(INTRINSICS_PATH.read_text(encoding="utf-8")) if INTRINSICS_PATH.exists() else {}
    if k.get("practice") is not False or not all(isinstance(k.get(key), (int, float)) for key in ("fx", "fy", "cx", "cy")):
        raise SystemExit("실제 카메라의 intrinsics.json이 없습니다. python tools/setup_tools.py intrinsics real을 먼저 실행하세요.")
    return np.array([[k["fx"], 0, k["cx"]], [0, k["fy"], k["cy"]], [0, 0, 1.0]])


def shoot_pairs(board: dict) -> None:
    """Enter마다 보드를 찍고 로봇 자세를 읽어 한 쌍을 저장한다. 이미 있는 쌍 뒤에 이어 붙인다."""
    from mecheye.area_scan_3d_camera import Camera, Frame2DAnd3D
    from mecheye.area_scan_3d_camera_utils import find_and_connect
    from mecheye.shared import show_error

    k = camera_matrix()
    ip = lab_robot_json()[0]["ip"]
    camera = Camera()
    if not find_and_connect(camera):
        raise SystemExit("카메라에 연결하지 못했습니다.")
    try:
        while True:
            count = len(load_pairs(PAIR_DIR))
            if input(f"지금 {count}쌍. 로봇을 다음 자세로 옮기고 멈춘 뒤 Enter (끝내려면 q) > ").strip().lower() == "q":
                return
            frame = Frame2DAnd3D()
            status = camera.capture_2d_and_3d(frame)
            if not status.is_ok():
                show_error(status)
                continue
            color = frame.frame_2d().get_color_image().data()
            t_cam_board = find_board(cv2.cvtColor(color, cv2.COLOR_BGR2GRAY), board, k)
            if t_cam_board is None:
                print("보드 못 찾음: 이 자세는 저장하지 않았습니다. 반사가 없게 자세를 바꾸세요. ChArUco는 안쪽 모서리가 6개 이상 보이면 되고, 체스보드는 사진 안에 다 들어와야 합니다.")
                continue
            pose, joints = read_real(ip)
            name = save_pair([pose.x_mm, pose.y_mm, pose.z_mm, *pose.rotation_deg], t_cam_board, color, PAIR_DIR, joints)
            print(f"저장: {PAIR_DIR.as_posix()}/{name}.json  6번 축 {joints[5]:.1f}°  카메라에서 보드까지 {np.linalg.norm(t_cam_board[:3, 3]):.0f} mm")
    finally:
        camera.disconnect()


def main_handeye() -> None:
    """D6 손-눈 보정 — 손목 카메라가 로봇의 어디에 어떤 방향으로 달렸는지 구해 eye_in_hand.json으로 저장한다.

카메라나 그리퍼를 다시 달았으면 카메라 위치가 바뀌어 옛 eye_in_hand.json을 쓰지 못한다. 그때 이 코드로 다시 구한다.
보정 보드(ChArUco나 체스보드)를 작업대에 놓고 움직이지 않게 한 뒤, 펜던트로 로봇 자세를 바꿔 가며 보드를 찍는다.
한 장마다 「그때의 플랜지 자세와 관절 각도」와 「카메라가 본 보드 자세」를 한 쌍으로 handeye/에 저장한다.
카메라는 6번 축 앞 링크에 달려 있다. 6번 축을 돌리면 플랜지와 그리퍼만 돌고 카메라는 그대로다.
그래서 계산할 때 쌍마다 6번 축이 돈 만큼을 플랜지 자세에서 되돌린다(setup_tools.py의 solve_wrist).
6번 축 각도가 늘 때 플랜지가 어느 쪽으로 도는지는 두 방향을 모두 계산해 오차가 작은 쪽을 고른다.
찍은 쌍의 6번 축 각도가 서로 다를수록 이 방향이 확실해진다. 홈 포즈의 6번 축 각도는 찍은 범위 안이어야 한다.

실행: python tools/setup_tools.py handeye          연습: 모사 쌍 12개로 계산만 해 본다. 파일을 쓰지 않는다
      python tools/setup_tools.py handeye real     실제 장비: Enter마다 한 쌍을 찍고, q로 끝내면 계산해 eye_in_hand.json을 저장한다. 로봇은 움직이지 않는다
      python tools/setup_tools.py handeye solve    handeye/에 있는 쌍으로 계산만 다시 한다(오차가 큰 쌍의 파일을 지운 뒤)
필요: real은 robot.json의 ip, 실제 카메라의 intrinsics.json(python tools/setup_tools.py intrinsics),
      calib_board.json {"type": "charuco", "cols": 칸 수, "rows": 칸 수, "square_mm": 칸 한 변, "marker_mm": 마커 한 변}
      (없으면 real과 solve가 조에게 보드 종류와 값을 물어 만든다. 조마다 자기 보드를 세고 잰 값을 넣는다)
결과: handeye/pair_NNN.json과 png, handeye/board_overlay.png, eye_in_hand.json (옛 파일은 eye_in_hand_<날짜시각>.json으로 남긴다)
다음: 조에서 모든 쌍의 보드 정합을 확인하고 합격한 뒤에만 python tools/setup_tools.py home real로 T_base_cam.json을 만든다
    """
    if sys.argv[1:] not in ([], ["real"], ["solve"]):
        raise SystemExit("실행: python tools/setup_tools.py handeye (연습) | python tools/setup_tools.py handeye real (찍고 계산) | python tools/setup_tools.py handeye solve (계산만)")
    if not Path("tools/setup_tools.py").exists():
        raise SystemExit("터미널이 code 폴더가 아닙니다. cd code로 옮긴 뒤 다시 실행하세요.")
    if not sys.argv[1:]:
        result = report(synthetic_wrist_pairs(PRACTICE_T_FLANGE_CAM, PRACTICE_T_BASE_BOARD, 12, noise_mm=0.5, noise_deg=0.2, seed=0))
        off = np.linalg.norm(result["T_flange_cam"][:3, 3] - PRACTICE_T_FLANGE_CAM[:3, 3])
        print(f"연습: 정답 카메라 위치와 {off:.2f} mm 차이. 파일은 쓰지 않았습니다. 실제 장비에서는 python tools/setup_tools.py handeye real")
        return
    board = team_board()
    if sys.argv[1] == "real":
        shoot_pairs(board)
    result = report(load_pairs(PAIR_DIR))
    overlay = PAIR_DIR / "board_overlay.png"
    if not cv2.imwrite(str(overlay), board_overlay(result, board)):
        raise SystemExit(f"{overlay.as_posix()}을 저장하지 못했습니다. 보정 결과를 갱신하지 않았습니다.")
    print(f"글로벌 정합: {overlay.as_posix()} (빨간색은 위치 오차가 가장 큰 쌍입니다. 불합격 표시가 아닙니다.)")
    path = save_wrist_result(result, Path("."))
    print(f"저장: {path.as_posix()} (T_flange_cam, 6번 축 {result['joint6_deg']:.1f}° 기준). 조에서 정합을 확인하고 합격한 뒤에만 python tools/setup_tools.py home real을 실행하세요.")


SAVE_PATH = Path("config/intrinsics.json")


def main_intrinsics() -> None:
    """D6 실습 1 — 실제 Mech-Eye에서 내부 파라미터(fx, fy, cx, cy)를 읽어 intrinsics.json에 저장한다.

실행: python tools/setup_tools.py intrinsics   (조에서 1명. 만든 파일을 조원에게 나눈다)
depth map의 내부 파라미터(depth camera matrix)를 쓴다. Z와 (u, v)가 depth map 기준이기 때문이다.
D2부터 컬러와 depth map의 픽셀 위치가 서로 맞는다고 가정한다.
결과: intrinsics.json
    """
    from mecheye.area_scan_3d_camera import Camera, CameraIntrinsics
    from mecheye.area_scan_3d_camera_utils import find_and_connect
    from mecheye.shared import show_error

    camera = Camera()
    if not find_and_connect(camera):
        return
    try:
        intrinsics = CameraIntrinsics()
        status = camera.get_camera_intrinsics(intrinsics)
        if not status.is_ok():
            show_error(status)
            return
        m = intrinsics.depth.camera_matrix
        data = {"practice": False, "fx": m.fx, "fy": m.fy, "cx": m.cx, "cy": m.cy}
    finally:
        camera.disconnect()
    SAVE_PATH.write_text(json.dumps(data, indent=2), encoding="utf-8")
    print(f"fx {m.fx:.1f}  fy {m.fy:.1f}  cx {m.cx:.1f}  cy {m.cy:.1f}")
    print("저장:", SAVE_PATH.as_posix())


PLACE_PATH = Path("config/place.json")


def read_old() -> dict | None:
    if not PLACE_PATH.exists():
        return None
    try:
        return json.loads(PLACE_PATH.read_text(encoding="utf-8"))
    except ValueError:
        return None


def main_place() -> None:
    """D7 실습 1 — 놓을 곳에 둔 물체의 베이스 좌표(base_target.json)를 place.json으로 저장한다.

실행: python tools/setup_tools.py place          공통 놓을 곳으로 저장한다(place.json의 x_mm, y_mm, z_mm)
      python tools/setup_tools.py place class    그 물체의 클래스(base_target.json의 name) 전용 놓을 곳으로 저장한다(place.json의 by_class)
순서: 물체를 놓을 곳에 둔다 → python camera/find_cylinder.py → python tools/setup_tools.py place 또는 python tools/setup_tools.py place class
저장한 뒤에는 물체를 집을 자리로 옮기고 D5, D6을 다시 실행한다. 그래야 base_target.json이 집을 자리가 된다.
놓을 곳은 카메라 화면 안이어야 한다. class로 저장한 자리는 그 클래스의 물체만 간다. 다른 클래스는 공통 놓을 곳으로 간다.
    """
    if sys.argv[1:] not in ([], ["class"]):
        raise SystemExit("인자는 없거나 class 하나다. 공통 놓을 곳은 python tools/setup_tools.py place, 클래스 전용은 python tools/setup_tools.py place class")
    by_class = sys.argv[1:] == ["class"]
    if not BASE_PATH.exists():
        raise SystemExit("base_target.json이 없습니다. 물체를 놓을 곳에 두고 D5, D6을 먼저 실행하세요.")
    base = json.loads(BASE_PATH.read_text(encoding="utf-8"))
    practice = base.get("practice") is not False
    old = read_old()
    if old is not None and practice and old.get("practice") is False:
        raise SystemExit("그대로 둠: place.json은 실제 장비 값인데 base_target.json은 연습 파일입니다. 덮어쓰려면 place.json을 지우고 다시 실행하세요.")
    spot = {"x_mm": base["x_mm"], "y_mm": base["y_mm"], "z_mm": base["z_mm"]}
    if old is not None and old.get("practice") is not practice:
        old = None  # 연습 값과 실제 장비 값은 섞지 않는다
    if by_class:
        place = old or {"practice": practice, "name": "놓을 곳", **spot}  # 공통 놓을 곳이 아직 없으면 이 자리를 공통으로도 쓴다
        place.setdefault("by_class", {})[base["name"]] = spot
        print(f"저장: place.json by_class[{base['name']}]  X {spot['x_mm']:.1f}  Y {spot['y_mm']:.1f}  Z {spot['z_mm']:.1f} mm  (클래스 {len(place['by_class'])}개: {', '.join(place['by_class'])})")
    else:
        place = {**(old or {}), "practice": practice, "name": "놓을 곳", **spot}
        print(f"저장: place.json  X {spot['x_mm']:.1f}  Y {spot['y_mm']:.1f}  Z {spot['z_mm']:.1f} mm")
    PLACE_PATH.write_text(json.dumps(place, ensure_ascii=False, indent=2), encoding="utf-8")
    if practice:
        print("연습 파일로 계산한 값입니다. 실제 로봇에는 쓰지 않습니다.")
    print("이제 물체를 집을 자리로 옮기고 python camera/find_cylinder.py를 다시 실행하세요.")


CODE = Path(__file__).resolve().parent.parent

PLACE = CODE / "config" / "place.json"
TRAVEL_Z_MM = 140.0
CALIB_JOINT6_DEG = -77.45
CAMERA_SHIFT_MM = (-5.0, -5.0)
STILL_MM, STILL_DEG = 0.2, 0.1


def read_robot():
    robot = robot_io.RealRobot(dice_pick.ROBOT_IP, bridge=False)
    try:
        robot.wait_ready()
        before, joints, after = dice_pick.flange_now(robot), robot.joints_deg(), dice_pick.flange_now(robot)
    finally:
        robot.close()
    distance, angle = dice_pick.pose_gap(before, after)
    if distance > STILL_MM or angle > STILL_DEG:
        raise SystemExit("로봇이 움직이는 중입니다. 멈춘 뒤 다시 실행하세요.")
    return after, joints


def robot_settings(flange, joints) -> dict:
    limits = dice_pick.LIMITS
    tip = robot_io.to_tip(limits, flange)
    robot_io.check_pose(limits, tip, limits.speed_max_mm_s)
    if tip.z_mm < TRAVEL_Z_MM:
        raise SystemExit(f"지금 손가락 끝 Z {tip.z_mm:.1f} mm가 이동 높이 {TRAVEL_Z_MM:.0f} mm보다 낮습니다. 로봇을 촬영 자세로 옮긴 뒤 다시 실행하세요.")
    x, y, z = limits.workspace_mm
    return {
        "practice": False,
        "ip": limits.ip,
        "z_min_mm": limits.z_min_mm,
        "workspace_mm": {"x": list(x), "y": list(y), "z": [z[0], math.ceil(tip.z_mm)]},
        "speed_max_mm_s": limits.speed_max_mm_s,
        "timeout_s": limits.timeout_s,
        "tool_rotation_deg": [180.0, 0.0, round(flange.rotation_deg[2], 3)],
        "home_joints_deg": [round(a, 3) for a in joints],
        "home_tool_pose": [round(a, 3) for a in (flange.x_mm, flange.y_mm, flange.z_mm, *flange.rotation_deg)],
        "travel_z_mm": TRAVEL_Z_MM,
        "tool_offset_mm": limits.tool_offset_mm,
    }


def camera_settings(flange, joints) -> tuple[dict, dict]:
    hand_eye = np.array(json.loads(dice_pick.HAND_EYE.read_text(encoding="utf-8"))["T_tcp_cam"], dtype=float)
    t_flange_tcp = np.eye(4)
    t_flange_tcp[2, 3] = dice_pick.CALIB_TCP_Z_MM
    back = np.eye(4)
    back[:3, :3] = dice_pick.rotation((0.0, 0.0, CALIB_JOINT6_DEG - joints[5]))
    t_flange_cam = back @ t_flange_tcp @ hand_eye
    t_base_flange = np.eye(4)
    t_base_flange[:3, :3] = dice_pick.rotation(flange.rotation_deg)
    t_base_flange[:3, 3] = (flange.x_mm, flange.y_mm, flange.z_mm)
    t_base_cam = t_base_flange @ t_flange_cam
    t_base_cam[:2, 3] += CAMERA_SHIFT_MM
    today = date.today().isoformat()
    return (
        {"practice": False, "setup": "eye_in_hand", "date": today, "T_base_cam": t_base_cam.tolist()},
        {"date": today, "T_flange_cam": t_flange_cam.tolist()},
    )


def move_old_files() -> None:
    paths = [CODE / name for name in ("config/robot.json", "config/T_base_cam.json", "config/eye_in_hand.json", "config/offset.json", "captures/base_target.json")]
    if PLACE.exists() and json.loads(PLACE.read_text(encoding="utf-8")).get("practice") is not False:
        paths.append(PLACE)
    old = [path for path in paths if path.exists()]
    if not old:
        return
    folder = CODE / "captures" / f"before_real_{datetime.now():%m%d_%H%M%S}"
    folder.mkdir(parents=True)
    for path in old:
        path.rename(folder / path.name)
    print(f"옛 파일을 옮김: {folder}  ({', '.join(path.name for path in old)})")


def main_robot() -> None:
    """D8 실제 장비 준비 — dice_pick에서 원통을 집을 때 쓴 값으로 실제 장비 파일을 만든다.

실행: python tools/setup_tools.py robot
로봇을 촬영 자세(dice_pick의 cycle이 끝난 자세)에 두고 실행한다. 지금 자세가 홈 포즈가 된다.
로봇은 상태만 읽고 움직이지 않는다. 펜던트 스크립트도 필요 없다.
결과: robot.json, T_base_cam.json, eye_in_hand.json
옛 파일과 연습 place.json은 captures/before_real_날짜_시각 폴더로 옮긴다. 실제 장비 place.json은 그대로 둔다.
offset.json은 만들지 않는다. dice_pick은 보정 없이 집었다.
카메라는 6번 축 앞 링크에 달려 있어 6번 축을 돌려도 따라 돌지 않는다. 6번 축이 손-눈 보정 때(CALIB_JOINT6_DEG)보다 더 돈 만큼 카메라 위치를 되돌린다.
CAMERA_SHIFT_MM은 카메라로 구한 X, Y에 더하는 값이다. 12/22~23에 원통과 주사위를 다섯 번 집었을 때 물체가 밀린 거리의 평균(+5.0, +5.0)을 뺀다.
    """
    try:
        flange, joints = read_robot()
        robot = robot_settings(flange, joints)
        camera, hand = camera_settings(flange, joints)
    except (robot_io.SafetyError, OSError) as error:
        raise SystemExit(f"멈춤: {error} 아무 파일도 바꾸지 않았습니다.") from None
    move_old_files()
    for name, data in (("robot.json", robot), ("T_base_cam.json", camera), ("eye_in_hand.json", hand)):
        (CODE / "config" / name).write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"저장: {name}")
    print(f"홈 포즈(플랜지): {robot['home_tool_pose']}")
    if not PLACE.exists():
        print("다음: 원통을 놓을 곳에 두고 python camera/find_cylinder.py, 이어서 python tools/setup_tools.py place를 실행하세요.")


CLEARANCE_MM = 100.0  # 띄우는 높이: 물체 윗면에서 끝단까지 높이(mm). 끝단 길이와 TCP 설정(로봇에 끝단 위치를 알려 주는 설정)은 강사가 확인한다
SPEED_MM_S = 20.0  # robot.json의 speed_max_mm_s 이하
LOW_CLEARANCE_MM = 50.0  # low 이동의 띄우는 높이
KINDS = ("repeat", "low", "offset")  # real 뒤에 붙일 수 있는 이동 종류. 안 붙이면 trial(5회 측정)


def append_log(real: bool, name: str, pose: robot_io.Pose, clearance: float, kind: str) -> None:
    """도착한 이동의 목표 좌표를 move_log.csv 끝에 한 줄 덧붙인다."""
    MOVE_LOG.parent.mkdir(exist_ok=True)
    new_file = not MOVE_LOG.exists()
    with MOVE_LOG.open("a", encoding="utf-8", newline="") as f:
        if new_file:
            f.write("mode,name,x_mm,y_mm,z_mm,clearance_mm,kind\n")
        f.write(f"{'real' if real else 'practice'},{name},{pose.x_mm:.1f},{pose.y_mm:.1f},{pose.z_mm:.1f},{clearance:.1f},{kind}\n")


def parse_args(args: list[str]) -> tuple[bool, str]:
    """(실제 로봇인가, 이동 종류). 이동 종류는 trial(5회 측정) 또는 KINDS 중 하나다."""
    rest = [a for a in args if a != "real"]
    if len(args) - len(rest) > 1 or len(rest) > 1 or any(a not in KINDS for a in rest):
        raise SystemExit(f"모드는 소문자 real만 쓴다. real 뒤에는 {', '.join(KINDS)} 중 하나만 붙일 수 있다. 입력한 인자: '{' '.join(args)}'. 연습은 인자 없이 python tools/setup_tools.py move, 실제 장비는 python tools/setup_tools.py move real")
    return "real" in args, rest[0] if rest else "trial"


def load_offset(real: bool) -> dict:
    """offset.json의 dx_mm, dy_mm. 실제 로봇에는 practice가 false인 값만 쓴다."""
    if not OFFSET_PATH.exists():
        raise SystemExit("offset.json이 없습니다. python tools/setup_tools.py offset를 먼저 실행하세요(연습은 python tools/setup_tools.py offset sample).")
    try:
        data = json.loads(OFFSET_PATH.read_text(encoding="utf-8"))
    except json.JSONDecodeError:
        raise SystemExit("offset.json이 깨져 있습니다. setup_tools.py offset를 다시 실행해 새로 만드세요.") from None
    if not all(isinstance(data.get(k), (int, float)) for k in ("dx_mm", "dy_mm")):
        raise SystemExit("offset.json의 dx_mm, dy_mm가 숫자가 아닙니다. setup_tools.py offset를 다시 실행하세요.")
    if real and data.get("practice") is not False:
        raise SystemExit("offset.json이 연습 값입니다. 실습 4의 자로 잰 5회로 python tools/setup_tools.py offset를 실행해 실제 장비 값을 만드세요.")
    return data


def main_move() -> None:
    """D6 실습 3, 4 — base_target.json의 물체 중심 위 띄우는 높이로 끝단을 보낸다. 내려가서 집지 않는다.

실행: python tools/setup_tools.py move         연습 로봇 (화면 출력만. 아무것도 움직이지 않는다)
      python tools/setup_tools.py move real    실제 로봇 HCR-3A (강사와 함께, 비상정지 버튼 옆에 한 사람)
      real 뒤에 하나를 더 붙이면 이동 종류가 바뀐다(실습 4, 5). 연습 로봇도 같다.
        repeat   같은 자리로 다시 이동 (같은 base_target.json, 반복했을 때 흔들리는 정도)
        low      띄우는 높이를 50 mm로 낮춰 이동 (높이에 따라 ΔX, ΔY가 달라지는지)
        offset   offset.json의 dx_mm, dy_mm를 목표 X, Y에 더해 이동 (setup_tools.py offset가 만든 보정값)
- 이동은 robot_io.move_to 한 곳을 거친다. 이동 전 검사에 실패하면 출발하지 않는다. 제한 시간 초과는 실제 정지를 보장하지 않는다
- 연습 파일(0_make_sample.py가 만든 것)로 계산한 base_target.json으로는 실제 로봇을 움직이지 않는다
필요: base_target.json (2_to_base.py), robot.json(setup_tools.py home가 홈 포즈를 저장한 것)
흐름: 홈 포즈에서 시작(아니면 홈으로 돌려놓고 멈춘다) → 물체 위로 이동 → 자로 잰 뒤 Enter → 곧게 올린 뒤 홈 포즈로 관절 이동
      사진은 로봇이 홈 포즈에 있을 때 찍는다(카메라가 손목에 달려 있어 자세가 다르면 카메라 위치도 다르다). 그래서 시작도 홈이어야 하고, 끝나면 다시 홈에 서 있어야 다음 사진을 찍을 수 있다
결과: 도착하면 captures/move_log.csv에 목표와 이동 종류(kind)를 한 줄 덧붙인다. 제출 파일이다
    """
    real, kind = parse_args(sys.argv[1:])
    if not BASE_PATH.exists():
        raise SystemExit("base_target.json이 없습니다. 2_to_base.py를 먼저 실행하세요(연습은 python robot/2_to_base.py sample).")
    try:
        base = json.loads(BASE_PATH.read_text(encoding="utf-8"))
    except json.JSONDecodeError:
        raise SystemExit("base_target.json이 깨져 있습니다. 2_to_base.py를 다시 실행해 새로 만드세요.") from None
    limits = robot_io.load_limits()
    if real and base.get("practice") is not False:
        raise SystemExit("base_target.json을 연습 파일로 계산했습니다. 실제 장비 intrinsics.json, T_base_cam.json으로 다시 계산하세요.")

    clearance = LOW_CLEARANCE_MM if kind == "low" else CLEARANCE_MM
    x, y = base["x_mm"], base["y_mm"]
    if kind == "offset":
        offset = load_offset(real)
        print(f"보정: 목표 X {x:.1f} → {x + offset['dx_mm']:.1f}  Y {y:.1f} → {y + offset['dy_mm']:.1f} mm  (offset.json {offset['dx_mm']:+.2f}, {offset['dy_mm']:+.2f})")
        x, y = x + offset["dx_mm"], y + offset["dy_mm"]
    pose = robot_io.Pose(x, y, base["z_mm"] + clearance, limits.tool_rotation_deg)
    print(f"목표: {base['name']} 중심 위 {clearance:.0f} mm  X {pose.x_mm:.1f}  Y {pose.y_mm:.1f}  Z {pose.z_mm:.1f} mm" + ("" if kind == "trial" else f"  (이동 종류 {kind})"))
    robot = robot_io.connect(real, limits)
    try:
        if real:
            input("비상정지 버튼 옆에 한 사람이 서 있고 로봇 주변이 비었으면 Enter > ")
        robot_io.require_home(robot, limits)  # 홈이 아니었으면 그 사이 찍은 사진은 쓰지 못한다
        robot_io.move_to(robot, limits, pose, SPEED_MM_S)
        append_log(real, base["name"], pose, clearance, kind)
        print("도착. 끝단 바로 아래와 물체 중심 표시 사이를 자로 잰다(실습 4).")
        if real:
            input("자로 잰 뒤 Enter를 누르면 홈 포즈로 돌아갑니다(관절 이동) > ")
        else:
            print("연습: 자로 재는 단계입니다. Enter를 누른 것으로 보고 홈 포즈로 돌아갑니다.")
        robot_io.move_home(robot, limits)  # 직선 이동은 특이점에 걸릴 수 있어 관절 이동으로 돌아온다
        print("홈 포즈로 돌아왔습니다.")
    except robot_io.SafetyError as e:
        raise SystemExit(f"안전 검사: {e}") from None
    finally:
        robot.close()


# 실습 4: 5회 오차(mm). 끝단 바로 아래 위치 − 물체 중심 + 표시를 자로 잰다. 부호는 작업대의 베이스 +X, +Y 화살표 기준.
# 회 순서대로 5개씩 넣는다. 예: [4.5, 5.0, 3.8, 6.1, 4.9]
ERROR_DX_MM = [None, None, None, None, None]
ERROR_DY_MM = [None, None, None, None, None]
MM_ERROR_PATH = Path("captures") / "mm_error.json"
RULER_STEP_MM = 0.5  # 자 눈금. 보정으로 줄어드는 양이 이보다 작으면 보정 이동 뒤 차이를 자로 읽기 어렵다
CHAIN_PATHS = {"D2": Path("captures/mm_error_d2.json"), "D5": Path("captures/mm_error_d5.json")}
# 연습 값: D5 연습 장면 0~4번의 베이스 X, Y와 가상의 ΔX, ΔY(mm). 자로 잰 값이 아니다
SAMPLE_XY = [(423.8, -34.4), (457.5, -39.1), (463.3, -47.8), (512.0, 59.0), (484.0, 74.4)]
SAMPLE_DX = [3.2, 3.0, 5.0, 5.8, 5.6]
SAMPLE_DY = [2.3, 0.0, 1.2, -1.5, 1.2]


def trial_moves() -> list[dict]:
    """move_log.csv의 실제 장비 5회 측정 이동(kind가 trial이거나 비어 있는 줄)."""
    if not MOVE_LOG.exists():
        return []
    with MOVE_LOG.open(encoding="utf-8", newline="") as f:
        return [r for r in csv.DictReader(f) if r["mode"] == "real" and (r.get("kind") or "trial") == "trial"]


def correction_mm(errors: list[float]) -> float:
    """목표에 더하면 평균 치우침이 없어지는 값(mm)."""
    # TODO(빈칸): t16과 같은 식이다. 평균에 마이너스를 붙인다. -float(np.mean(...))
    # np.mean(리스트)는 평균이다. 예: float(np.mean([1.0, 3.0]))은 2.0이다.
    return -float(np.mean(errors))


def trials(sample: bool) -> tuple[list[str], list[float], list[float]]:
    """5회의 이름, ΔX, ΔY. 실제 장비면 move_log.csv와 setup_tools.py에서 읽는다."""
    if sample:
        return [f"연습 {i}번 (X {x:.0f}, Y {y:.0f})" for i, (x, y) in enumerate(SAMPLE_XY)], SAMPLE_DX, SAMPLE_DY
    moves = trial_moves()[-5:]
    values = ERROR_DX_MM + ERROR_DY_MM
    if len(moves) < 5 or any(v is None for v in values):
        raise SystemExit(f"실습 4의 5회 이동(move_log.csv, 지금 {len(moves)}회)과 setup_tools.py의 ERROR_DX_MM, ERROR_DY_MM 5개씩이 먼저 필요합니다. 연습은 python tools/setup_tools.py offset sample")
    names = [f"회{i + 1} {m['name']} (X {float(m['x_mm']):.0f}, Y {float(m['y_mm']):.0f})" for i, m in enumerate(moves)]
    return names, ERROR_DX_MM, ERROR_DY_MM


def write_files(names: list[str], dx: list[float], dy: list[float], practice: bool) -> list[float]:
    dist = [math.hypot(a, b) for a, b in zip(dx, dy)]
    rows = [{"name": n, "measured_mm": round(d, 2), "reference_mm": 0.0, "error_mm": round(d, 2)} for n, d in zip(names, dist)]
    summary = {
        "day": "D6",
        "what": "끝단을 물체 중심 위로 보낸 5회, 끝단 바로 아래와 물체 중심 표시 사이 거리(자로 잰 ΔX, ΔY의 √합). 기준은 0 mm",
        "unit": "mm",
        "practice": practice,
        "n": len(rows),
        "mean_abs_mm": round(float(np.mean(dist)), 2),
        "max_abs_mm": round(float(np.max(dist)), 2),
        "rows": rows,
    }
    offset = {"dx_mm": round(correction_mm(dx), 2), "dy_mm": round(correction_mm(dy), 2), "n": len(dx), "practice": practice}
    MM_ERROR_PATH.parent.mkdir(exist_ok=True)
    MM_ERROR_PATH.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    OFFSET_PATH.write_text(json.dumps(offset, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"저장: {MM_ERROR_PATH.as_posix()} (평균 {summary['mean_abs_mm']} mm, 최대 {summary['max_abs_mm']} mm), {OFFSET_PATH.as_posix()} (X {offset['dx_mm']:+.2f}, Y {offset['dy_mm']:+.2f} mm)")
    return dist


def show_expected(dx: list[float], dy: list[float], dist: list[float]) -> None:
    """같은 5곳에서 평균 치우침만 빼면 남는 거리. 0이 아니면 그만큼은 자리마다 다른 오차다."""
    cx, cy = correction_mm(dx), correction_mm(dy)
    left = [math.hypot(a + cx, b + cy) for a, b in zip(dx, dy)]
    print(f"보정 전 평균 거리 {np.mean(dist):.1f} mm → 평균 치우침을 빼면 남는 평균 거리(예상) {np.mean(left):.1f} mm, 가장 큰 회 {max(left):.1f} mm")
    if float(np.mean(dist) - np.mean(left)) < RULER_STEP_MM:
        print(f"보정으로 줄어드는 평균 거리가 자 눈금 {RULER_STEP_MM:g} mm보다 작다. 보정 이동 뒤 차이를 자로 읽기 어렵다.")


def show_chain() -> None:
    """D2, D5가 남긴 mm 오차 파일의 평균·최대를 나란히 보여 준다. 오차 사슬 표를 채우는 값이다."""
    for day, path in CHAIN_PATHS.items():
        if not path.exists() and (path.parent / "sample" / path.name).exists():
            path = path.parent / "sample" / path.name  # D2 연습 값은 captures/sample/에 있다
        if not path.exists():
            print(f"{day} 오차 파일({path.as_posix()})이 없어 비교하지 않는다.")
            continue
        data = json.loads(path.read_text(encoding="utf-8"))
        print(f"{day}: {data.get('what')} — 평균 {data.get('mean_abs_mm')} mm, 최대 {data.get('max_abs_mm')} mm (연습 값: {data.get('practice')})")


def main_offset() -> None:
    """D6 실습 5 — 자로 잰 5회 ΔX, ΔY로 오차 파일 captures/mm_error.json과 보정값 offset.json을 만든다. D7 이후가 offset.json을 읽는다.

실행: python tools/setup_tools.py offset          setup_tools.py의 ERROR_DX_MM, ERROR_DY_MM와 captures/move_log.csv의 실제 장비 이동 5회로 만든다
      python tools/setup_tools.py offset sample   연습 값으로 만든다. 결과에 practice true가 붙는다
ΔX, ΔY는 끝단 − 물체 중심이다. 평균이 +4.5 mm면 끝단이 +X 쪽으로 치우친 것이라 목표를 −4.5 mm 옮겨야 한다.
결과: captures/mm_error.json (5회 각각의 거리, 평균, 최대), offset.json (dx_mm, dy_mm: 목표에 더할 값)
captures/mm_error_d2.json, captures/mm_error_d5.json이 있으면 D2 높이 오차, D5 위치 오차와 나란히 보여 준다.
    """
    if sys.argv[1:] not in ([], ["sample"]):
        raise SystemExit("인자는 없거나 sample 하나다. python tools/setup_tools.py offset 또는 python tools/setup_tools.py offset sample")
    if not Path("tools/setup_tools.py").exists():
        raise SystemExit("터미널이 code 폴더가 아닙니다. cd code로 옮긴 뒤 다시 실행하세요.")
    sample = sys.argv[1:] == ["sample"]
    names, dx, dy = trials(sample)
    dist = write_files(names, dx, dy, sample)
    show_expected(dx, dy, dist)
    show_chain()


def main_floor() -> None:
    """빈 작업대의 depth를 captures/floor_depth.tiff에 저장한다. home real이 작업 범위를 정할 때 읽는다.

실행: python tools/setup_tools.py floor
로봇을 홈 포즈에 두고 찍는다. 카메라나 작업대가 움직였으면 다시 찍는다. 로봇은 움직이지 않는다.
    """
    if sys.argv[1:]:
        raise SystemExit("인자가 없습니다. python tools/setup_tools.py floor로 실행하세요.")
    input("로봇이 홈 포즈인지 보고, 작업대 위를 모두 치운 뒤 Enter > ")
    try:
        _, depth, _ = dice_pick.capture()
    except robot_io.SafetyError as error:
        raise SystemExit(f"촬영하지 못했습니다: {error}") from None
    FLOOR_PATH.parent.mkdir(exist_ok=True)
    if not cv2.imwrite(str(FLOOR_PATH), depth):
        raise SystemExit(f"{FLOOR_PATH.as_posix()}를 저장하지 못했습니다.")
    print("저장:", FLOOR_PATH.as_posix())


TOOLS = {
    "robot": main_robot,
    "intrinsics": main_intrinsics,
    "floor": main_floor,
    "handeye": main_handeye,
    "home": main_home,
    "place": main_place,
    "move": main_move,
    "offset": main_offset,
}


def main() -> None:
    args = sys.argv[1:]
    if len(args) == 2 and args[0] == "help" and args[1] in TOOLS:
        print(TOOLS[args[1]].__doc__)
        return
    if not args or args[0] not in TOOLS:
        raise SystemExit(__doc__)
    sys.argv = [sys.argv[0], *args[1:]]
    TOOLS[args[0]]()


if __name__ == "__main__":
    main()
