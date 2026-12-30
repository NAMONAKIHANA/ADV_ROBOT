"""D8 — 그리퍼 DO 신호. 실제 그리퍼는 JRT JEGK-4276P(3지 전동 그리퍼)다.

  grip()     닫기 = 물체를 잡는다. 파지 위치 번호(GRIP_PRESET)의 신호 조합을 켠다
  release()  열기 = 물체를 놓는다. 대기 위치 번호(WAIT_PRESET)의 신호 조합을 켠다
- JEGK는 그리퍼 입력 4개의 켬·끔 조합으로 미리 저장한 위치 번호(대기 1~5, 파지 1~10)를 부른다. 조합은 JRT 신호조합표(WAIT_SIGNALS, GRIP_SIGNALS)이고 교실 JEGK에서 맞는 것을 강사가 확인했다(12/21).
  그래서 DO 하나를 끄는 것으로는 열리지 않는다. 입력이 모두 꺼지면 「명령 없음」이다 [확인 필요]
- 잡는 세기는 이 파일에 없다. JRT GUI(Gripper System Setup)에서 위치 번호마다 설정위치, 속도(%), 토크(%), 입력시간(ms)을 그리퍼에 저장한다.
  물체마다 세기가 달라야 하면 다른 파지 위치 번호에 저장하고 GRIP_PRESET_BY_CLASS로 물체 이름과 번호를 잇는다
- 그리퍼는 입력이 켜지는 순간(상승 엣지)에만 움직인다(12/22 강사 확인). 켜 둔 시간은 상관없다. JRT GUI는 위치 번호를 저장할 때만 쓰고, 실행 중에 그리퍼를 움직이는 것은 DO다.
- 다른 위치 번호로 갈 때는 언제나 DO 네 개를 모두 끈 다음 새 번호의 DO를 켠다(12/22 강사 결정). 두 번호가 같은 DO를 써도 껐다가 켜야 상승 엣지가 생긴다.
  DO는 한 번에 하나씩 바뀐다. 켤 때는 입력 번호가 큰 것부터 켠다. 파지 3번을 입력 1부터 켜면 4번 중 1번만 닫혔다(12/22 실측). 입력 두 개 이상을 켜는 번호(대기 3~5, 파지 3~10)를 쓰면 JRT GUI의 입력시간을 넉넉히 저장한다. 짧으면 먼저 켜진 DO만으로 다른 번호로 움직일 수 있다
- 그리퍼의 완료·에러 출력은 상태 포트로 읽는다(DI0 열림 완료, DI1 파지 완료, DI2 에러). 물체를 문 채 DI2가 켜지기도 해서 DI0이 꺼지고 DI1이나 DI2가 켜지면 닫힌 것으로 본다.
  DONE_WAIT_S 안에 신호가 오지 않으면 SafetyError로 멈춘다. 물체를 잡았는지는 이 신호로 알 수 없다. 상태 포트가 닫힌 로봇은 신호를 보지 않고 GRIP_WAIT_S만 기다린다
- FakeGripper: 연습 그리퍼. 화면에 출력만 한다. 「DO 켬(닫기)·DO 끔(열기)」은 닫기·열기 명령을 줄여 쓴 말이다
- RealGripper: 실제 HCR-3A 컨트롤러 일반 DO. 로봇과 같은 브리지 연결(robot.set_do)로 켜고 끈다. 펜던트 스크립트는 PC에 한 번만 접속하므로 DO용 연결을 따로 열지 않는다
- JAW_OPEN_DIAMETER_MM, JAW_THICK_MM, JAW_WIDTH_MM: 턱 치수. 집기 전 검사(gripper_tools.py)가 턱이 내려갈 자리를 정할 때 쓴다. 비우면(None) 실제 장비에서 실행하지 않는다
- GRIP_DEPTH_MM, JAW_LENGTH_MM: 물체를 집으려고 손가락 끝을 윗면 아래로 내리는 깊이와 그 한계. 1_pick_place.py와 D9 앱이 grasp_check.checked_depth()로 검사한다
GRIPPER_DOS가 서로 다른 DO 번호 네 개가 아니거나, 위치 번호가 범위 밖이거나, GRIP_WAIT_S가 JEGK_MOVE_S보다 짧거나, robot.json의 tool_offset_mm이 0이면 실제 장비에서 실행하지 않는다.

D8 — 집기 전 검사. 그리퍼(JEGK, 턱 3개)가 내려가기 전에 세 턱이 내려갈 자리가 비었는지, 닫히면서 물체에 먼저 닿는지 D5 장면 depth로 본다.

  check(...)           걸리면 SystemExit으로 멈추고, 통과하면 화면에 낼 한 줄을 돌려준다
  checked_depth(...)   집는 깊이(GRIP_DEPTH_MM)가 작업대나 턱 받침에 닿는 값이면 SystemExit으로 멈춘다
  lower_to_depth(...)  경로의 집는 높이·놓는 높이를 윗면 − 깊이로 바꾼다
- 턱 자리: 물체 가운데에서 턱 방향으로 (다 벌린 안쪽 지름 ÷ 2)부터 턱 두께만큼, 턱 방향에 직각으로 턱 폭만큼인 네모
- 턱 자리에 집는 높이(턱 끝 Z)보다 높은 점이 있으면 걸린다. 그 점이 목표 물체 마스크 안이면 물체가 벌어지는 폭보다 넓은 것이고, 밖이면 옆에 다른 것이 있는 것이다
- 턱 자리에 잰 depth가 하나도 없으면(그림자, 사진 밖) 비었는지 모르므로 멈춘다
- 닫히는 길: 턱 자리 안쪽 끝에서 다 닫은 자리(다 닫은 안쪽 지름 ÷ 2)까지, 폭은 턱 폭. 턱은 바깥에서 가운데로 오므라들므로 이 길에서 집는 높이보다 높은 점 중 가장 바깥 점에 먼저 닿는다.
  그 점이 목표 물체 마스크 밖이면 다른 것에 먼저 닿는 것이고, 높은 점이 하나도 없으면 다 닫아도 닿지 않는 것이다. 둘 다 멈춘다. 물체는 움직이지 않는다고 보고 판정한다.
  GRIP_DEPTH_MM이 비어 턱이 물체 위에서 닫힐 때는 닿지 않는 것이 맞으므로 다른 것에 먼저 닿는지만 본다
- 물체 가운데는 D6 base_target.json의 x_mm, y_mm(offset.json 보정 전)을 쓴다. 사진 속 점들과 같은 좌표라야 하기 때문이다
- 픽셀 → 카메라 좌표 → 베이스 좌표 식은 D6 2_to_base.py와 같다. 그 파일은 불러올 때 명령줄 인자를 읽어서 여기에 식을 따로 둔다
- 보지 않는 것: 위치 오차, 팔과 손목이 닿는 곳, 카메라에 보이지 않는 면(가려진 옆면, 튀어나온 부분의 아래, 물체에 가려 depth가 빈 곳에 있는 옆 물체)
- 통과 줄에 세 턱의 방향을 적는다. JAW_OFFSET_FROM_TOOL_X_DEG가 실물과 다르면 엉뚱한 자리를 본 것이므로 실물 턱과 눈으로 견준다
- 검사할 때마다 위에서 본 그림(XY 평면)을 captures/grasp_check.png에 남긴다. 턱 자리 네모가 초록이면 비었고 빨강이면 걸렸다. 닫히는 길 선이 빨강이면 그 턱은 물체에 먼저 닿지 않는다
실행: 단독 실행 없음. 1_pick_place.py real과 D9 시연 앱(pick_engine.py)이 부른다
읽는 파일(code_dir 기준): target.json과 그 안의 depth·mask 경로, intrinsics.json, T_base_cam.json
쓰는 파일(code_dir 기준): captures/grasp_check.png

D9 디지털 트윈 — 집는 자리와 놓는 자리에서 세 턱이 내려갈 곳, 닿을 곳을 물체 bbox로 계산한다. 그림용이고 로봇을 움직이거나 막지 않는다.

  target_box(...)   목표 물체 마스크를 감싼 가장 작은 회전 사각형을 베이스 좌표(mm)로 바꾼 것
  jaw_spots(...)    세 턱의 방향, 안쪽 면이 물체에 닿는 거리, 상태
  grasp(...)        경로 2번(집는 높이)과 5번(놓는 높이)의 물체 bbox와 세 턱
- 상태: ok 닿는다 / wide 벌린 턱보다 물체가 넓어 턱이 물체 위로 내려간다 / miss 다 닫아도 닿지 않는다 / near 놓은 뒤 여는 턱이 다른 자리에 놓은 물체에 닿을 수 있다
- 턱마다 따로 본다. 물체는 움직이지 않는다고 본다(D8 gripper_tools.py와 같다). 실제 그리퍼는 세 턱이 함께 닫혀 먼저 닿은 턱이 물체를 밀 수 있다
- 실제 장비에서 경로를 막는 검사는 D8 gripper_tools.py다. 그쪽은 장면 depth의 점으로 보고, 여기는 bbox로 본다
실행: 단독 실행 없음. app.py가 부른다
"""

import dataclasses
import json
import math
import time
from pathlib import Path
from typing import Protocol

import cv2
import numpy as np

GRIPPER_DOS: tuple[int, int, int, int] | None = (1, 0, 2, 3)  # 그리퍼 입력 1~4에 물린 컨트롤러 일반 DO 번호(0~7) 네 개. 교실 배선은 (0, 1, 2, 3)이다 (실습 1 시작 전에 넣는다)
EXTRA_OFF_DOS = (4,)
OPENED_DI, GRIPPED_DI, ERROR_DI = 0, 1, 2
OFF_SETTLE_S = 0.3
DONE_WAIT_S = 5.0
WAIT_PRESET = 1  # 열 때 부르는 대기 위치 번호(1~5). JRT GUI의 「대기위치 n」
GRIP_PRESET = 3  # 닫을 때 부르는 파지 위치 번호(1~10). JRT GUI의 「파지위치 n」에 물체에 맞는 속도와 토크를 저장한다
GRIP_PRESET_BY_CLASS: dict[str, int] = {}  # 물체 이름마다 다른 파지 위치 번호. 예: {"cup": 2}. 여기 없는 이름은 GRIP_PRESET을 쓴다
WAIT_SIGNALS = {1: (1, 0, 0, 0), 2: (0, 1, 0, 0), 3: (1, 1, 0, 0), 4: (1, 1, 1, 0), 5: (1, 1, 1, 1)}  # JRT 신호조합표. 대기 위치 번호: 그리퍼 입력 1~4 (1 = 켬)
GRIP_SIGNALS = {  # JRT 신호조합표. 파지 위치 번호: 그리퍼 입력 1~4 (1 = 켬)
    1: (0, 0, 1, 0), 2: (0, 0, 0, 1), 3: (1, 0, 1, 0), 4: (1, 0, 0, 1), 5: (0, 1, 1, 0),
    6: (0, 1, 0, 1), 7: (0, 0, 1, 1), 8: (1, 1, 0, 1), 9: (1, 0, 1, 1), 10: (0, 1, 1, 1),
}
GRIP_WAIT_S = 3.0  # DO를 바꾼 뒤 다음 이동까지 기다리는 시간(s). 실제 장비에서는 JEGK_MOVE_S 이상이어야 한다. JRT GUI에서 속도를 낮춘 위치 번호를 쓰면 76 ÷ (75.8 × 속도 비율)초 이상으로 더 늘린다
FAKE_CLOSE_S = 0.4  # 연습 그리퍼가 DO를 바꾼 뒤 다 닫히거나 열리는 데 걸린다고 가정한 시간(s). 강의용 가정이고 실제 그리퍼의 값이 아니다. GRIP_WAIT_S가 이보다 짧으면 연습 그리퍼가 경고한다
JEGK_MOVE_S = 1.3  # JEGK가 끝에서 끝까지 여닫는 시간(s). 76 mm ÷ (75.8 mm/s × 출하 속도 80%) = 1.25 s를 올림 [계산: 사양값, 실측 전]
GRIP_DEPTH_BY_CLASS: dict[str, float] = {"원통": 17.0, "주사위": 19.0}  # 물체 이름마다 다른 집는 깊이(mm). 예: {"상자": 15.0, "원통": 23.0}. 여기 없는 이름은 GRIP_DEPTH_MM(D9 앱은 pick_settings.json의 값)을 쓴다
JAW_OPEN_DIAMETER_MM: float | None = 111.9  # 다 벌렸을 때 세 턱 안쪽 면에 닿는 원의 지름(mm). JRT 2D 도면 JEGK-4276-241001ASSY의 반지름 55.94. 턱에 부품을 덧붙였으면 단 상태에서 재서 바꾼다
GRIPPER_BODY_LENGTH_MM = 125.0
GRIPPER_BODY_DIAMETER_MM = 99.0
GRIPPER_BASE_LENGTH_MM = 69.0
GRIPPER_BASE_DIAMETER_MM = 80.0
GRIPPER_ARM_OVERHANG_MM = 12.0
JAW_THICK_MM: float | None = 8.0  # 턱 두께(mm). 물체 가운데에서 바깥 방향. 같은 도면
JAW_WIDTH_MM: float | None = 14.0  # 턱 폭(mm). 턱이 움직이는 방향에 직각. 같은 도면
JAW_CLOSED_DIAMETER_MM: float | None = 35.0  # 다 닫았을 때 세 턱 안쪽 면에 닿는 원의 지름(mm). 같은 도면의 반지름 17.5. 턱에 부품을 덧붙였으면 단 상태에서 재서 바꾼다
GRIP_DEPTH_MM: float | None = 17.0  # 조 설정. 2번·5번에서 손가락 끝이 윗면 아래로 내려가는 깊이(mm). None이면 윗면 위 DOWN_MM에서 닫아 물체를 집지 않는다. 물체 높이 − 5 mm보다 깊거나 JAW_LENGTH_MM 이상이면 움직이기 전에 멈춘다. D9 앱은 이 값이 아니라 pick_settings.json의 GRIP_DEPTH_MM을 읽는다
JAW_LENGTH_MM: float | None = 28.0  # 벌린 턱 끝에서 그 위로 가장 먼저 걸리는 곳(턱 받침이나 그리퍼 몸체 밑면)까지(mm). 실제 장비에서 자로 재서 넣는다. 도면으로는 턱 막대가 턱 받침 위로 28 mm 나와 있어 그 값을 넣었다 [확인 필요: 실측]. 비어 있으면 실제 장비에서 윗면 아래로 내려가지 않는다


def grip_depth(name: str, default: float | None) -> float | None:
    """물체 이름의 집는 깊이. GRIP_DEPTH_BY_CLASS에 없으면 default. D8 1_pick_place.py와 D9 앱이 함께 쓴다."""
    return GRIP_DEPTH_BY_CLASS.get(name, default)


class Gripper(Protocol):
    def grip(self) -> None: ...
    def release(self) -> None: ...
    def disconnect(self) -> None: ...
    def settled(self, wait_s: float) -> bool: ...


class FakeGripper:
    """연습 그리퍼. 아무 신호도 바꾸지 않는다."""

    def grip(self) -> None:
        print("연습 그리퍼: DO 켬 (닫기)")

    def release(self) -> None:
        print("연습 그리퍼: DO 끔 (열기)")

    def disconnect(self) -> None:
        pass

    def settled(self, wait_s: float) -> bool:
        """DO를 바꾼 뒤 wait_s만 기다렸을 때 연습 그리퍼가 다 닫히거나 열렸는가."""
        return wait_s >= FAKE_CLOSE_S


def is_opened(inputs) -> bool:
    return inputs[OPENED_DI] == 1


def is_closed(inputs) -> bool:
    return inputs[OPENED_DI] == 0 and (inputs[GRIPPED_DI] == 1 or inputs[ERROR_DI] == 1)


def _safety_error(message: str) -> Exception:
    from robot_io import SafetyError

    return SafetyError(message)


class RealGripper:
    """실제 JEGK. 로봇 연결(robot)의 set_do로 HCR-3A 컨트롤러 일반 DO 네 개(그리퍼 입력 1~4)를 위치 번호의 신호 조합으로 맞춘다.

    grip, release는 DO를 바꾸고 여닫힘 신호(DI)를 확인한 뒤 돌아온다. 그 뒤 기다리는 시간은 1_pick_place.py가 GRIP_WAIT_S로 정한다.
    disconnect는 DO를 바꾸지 않는다. 1_pick_place.py는 이동 중 멈춘 뒤에도 finally에서 disconnect를 부른다.
    robot은 1_pick_place.py가 gripper보다 오래 열어 둔다(robot.close가 gripper.disconnect 뒤에 온다).
    """

    def __init__(self, robot, dos: tuple[int, ...], wait_preset: int, grip_preset: int) -> None:
        self._robot, self._dos = robot, dos
        self._wait, self._grip = WAIT_SIGNALS[wait_preset], GRIP_SIGNALS[grip_preset]
        self._now: list[int | None] = [None] * len(dos)  # 이 연결에서 마지막으로 보낸 값. 처음에는 모르므로 네 개를 다 보낸다

    def _send(self, signals: tuple[int, ...]) -> None:
        """켜져 있거나 상태를 모르는 DO를 모두 끈 다음 signals에서 1인 DO를 켠다. 이미 signals와 같으면 보내지 않는다."""
        if self._now == list(signals):
            return
        for i in range(len(self._dos)):
            self._set(i, 0)
        for pin in EXTRA_OFF_DOS:
            self._robot.set_do(pin, 0)
        time.sleep(OFF_SETTLE_S)
        self._check_off()
        for i in reversed(range(len(signals))):
            if signals[i]:
                self._set(i, 1)

    def _set(self, i: int, value: int) -> None:
        self._now[i] = None
        self._robot.set_do(self._dos[i], value)  # 브리지가 바꿨다고 답한 뒤에 돌아온다
        self._now[i] = value

    def _check_off(self) -> None:
        if not self._robot.sees_safety():
            return
        output = self._robot.status("monitor/io/digital")["output"]
        if any(output[pin] for pin in (*self._dos, *EXTRA_OFF_DOS)):
            raise _safety_error(f"그리퍼 DO가 꺼지지 않았습니다: DO {output}")

    def _confirm(self, done, what: str) -> None:
        if not self._robot.sees_safety():
            return
        time.sleep(JEGK_MOVE_S)
        deadline = time.monotonic() + DONE_WAIT_S
        while True:
            io = self._robot.status("monitor/io/digital")
            if done(io["input"]):
                print(f"그리퍼 {what} 확인: DO {io['output']}  DI {io['input']}")
                return
            if time.monotonic() > deadline:
                self._now = [None] * len(self._dos)
                raise _safety_error(f"그리퍼가 {what} 신호를 보내지 않았습니다. DO {io['output']}  DI {io['input']}")
            time.sleep(0.1)

    def grip(self) -> None:
        self._send(self._grip)
        self._confirm(is_closed, "닫힘")

    def release(self) -> None:
        self._send(self._wait)
        self._confirm(is_opened, "열림")

    def disconnect(self) -> None:
        pass

    def settled(self, wait_s: float) -> bool:
        """wait_s가 JEGK가 끝에서 끝까지 여닫는 시간(사양 계산값) 이상인가."""
        return wait_s >= JEGK_MOVE_S


def _settings_problem() -> str | None:
    """GRIPPER_DOS나 위치 번호를 쓸 수 없으면 그 이유. 쓸 수 있으면 None."""
    if GRIPPER_DOS is None:
        return "gripper_tools.py의 GRIPPER_DOS가 비어 있습니다. 그리퍼 입력 1~4에 물린 DO 번호 네 개를 넣으세요. 교실 배선은 (0, 1, 2, 3)입니다."
    if len(GRIPPER_DOS) != 4 or len(set(GRIPPER_DOS)) != 4 or not all(type(d) is int and 0 <= d <= 7 for d in GRIPPER_DOS):
        return f"GRIPPER_DOS {GRIPPER_DOS}: 서로 다른 DO 번호(0~7) 네 개여야 합니다. 그리퍼 입력 1~4에 물린 순서로 넣으세요."
    if WAIT_PRESET not in WAIT_SIGNALS:
        return f"WAIT_PRESET {WAIT_PRESET}: 대기 위치 번호는 1~5여야 합니다."
    bad = [n for n in (GRIP_PRESET, *GRIP_PRESET_BY_CLASS.values()) if n not in GRIP_SIGNALS]
    if bad:
        return f"GRIP_PRESET과 GRIP_PRESET_BY_CLASS의 파지 위치 번호는 1~10이어야 합니다. 맞지 않는 값: {bad}"
    return None


def _on_dos(signals: tuple[int, ...]) -> str:
    """위치 번호를 부를 때 켜지는 컨트롤러 DO. 예: 「DO 1, 3 켬」. 펜던트 I/O 화면과 견줄 때 쓴다."""
    return f"DO {', '.join(str(do) for do, on in zip(GRIPPER_DOS or (), signals) if on)} 켬"


def connect_gripper(real: bool, limits, robot, name: str | None = None) -> Gripper:
    """real이 아니면 연습 그리퍼(robot은 쓰지 않는다). 실제 장비면 robot과 같은 연결로 DO를 바꾼다. 아래 값이 맞지 않으면 실제 장비 DO를 바꾸지 않는다.

    name은 집을 물체 이름이다. GRIP_PRESET_BY_CLASS에 있으면 그 파지 위치 번호로, 없으면 GRIP_PRESET으로 닫는다."""
    if not real:
        print("연습 그리퍼로 실행합니다. 실제 장비 DO 신호는 바뀌지 않습니다.")
        return FakeGripper()
    if limits.practice:
        raise SystemExit("robot.json이 연습 파일입니다. python tools/setup_tools.py home real을 실행해 실제 장비 파일로 바꾸세요.")
    problem = _settings_problem()
    if problem:
        raise SystemExit(problem)
    if GRIP_WAIT_S < JEGK_MOVE_S:
        raise SystemExit(f"GRIP_WAIT_S {GRIP_WAIT_S:g} s는 JEGK가 다 여닫는 시간 {JEGK_MOVE_S:g} s보다 짧습니다. GRIP_WAIT_S를 {JEGK_MOVE_S:g} 이상으로 바꾸세요.")
    if not limits.tool_offset_mm > 0:
        raise SystemExit("robot.json의 tool_offset_mm이 0입니다. 펜던트 TCP는 0이라, 그리퍼 길이를 넣지 않으면 플랜지를 손가락 끝 자리로 보내 그리퍼가 작업대에 부딪힙니다. 강사에게 그리퍼 길이를 받아 넣으세요.")
    preset = GRIP_PRESET_BY_CLASS.get(name, GRIP_PRESET)
    if GRIP_PRESET_BY_CLASS and name not in GRIP_PRESET_BY_CLASS:  # 이름을 잘못 적으면 다른 물체의 세기로 잡는다
        print(f"경고: GRIP_PRESET_BY_CLASS에 물체 이름 '{name}'이 없어 GRIP_PRESET {GRIP_PRESET}번으로 잡습니다.")
    print(f"그리퍼 위치 번호: 열 때 대기 {WAIT_PRESET} ({_on_dos(WAIT_SIGNALS[WAIT_PRESET])}), 닫을 때 파지 {preset} ({_on_dos(GRIP_SIGNALS[preset])})" + (f", 물체 이름 '{name}'" if name in GRIP_PRESET_BY_CLASS else ""))
    return RealGripper(robot, GRIPPER_DOS, WAIT_PRESET, preset)


JAW_COUNT = 3  # JEGK의 턱 수. 턱 사이 각도는 360° ÷ JAW_COUNT
FLOOR_CLEAR_MM = 5.0  # 집을 때 손가락 끝을 작업대에서 이만큼은 띄운다
VIEW_PX_PER_MM = 3.0  # 위에서 본 그림의 배율
VIEW_MARGIN_MM = 30.0  # 턱 자리 바깥으로 더 그리는 폭
VIEW_BLOCKED, VIEW_CLEAR = (0, 0, 255), (0, 160, 0)  # 턱 자리 네모 색(BGR): 걸림 빨강, 빔 초록. 닫히는 길 선도 걸리면 같은 빨강이다


def _is_num(value) -> bool:
    """유한한 숫자인가. NaN은 크기 비교를 모두 빠져나가 검사를 통과하므로 여기서 거른다."""
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def checked_depth(depth, height_mm, jaw_length_mm: float | None, real: bool) -> float | None:
    """집는 깊이(손가락 끝이 물체 윗면 아래로 내려가는 mm)를 검사해 돌려준다. None이면 None(윗면 위에서 닫는다). 닿는 값이면 SystemExit.

    height_mm은 base_target.json의 물체 높이, jaw_length_mm은 gripper_tools.py의 JAW_LENGTH_MM이다. 턱 길이를 재지 않았으면 실제 장비(real)에서는 멈추고 연습은 그 검사만 건너뛴다."""
    if depth is None:
        return None
    if not _is_num(depth) or depth <= 0:
        raise SystemExit("GRIP_DEPTH_MM은 0보다 큰 숫자여야 합니다. D8은 gripper_tools.py, D9 앱은 pick_settings.json에서 고칩니다. 물체별 값은 gripper_tools.py의 GRIP_DEPTH_BY_CLASS에 있습니다.")
    if not _is_num(height_mm):
        raise SystemExit("base_target.json에 height_mm(물체 높이)가 없습니다. D6 2_to_base.py를 다시 실행하세요.")
    if depth > height_mm - FLOOR_CLEAR_MM:
        raise SystemExit(f"GRIP_DEPTH_MM {depth:g} mm가 물체 높이 {height_mm:.1f} mm − {FLOOR_CLEAR_MM:g} mm보다 깊어 손가락이 작업대에 닿습니다.")
    if jaw_length_mm is None:
        if real:
            raise SystemExit("D8 gripper_tools.py의 JAW_LENGTH_MM이 비어 있습니다. 벌린 턱 끝에서 그 위로 가장 먼저 걸리는 곳(턱 받침이나 그리퍼 몸체 밑면)까지 자로 재서 넣으세요. 넣기 전에는 실제 장비에서 윗면 아래로 내려가지 않습니다.")
    elif not _is_num(jaw_length_mm) or jaw_length_mm <= 0:
        raise SystemExit("D8 gripper_tools.py의 JAW_LENGTH_MM은 0보다 큰 숫자여야 합니다.")
    elif depth >= jaw_length_mm:
        raise SystemExit(f"GRIP_DEPTH_MM {depth:g} mm가 턱 길이 JAW_LENGTH_MM {jaw_length_mm:g} mm 이상이라 턱 받침이 물체 윗면에 닿습니다.")
    return float(depth)


def release_top(target_top_mm: float, place_top_mm: float) -> float:
    """놓을 때 물체 윗면이 갈 Z. 놓을 곳 높이(place.json z_mm)는 저장할 때 둔 물체의 윗면이라, 지금 물체가 더 크면 그 높이로는 물체를 작업대에 누른다.

    그래서 집은 자리의 윗면보다 낮게는 놓지 않는다. 놓을 곳이 더 높으면(받침 위 등) 저장한 높이를 그대로 쓴다."""
    return max(target_top_mm, place_top_mm)


def lower_to_depth(path: list[tuple], tops: dict[int, float], depth: float) -> list[tuple]:
    """tops에 있는 경유점 번호(1부터)의 Z를 그 자리 윗면 Z − depth로 바꾼 경로를 돌려준다. 나머지 경유점은 그대로다."""
    return [
        (name, dataclasses.replace(pose, z_mm=tops[n] - depth), speed) if n in tops else (name, pose, speed)
        for n, (name, pose, speed) in enumerate(path, 1)
    ]


def jaw_directions(jaw0_deg: float) -> list[float]:
    """세 턱이 베이스 XY에서 향하는 각도(−180~180°). jaw0_deg는 첫 턱의 각도다."""
    return [(jaw0_deg + n * 360.0 / JAW_COUNT + 180.0) % 360.0 - 180.0 for n in range(JAW_COUNT)]


def _read_json(path: Path, how: str) -> dict:
    if not path.exists():
        raise SystemExit(f"집기 전 검사: {path.as_posix()}이 없습니다. {how}")
    return json.loads(path.read_text(encoding="utf-8"))


def _read_image(path: Path) -> np.ndarray:
    if not path.exists():
        raise SystemExit(f"집기 전 검사: {path.as_posix()}이 없습니다. python camera/find_cylinder.py capture와 python camera/find_cylinder.py detect를 다시 실행하세요.")
    return cv2.imdecode(np.fromfile(path, np.uint8), cv2.IMREAD_UNCHANGED)  # cv2.imread는 한글이 든 경로를 못 읽는다


def scene_points(code_dir: Path) -> tuple[np.ndarray, np.ndarray]:
    """D5 장면 depth에서 잰 픽셀을 모두 베이스 좌표 점(3×N, mm)으로 바꾼다. 둘째 값은 점마다 목표 물체 마스크 안인가(N개)."""
    target = _read_json(code_dir / "captures" / "target.json", "python camera/find_cylinder.py detect를 다시 실행하세요.")
    k = _read_json(code_dir / "config" / "intrinsics.json", "python tools/setup_tools.py intrinsics를 실행하세요.")
    t = np.array(_read_json(code_dir / "config" / "T_base_cam.json", "python tools/setup_tools.py home real을 실행하세요.").get("T_base_cam"), dtype=float)
    if "depth" not in target or "mask" not in target or t.shape != (4, 4) or any(key not in k for key in ("fx", "fy", "cx", "cy")):
        raise SystemExit("집기 전 검사: D5 target.json의 depth·mask 경로, D6 intrinsics.json의 fx·fy·cx·cy, D6 T_base_cam.json의 4×4 행렬 중 빠진 것이 있습니다. find_cylinder.py와 tools/setup_tools.py home real을 다시 실행하세요.")
    depth = _read_image(code_dir / target["depth"])
    mask = _read_image(code_dir / target["mask"]) > 0
    v, u = np.nonzero(np.isfinite(depth) & (depth > 0))  # 빈 픽셀(NaN, 0)은 뺀다
    z = depth[v, u].astype(float)
    cam = np.stack([(u - k["cx"]) * z / k["fx"], (v - k["cy"]) * z / k["fy"], z, np.ones_like(z)])
    return (t @ cam)[:3], mask[v, u]


def _jaw_views(points: np.ndarray, x_mm: float, y_mm: float, jaw0_deg: float):
    """턱마다 (이름, 점마다 물체 가운데에서 턱 방향으로 잰 거리, 턱 방향에 직각으로 잰 거리)."""
    dx, dy = points[0] - x_mm, points[1] - y_mm
    for n, deg in enumerate(jaw_directions(jaw0_deg)):
        c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        yield f"턱 {n + 1}({deg:.0f}° 방향)", dx * c + dy * s, dy * c - dx * s


def blocked_jaws(points: np.ndarray, in_target: np.ndarray, x_mm: float, y_mm: float, grip_z_mm: float, jaw0_deg: float, open_d: float, thick: float, width: float) -> list[str]:
    """턱마다 턱 자리를 보고, 걸리거나 확인하지 못한 턱의 설명을 모아 돌려준다(모두 비었으면 빈 목록). jaw0_deg는 첫 턱이 베이스 XY에서 향하는 각도다."""
    found = []
    for name, along, across in _jaw_views(points, x_mm, y_mm, jaw0_deg):
        spot = (along >= open_d / 2) & (along <= open_d / 2 + thick) & (np.abs(across) <= width / 2)
        if not spot.any():
            found.append(f"{name} 자리에 잰 depth가 없어 비었는지 확인하지 못했습니다(그림자이거나 사진 밖)")
            continue
        high = spot & (points[2] > grip_z_mm)
        if high.any():
            wide = in_target[high].mean() > 0.5  # 걸린 점의 반 넘게가 목표 물체 마스크 안이면 물체 자신이 걸린 것
            what = f"물체가 그리퍼가 벌어지는 폭 {open_d:g} mm보다 넓습니다" if wide else "옆에 다른 것이 있습니다"
            found.append(f"{name} 자리에 Z {points[2][high].max():.1f} mm인 점이 있습니다. {what}")
    return found


def blocked_paths(points: np.ndarray, in_target: np.ndarray, x_mm: float, y_mm: float, grip_z_mm: float, jaw0_deg: float, open_d: float, width: float, closed_d: float) -> list[str]:
    """턱마다 닫히는 길(가운데에서 closed_d ÷ 2부터 open_d ÷ 2까지, 폭은 턱 폭)을 보고, 목표 물체에 먼저 닿지 않는 턱의 설명을 모아 돌려준다.

    턱은 바깥에서 가운데로 오므라들므로 길 위에서 집는 높이보다 높은 점 중 가장 바깥 점에 먼저 닿는다. 물체는 움직이지 않는다고 본다.
    목표 물체에 집는 높이보다 높은 점이 하나도 없으면(GRIP_DEPTH_MM이 비어 턱이 물체 위에서 닫힌다) 물체에 닿지 않는 것이 맞으므로 다른 것에 먼저 닿는지만 본다."""
    high = points[2] > grip_z_mm
    below_top = bool((high & in_target).any())
    found = []
    for name, along, across in _jaw_views(points, x_mm, y_mm, jaw0_deg):
        lane = np.flatnonzero(high & (along >= closed_d / 2) & (along < open_d / 2) & (np.abs(across) <= width / 2))
        if not lane.size:
            if below_top:
                found.append(f"{name}은 다 닫아도(가운데에서 {closed_d / 2:g} mm) 닿는 것이 없습니다. 물체가 지름 {closed_d:g} mm보다 가늘거나, 가운데에서 벗어났거나, 그 길의 depth가 비었습니다")
            continue
        first = lane[np.argmax(along[lane])]
        if not in_target[first]:
            own = lane[in_target[lane]]
            edge = f"물체 가장자리는 {along[own].max():.1f} mm" if own.size else "이 길에 집는 높이보다 높은 물체 부분은 없습니다"
            found.append(f"{name}이 닫히는 길에서 물체보다 먼저 닿는 다른 것이 가운데에서 {along[first]:.1f} mm에 있습니다({edge})")
    return found


def draw_view(points: np.ndarray, in_target: np.ndarray, x_mm: float, y_mm: float, grip_z_mm: float, jaw0_deg: float, open_d: float, thick: float, width: float, found: list[str], closed_d: float, paths: list[str]) -> np.ndarray:
    """위에서 본 그림(XY 평면, 위쪽이 +X, 왼쪽이 +Y. D7 place_map.png와 같다). 물체 가운데 둘레의 잰 점과 세 턱 자리를 그린다.

    집는 높이보다 높은 점은 목표 물체면 파랑, 다른 것이면 주황이고, 낮은 점은 회색, 잰 depth가 없는 곳은 흰색이다. 턱 자리 네모는 비었으면 초록, 걸렸거나 확인하지 못했으면(found에 있으면) 빨강이다.
    회색 원은 다 벌린 턱의 안쪽이고, 턱 자리에서 가운데 쪽으로 그은 선은 턱이 다 닫힐 때까지 가는 길이다. 그 턱이 목표 물체에 먼저 닿지 않으면(paths에 있으면) 선이 빨강이다.
    그림 위 띠에 색의 뜻을 영어로 적는다(cv2는 한글을 못 그린다)."""
    half = open_d / 2 + thick + VIEW_MARGIN_MM
    size = int(2 * half * VIEW_PX_PER_MM) + 1

    def px(x, y):  # (열, 행)
        return np.rint((half - (y - y_mm)) * VIEW_PX_PER_MM).astype(int), np.rint((half - (x - x_mm)) * VIEW_PX_PER_MM).astype(int)

    img = np.full((size, size, 3), 255, np.uint8)
    col, row = px(points[0], points[1])
    seen = (col >= 0) & (col < size) & (row >= 0) & (row < size)
    high = points[2] > grip_z_mm
    for keep, color in ((~high, (225, 225, 225)), (high & ~in_target, (0, 140, 255)), (high & in_target, (200, 120, 40))):
        layer = np.zeros((size, size), np.uint8)
        layer[row[seen & keep], col[seen & keep]] = 1
        img[cv2.dilate(layer, np.ones((3, 3), np.uint8)) > 0] = color  # 잰 점 사이가 1 mm쯤 떨어져 있어도 면으로 보이게 한다
    cv2.circle(img, (size // 2, size // 2), round(open_d / 2 * VIEW_PX_PER_MM), (150, 150, 150), 1)  # 다 벌린 턱의 안쪽 원
    cv2.drawMarker(img, (size // 2, size // 2), (0, 0, 0), cv2.MARKER_CROSS, 12, 1)
    near, far = open_d / 2, open_d / 2 + thick
    for n, deg in enumerate(jaw_directions(jaw0_deg)):
        c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        corners = [px(x_mm + a * c - b * s, y_mm + a * s + b * c) for a, b in ((near, -width / 2), (far, -width / 2), (far, width / 2), (near, width / 2))]
        closed = closed_d / 2
        missed = any(line.startswith(f"턱 {n + 1}(") for line in paths)
        cv2.line(img, tuple(map(int, px(x_mm + near * c, y_mm + near * s))), tuple(map(int, px(x_mm + closed * c, y_mm + closed * s))), VIEW_BLOCKED if missed else (60, 60, 60), 2 if missed else 1)
        bad = any(line.startswith(f"턱 {n + 1}(") for line in found)
        cv2.polylines(img, [np.array(corners, np.int32)], True, VIEW_BLOCKED if bad else VIEW_CLEAR, 2)
        label = px(x_mm + (far + 12) * c, y_mm + (far + 12) * s)
        cv2.putText(img, str(n + 1), (int(label[0]) - 5, int(label[1]) + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
    notes = (
        "top view (XY): up +X, left +Y",
        f"grip Z {grip_z_mm:.1f} mm.  blue: object above it   orange: other above it",
        "gray: below grip Z   white: no depth",
        "box 1-3: where the open jaw goes down.  green: clear   red: blocked or unknown",
        "line: closing path.  red: touches another thing first, or touches nothing",
    )
    head = np.full((8 + 16 * len(notes), size, 3), 255, np.uint8)
    for n, text in enumerate(notes):
        cv2.putText(head, text, (6, 16 + 16 * n), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (60, 60, 60), 1)
    return np.vstack([head, img])


def check(
    code_dir: Path, x_mm: float, y_mm: float, grip_z_mm: float, jaw0_deg: float,
    open_d: float | None, thick: float | None, width: float | None, closed_d: float | None,
    *, scene=None, save_image=None, timings=None,
) -> str:
    """세 턱 자리가 비었고 세 턱 모두 닫히면서 목표 물체에 먼저 닿으면 화면에 낼 한 줄을 돌려주고, 아니면 SystemExit.

    open_d, thick, width, closed_d는 gripper_tools.py의 JAW_OPEN_DIAMETER_MM, JAW_THICK_MM, JAW_WIDTH_MM, JAW_CLOSED_DIAMETER_MM이다.

    어느 쪽이든 위에서 본 그림을 code_dir/captures/grasp_check.png에 남긴다."""
    if open_d is None or thick is None or width is None or closed_d is None:
        raise SystemExit("집기 전 검사: gripper_tools.py의 JAW_OPEN_DIAMETER_MM, JAW_THICK_MM, JAW_WIDTH_MM, JAW_CLOSED_DIAMETER_MM 중 빈 값이 있습니다. 그리퍼 턱을 재서 넣으세요.")
    began = time.perf_counter_ns()
    points, in_target = scene_points(code_dir) if scene is None else scene
    if timings is not None:
        timings["grasp_points"] = time.perf_counter_ns() - began
    began = time.perf_counter_ns()
    found = blocked_jaws(points, in_target, x_mm, y_mm, grip_z_mm, jaw0_deg, open_d, thick, width)
    paths = blocked_paths(points, in_target, x_mm, y_mm, grip_z_mm, jaw0_deg, open_d, width, closed_d)
    if timings is not None:
        timings["grasp_check"] = time.perf_counter_ns() - began
    view = code_dir / "captures" / "grasp_check.png"
    began = time.perf_counter_ns()
    image = draw_view(points, in_target, x_mm, y_mm, grip_z_mm, jaw0_deg, open_d, thick, width, found, closed_d, paths)
    if timings is not None:
        timings["grasp_render"] = time.perf_counter_ns() - began
    if save_image is None:
        view.parent.mkdir(parents=True, exist_ok=True)
        cv2.imencode(".png", image)[1].tofile(view)  # cv2.imwrite는 한글이 든 경로에 못 쓴다
    else:
        save_image(view, image)
    where = "위에서 본 그림: captures/grasp_check.png"
    if found or paths:
        raise SystemExit(
            "집기 전 검사: " + " / ".join(found + paths) + ". 아무 경유점으로도 움직이지 않았습니다. "
            f"벌어지는 폭보다 넓거나 다 닫은 폭보다 가는 물체는 이 그리퍼로 집지 못합니다. 옆 물체는 치우고 D5 촬영부터 다시 하세요. {where}"
        )
    directions = ", ".join(f"{deg:.0f}°" for deg in jaw_directions(jaw0_deg))
    return (
        f"집기 전 검사 통과: 세 턱이 내려갈 자리(가운데에서 {open_d / 2:.1f}~{open_d / 2 + thick:.1f} mm, 베이스 기준 {directions} 방향)에 집는 높이 Z {grip_z_mm:.1f} mm보다 높은 것이 없습니다. "
        f"닫히는 길(가운데에서 {closed_d / 2:.1f} mm까지)에서 다른 것에 먼저 닿는 턱이 없습니다. "
        f"실물 그리퍼의 턱이 이 방향을 향하는지 눈으로 확인하세요. {where}"
    )


def target_box(mask: np.ndarray | None, k: dict, t: np.ndarray, z_mm: float, is_round: bool) -> dict | None:
    """마스크의 bbox {x_mm, y_mm, long_mm, short_mm, yaw_deg, round}. 물체 윗면(카메라에서 z_mm)에서 잰다. 마스크가 없거나 비었으면 None."""
    if mask is None or not mask.any():
        return None
    px = cv2.boxPoints(cv2.minAreaRect(cv2.findNonZero(mask)))
    cam = np.stack([(px[:, 0] - k["cx"]) * z_mm / k["fx"], (px[:, 1] - k["cy"]) * z_mm / k["fy"], np.full(4, z_mm)])
    xy = ((t[:3, :3] @ cam).T + t[:3, 3])[:, :2]
    sides = sorted((xy[1] - xy[0], xy[2] - xy[1]), key=lambda s: -float(np.hypot(*s)))
    long_mm, short_mm = (float(np.hypot(*s)) for s in sides)
    center = xy.mean(axis=0)
    return {
        "x_mm": round(float(center[0]), 1), "y_mm": round(float(center[1]), 1), "long_mm": round(long_mm, 1), "short_mm": round(short_mm, 1),
        "yaw_deg": round(math.degrees(math.atan2(sides[0][1], sides[0][0])), 1), "round": is_round,
    }


def _in_jaw_frame(x: float, y: float, deg: float) -> tuple[float, float]:
    """(턱 방향으로 간 거리, 턱 방향에 직각인 거리)."""
    a = math.radians(deg)
    return x * math.cos(a) + y * math.sin(a), -x * math.sin(a) + y * math.cos(a)


def touch_mm(box: dict, x_mm: float, y_mm: float, deg: float, width: float) -> float | None:
    """(x, y)에서 deg 방향의 턱이 바깥에서 오므라들 때 안쪽 면이 bbox에 처음 닿는 거리(mm). 턱 폭 안에 물체가 없으면 None."""
    u0, v0 = _in_jaw_frame(box["x_mm"] - x_mm, box["y_mm"] - y_mm, deg)
    half = width / 2
    if box["round"]:
        r = (box["long_mm"] + box["short_mm"]) / 4
        side = max(0.0, abs(v0) - half)
        return None if side > r else u0 + math.sqrt(r * r - side * side)
    turn = box["yaw_deg"] - deg
    corners = []
    for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1)):
        du, dv = _in_jaw_frame(a * box["long_mm"] / 2, b * box["short_mm"] / 2, -turn)
        corners.append((u0 + du, v0 + dv))
    reach = [u for u, v in corners if abs(v) <= half]
    for (u1, v1), (u2, v2) in zip(corners, corners[1:] + corners[:1]):
        reach += [u1 + (u2 - u1) * (edge - v1) / (v2 - v1) for edge in (-half, half) if (v1 - edge) * (v2 - edge) < 0]
    return max(reach) if reach else None


def _sweeps_into(x_mm: float, y_mm: float, deg: float, start: float, end: float, width: float, others: list[tuple[float, float]], radius: float) -> bool:
    """start에서 end까지 벌어지는 턱(폭 width)이 다른 물체(반지름 radius인 원)에 닿는가."""
    for ox, oy in others:
        u, v = _in_jaw_frame(ox - x_mm, oy - y_mm, deg)
        if math.hypot(u - min(max(u, start), end), v - min(max(v, -width / 2), width / 2)) < radius:
            return True
    return False


def jaw_spots(box: dict, x_mm: float, y_mm: float, jaw0_deg: float, gripper: dict, others: list[tuple[float, float]] = ()) -> list[dict]:
    """세 턱 [{no, deg, touch_mm, state}]. touch_mm은 가운데에서 안쪽 면까지. others는 놓을 곳에 이미 놓은 물체의 가운데다."""
    lo, hi = gripper["closed_mm"] / 2, gripper["open_mm"] / 2
    out = []
    for n in range(3):
        deg = (jaw0_deg + 120.0 * n + 180.0) % 360.0 - 180.0
        touch = touch_mm(box, x_mm, y_mm, deg, gripper["width_mm"])
        state = "miss" if touch is None or touch < lo else "wide" if touch > hi else "ok"
        stop = lo if state == "miss" else min(touch, hi)
        if state == "ok" and _sweeps_into(x_mm, y_mm, deg, stop, hi + gripper["thick_mm"], gripper["width_mm"], others, box["short_mm"] / 2):
            state = "near"
        out.append({"no": n + 1, "deg": round(deg, 1), "touch_mm": round(stop, 1), "state": state})
    return out


def grasp(pick, place, raw: dict, target: dict, box: dict, gripper: dict, others: list[tuple[float, float]]) -> dict:
    """집는 자리와 놓는 자리 {x_mm, y_mm, z_mm, box, jaws}. pick, place는 경로 2번과 5번의 손가락 끝 자세다.

    물체는 카메라로 잰 자리에 D6 보정(target − raw)을 더한 곳에 있다고 보고, 놓을 때는 손목이 돌아간 만큼 함께 돌려 옮긴다."""
    dx, dy = target["x_mm"] - raw["x_mm"], target["y_mm"] - raw["y_mm"]
    top, height = raw["z_mm"], raw.get("height_mm") or 0.0
    here = {**box, "x_mm": box["x_mm"] + dx, "y_mm": box["y_mm"] + dy}
    turn = place.rotation_deg[2] - pick.rotation_deg[2]
    a = math.radians(turn)
    rx, ry = here["x_mm"] - pick.x_mm, here["y_mm"] - pick.y_mm
    there = {**box, "x_mm": place.x_mm + rx * math.cos(a) - ry * math.sin(a), "y_mm": place.y_mm + rx * math.sin(a) + ry * math.cos(a), "yaw_deg": box["yaw_deg"] + turn}

    def spot(pose, at: dict, near: list[tuple[float, float]]) -> dict:
        z_top = pose.z_mm + top - pick.z_mm
        return {
            "x_mm": pose.x_mm, "y_mm": pose.y_mm, "z_mm": pose.z_mm,
            "box": {**at, "x_mm": round(at["x_mm"], 1), "y_mm": round(at["y_mm"], 1), "yaw_deg": round(at["yaw_deg"], 1), "z_top_mm": round(z_top, 1), "height_mm": height},
            "jaws": jaw_spots(at, pose.x_mm, pose.y_mm, pose.rotation_deg[2] + gripper["jaw_offset_deg"], gripper, near),
        }

    return {"pick": spot(pick, here, []), "place": spot(place, there, others), "shift_mm": [round(dx, 1), round(dy, 1)]}


def warnings(view: dict) -> list[str]:
    """화면 알림에 낼 문장. 문제없으면 빈 목록."""
    text = {
        "wide": "벌린 폭보다 물체가 넓어 물체 위로 내려갑니다",
        "miss": "다 닫아도 물체에 닿지 않습니다",
        "near": "열릴 때 다른 자리에 놓은 물체에 닿을 수 있습니다. 놓을 곳 사이를 더 띄웁니다",
    }
    out = []
    for key, where in (("pick", "집는 자리"), ("place", "놓는 자리")):
        for state, what in text.items():
            jaws = [str(j["no"]) for j in view[key]["jaws"] if j["state"] == state]
            if jaws and not (key == "place" and state != "near"):  # 놓는 자리의 닿는 모양은 집는 자리와 같다
                out.append(f"{where}: 턱 {', '.join(jaws)}이(가) {what}.")
    return out
