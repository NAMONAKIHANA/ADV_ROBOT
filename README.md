# ADV_ROBOT

Mech-Eye 3D 카메라와 HCR-3A 로봇으로 물체를 찾아 옮기는 앱과 디지털 트윈.

[비전AI 로봇실습 코드](https://github.com/NAMONAKIHANA/vision-ai-robot-lab)를 바탕으로 시작했다. 날짜별(D1~D9) 실습 안내와 코드는 그 저장소에 있다.

기획안: [Google Docs](https://docs.google.com/document/d/1H02CnYk0XwdiUjPXw7Y5OmtYAf03TOpq2Jo5P2d8h8k/edit?tab=t.3i0pdj3m6iff)

## 실행

```bash
uv sync
cd code
uv run python app.py sim
uv run python app.py real
```

`sim`은 장비 없이 시뮬레이션으로, `real`은 실제 카메라와 로봇으로 연다. 기본 주소는 `http://127.0.0.1:8765/`이고 `--port`로 바꾼다. 이 PC에서만 열리고, 끝낼 때는 터미널에서 Ctrl+C를 누른다.

## 물체 옮기기 (작업자 화면)

물체와 놓을 위치를 직접 고른다. `sim`과 `real`에서 같은 순서다.

1. 「장면 촬영」을 누른다. 다시 촬영하면 전에 고른 물체와 경로는 지워진다.
2. 3D 화면에서 옮길 물체를 클릭한다.
3. 놓을 곳을 클릭한다. 작업대 바닥과 장애물 윗면을 고를 수 있다.
4. 경로와 충돌 안내를 확인한다.
5. 비상정지 확인란에 표시하고 「경로 확정」을 누른다.

**놓는 위치 저장:** 놓을 곳을 고른 뒤 「놓는 위치」 카드에 이름을 적고 「위치 저장」을 누른다. 다음부터는 물체를 고르고 저장한 위치의 「여기에 놓기」를 누른다. 저장한 위치는 `captures/saved_places.json`에 남는다. 장애물 위에 저장한 위치는 그 장애물이 없으면 쓸 수 없다.

**정밀 격자:** 위쪽 「정밀 격자」 버튼으로 켜고 끈다. 켜면 5 mm 간격 격자(굵은 선은 50 mm)가 보이고, 클릭하거나 끄는 위치가 5 mm 단위로 맞춰진다.

**직접 이동:** 목표 위치를 클릭하고 4방향 화살표를 끌어 조절한다. 화살표는 지금 보는 화면 방향으로 움직이므로, 높이는 「전체 보기」처럼 비스듬히 보는 시점에서 조절한다.

## 물체 옮기기 (엔지니어 화면, 실제 장비)

놓을 곳은 `config/place.json`에 물체 종류마다 정해 둔 자리를 쓴다. 작업자 화면에서 저장한 위치는 쓰지 않는다.


1. 펜던트에서 브리지 스크립트 `robot/robot_bridge/hcr_bridge.script`를 실행한다. 스크립트의 `PC_IP`는 이 PC의 IP여야 한다.
2. 「준비 점검」에 실패가 없는지 본다. 실패가 있으면 항목에 나온 방법으로 고친다. 경고는 진행할 수 있다.
3. 로봇이 촬영 대기 자세(홈)인지 본다.
4. 「촬영」을 누르고 검출한 물체, 경로, 놓을 곳을 확인한다.
5. 비상정지 버튼 옆에 사람이 있고 로봇 주변이 비었는지 확인한 뒤 「동작」을 누른다.
6. 다음 물체를 옮기기 전에 놓은 물체를 치우고 「놓을 곳 비우기」를 누른다.

**안전:** 급하게 멈출 때는 화면이 아니라 펜던트 비상정지를 누른다. 앱은 그리퍼가 물체를 실제로 잡았는지 확인하지 않으므로 눈으로 본다.

## 보정과 설정

`code`에서 `uv run python tools/setup_tools.py <도구>`로 실행한다.

| 도구 | 하는 일 |
|---|---|
| `robot` | 지금 로봇 자세를 홈으로 저장하고 카메라 위치를 계산한다. 로봇은 움직이지 않는다 |
| `intrinsics` | 카메라 내부값을 읽는다 |
| `floor` | 홈에서 빈 작업대 depth를 찍는다 |
| `handeye` | 손-눈 보정 |
| `place` | 놓을 곳을 저장한다 |
| `move`, `offset` | 위치 오차를 재고 보정값을 만든다. **`move real`은 실제 로봇을 움직인다** |

카메라는 손목에 있지만 6번 축을 따라 돌지 않는다. 홈을 바꾸면 카메라 위치(`T_base_cam.json`)도 다시 계산하고, 빈 작업대 depth와 물체 사진도 다시 찍어야 한다.

## 폴더 구조 (`code`)

| 폴더 | 내용 |
|---|---|
| `app.py`, `app/` | 앱 실행 파일과 화면 |
| `camera/` | 촬영과 검출: `dice_pick.py`, `find_cylinder.py`(크기로 원통·주사위 찾기), `2_run_all.py`(단계 목록) |
| `robot/` | 로봇 연결, 좌표, 동작: `robot_io.py`, `robot_view.py`, `gripper_tools.py`(그리퍼), `pick_engine.py`(집어서 놓기), `2_to_base.py`, `2_move_path.py`, `robot_model/`, `robot_bridge/`(로봇 쪽 프로그램) |
| `twin/` | 디지털 트윈: `twin_sim.py`, `twin_planner.py`, `twin_obstacles.py` |
| `tools/` | `setup_tools.py`(보정과 설정. 인자 없이 실행하면 도구 목록이 나온다), `readiness.py`(준비 점검) |
| `config/` | 장비 설정과 보정 값 |
| `captures/` | 촬영 사진과 검출 결과 |
| `logs/` | 실행 기록 |
| `docs/` | 성능 검토 문서와 앱 화면 그림 |
| `tests/` | 테스트 |

`robot.json`, `T_base_cam.json`, `place.json` 같은 장비 설정과 `captures/`, 실행 기록은 `.gitignore`에 있어 저장소에 올라가지 않는다. 새로 받은 PC에는 따로 복사하거나 보정 도구로 만든다.

## 테스트

장비 없이 `code`에서 실행한다.

```bash
uv run python -m unittest tests/t03_twin_obstacles.py tests/t04_twin_planner.py tests/t05_twin_sim_and_api.py tests/test_camera_session.py
node --test tests/t06_twin_frontend_helpers.mjs
uv run python tests/t01_camera_check.py
uv run python tests/t02_motion_timing.py
uv run python tests/t11_frame_reuse.py
uv run --with pytest python -m pytest tests/test_dice_pick.py
```

## 지금 상태 (2026-12-29)

한 일

- 작업대를 더 넓게 찍도록 홈 자세를 바꿨다. 보이는 비율은 계산상 49%에서 73%로 는다. 옛 설정은 `code/captures/before_real_1229_165609/`에 있다.
- `code/pick_app/`의 내용을 `code/` 바로 아래로 옮겼다.
- README를 이 파일 하나로 합쳤다.
- 작업자 화면에서 놓는 위치를 골라 저장하게 했다. 3D 화면의 고정된 놓을 곳 표시는 뺐다.
- `feat/operator-digital-twin`을 합쳤다. 정밀 격자, 좌표 표시, 경로 방향 화살표가 들어왔고 원통 충돌 계산이 정확해졌다.

남은 일

- [ ] 새 홈으로 로봇을 처음 보낼 때 펜던트로 저속 이동하며 주변과 케이블을 확인한다. 아직 실제로 움직여 보지 않았다.
- [ ] 놓는 위치 저장과 합친 디지털 트윈을 실제 카메라와 로봇으로 확인한다. 지금까지는 시뮬레이션으로만 확인했다.
- [ ] 새 홈에서 빈 작업대 depth를 다시 찍는다.
- [ ] 위치를 아는 물체로 좌표 오차를 잰다. `offset.json`이 없어 준비 점검 M7이 경고로 나온다.
- [ ] `t05_twin_sim_and_api.py`의 실패 1건(`test_real_eye_in_hand_auto_home_and_fail_closed_and_toctou_epoch`)을 정리한다. 테스트에 옛 홈 높이(320 mm)가 고정돼 있다.
- [ ] 작업대 전체를 봐야 하면 두 자세에서 찍어 합치는 기능을 만든다. 계산상 98% 정도 보인다.
