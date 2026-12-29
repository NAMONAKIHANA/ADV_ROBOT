# ADV_ROBOT

Mech-Eye 3D 카메라와 HCR-3A 로봇으로 물체를 찾아 옮기는 앱과 디지털 트윈.

[비전AI 로봇실습 코드](https://github.com/NAMONAKIHANA/vision-ai-robot-lab)를 바탕으로 시작했다. 날짜별(D1~D9) 실습 안내와 코드는 그 저장소에 있다.

## 실행

```bash
uv sync
cd code/pick_app
uv run python 9_app.py sim
uv run python 9_app.py real
```

`sim`은 장비 없이 시뮬레이션으로, `real`은 실제 카메라와 로봇으로 연다. 기본 주소는 `http://127.0.0.1:8765/`이고 `--port`로 바꾼다. 화면 사용법은 [code/pick_app/README.md](code/pick_app/README.md)에 있다.

## 폴더 구조 (`code/pick_app`)

| 구분 | 파일 |
|---|---|
| 앱 | `9_app.py`, `app/`(화면), `readiness.py`(준비 점검), `pick_engine.py`(집어서 놓기) |
| 디지털 트윈 | `twin_sim.py`, `twin_planner.py`, `twin_obstacles.py`, `robot_view.py`, `robot_model/` |
| 카메라와 검출 | `dice_pick.py`, `find_cylinder.py`, `model_detect.py`(AI 모델 검출) |
| 좌표와 동작 | `robot_io.py`, `2_to_base.py`, `2_move_path.py`, `gripper_tools.py`(그리퍼), `2_run_all.py` |
| 보정과 설정 도구 | `setup_tools.py`(인자 없이 실행하면 도구 목록이 나온다) |
| 로봇 쪽 프로그램 | `robot_bridge/` |
| 테스트 | `tests/` |

`robot.json`, `T_base_cam.json`, `place.json` 같은 장비 설정과 `captures/`, `model.pt`, 실행 기록은 `.gitignore`에 있어 저장소에 올라가지 않는다. 새로 받은 PC에는 따로 복사하거나 보정 도구로 만든다.

## 테스트

장비 없이 `code/pick_app`에서 실행한다.

```bash
uv run python -m unittest tests/t03_twin_obstacles.py tests/t04_twin_planner.py tests/t05_twin_sim_and_api.py tests/test_camera_session.py
uv run python tests/t01_camera_check.py
uv run python tests/t02_motion_timing.py
uv run python tests/t11_frame_reuse.py
uv run --with pytest python -m pytest tests/test_dice_pick.py
```
