# D9 작업자 HMI 리디자인 · 장애물 편집 수정 · 바닥 IK 불가 영역 표시 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** D9 작업자 디지털 트윈(`code/D9/9_app.py`)의 우측 패널 스크롤 버그와 장애물 이동·삭제 버그를 근본 수정하고, `impeccable` 기반 모던 정밀 제어기 디자인 + A형 좌측 세로 책갈피 3탭(`로봇` / `장애물` / `작업`) + 실시간 플랜지·관절 조그/수치 이동 + 바닥 IK 불가 빨간 영역 오버레이를 구현한다.

**Architecture:** Python 백엔드(`twin_planner.py`, `twin_sim.py`, `9_app.py`)를 IK·충돌·안전 검증의 단일 진실 공급원으로 유지하면서 캐시형 바닥 IK 맵(`compute_ik_reach_map`)과 조그/수치 이동 API(`POST /api/twin/jog`)를 확장한다. 프론트엔드(`code/D9/app/`)는 Three.js 기즈모의 히트박스 분리·본체 드래그 이동·IK 빨간 바닥 텍스처를 추가하고, `impeccable` Operate 모드 규율(`PRODUCT.md` → Surface Brief → `craft-floor` → `first-viewport`/`detect` → `DESIGN.md`)으로 작업자 HMI를 전면 개편한다.

**Tech Stack:** Python 3 (stdlib `http.server`, `numpy`, `unittest`, `.venv`), Node.js (`node --test`), Vanilla ES Modules, Three.js (`app/vendor/three.module.min.js`), HTML/CSS, `impeccable` CLI.

**Spec:** `docs/superpowers/specs/2026-12-29-operator-hmi-redesign-and-ik-map-design.md`

## Global Constraints

- `code/D5`~`D8`, `code/D9/pick_engine.py`, `code/dice_pick/hcr_bridge.script`는 수정하지 않는다.
- `SimWorld.snapshot()`의 기존 8개 키(`current_joints`, `current_pose`, `gripper_open`, `held_object_id`, `objects`, `auto_obstacles`, `table_z_mm`, `camera`) 스키마를 깨뜨리지 않는다(`t05` 호환).
- `real` 모드에서 `GET /api/twin`은 로봇에 블로킹 접속하지 않으며, `POST /api/twin/jog`는 실제 로봇을 즉시 움직이지 않고 `PlanVault` 기반 `direct_move` 미리보기(`requires_confirm: true`)만 반환한다. `real` 모드 `mode: "gripper"`는 `400`으로 거절한다.
- 모든 IK·충돌·작업 범위(`workspace_mm`, `z_min_mm`) 검증은 Python 백엔드에서 수행한다.
- 엔지니어 탭·관리자 탭 기능과 기존 단위 테스트(`t01`~`t06`) 및 `extractEditableViaPoints` export를 유지한다.
- Python 테스트 실행기: `& "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe"`, 프론트 헬퍼 테스트: `node --test code/D9/t06_twin_frontend_helpers.mjs`.

## Review Focus

- **`real` 모드 상대 `delta` 조그의 오래된 좌표 방지**: 브라우저가 `delta: { axis, step }`를 보낼 때 서버가 실시간 자세(`read_now()`) 기준으로 계산해 오래된 UI 상태로 오동작하지 않는다 (Task 2 테스트로 검증).
- **관절 조그의 바닥/장애물 충돌 차단**: `mode: "joint"`가 바닥(`z < z_min_mm`)이나 활성 장애물과 충돌하면 `ok: False`로 거절하고 `SimWorld` 상태를 변경하지 않는다 (Task 1 & Task 2 테스트로 검증).
- **자동 매크로 계획의 안전 게이트**: 미리보기 없이 `작업 순서 실행`을 눌렀을 때 `real` 모드이거나 예상치 못한 `detour_proposed`가 발생하면 바로 실행하지 않고 3D 경로 확인 단계에서 멈춘다 (Task 3 & Task 5 검증).
- **입력 필드 포커스 중 `Delete`/`Backspace` 오삭제 방지 및 자동 장애물 보호**: 숫자 입력 중 `Backspace`/`Delete`는 장애물을 지우지 않으며, `source: "auto"` 장애물은 단축키로 삭제되지 않는다 (Task 3 & Task 5 검증).
- **작업 범위 경계 밖 장애물 수치 입력 클램프 & 바닥 IK 불가 셀 판정**: 수치 편집으로 범위를 벗어나도 `workspace_mm` 내부로 정확히 클램핑되고, IK 불가 셀 호버/조회가 일관되게 `false`를 반환한다 (Task 3 테스트로 검증).

---

## File Structure

| 파일 | 역할 |
|---|---|
| `code/D9/twin_planner.py` | `flange_pose_from_joints`, 캐시형 `compute_ik_reach_map`, `plan_jog` (`flange` / `joint` 충돌·IK·범위 검증) |
| `code/D9/twin_sim.py` | `flange_pose_from_joints`, `set_gripper_state` (기존 `snapshot()` 8키 유지) |
| `code/D9/9_app.py` | `/api/twin`에 `ik_reach_map`·`current_flange_pose`·`tool_offset_mm` 추가, `run_status`에 `current_flange_pose` 추가, `real` 논블로킹 `watch` 연동, `POST /api/twin/jog` 라우트 |
| `code/D9/app/twin/scene_helpers.js` | `isPointReachableInMap`, `clampObstacleNumericPatch`, `resolveGoDispatch`, `shouldStopBeforeAutoExecute` 순수 헬퍼 |
| `code/D9/app/twin/gizmo.js` | `zHitMesh` 윗면 상단 분리, 상단 모서리 리사이즈 핸들, `edit` 모드 수동 장애물 본체 직접 드래그 XY 이동, 바닥 호버 IK 불가 레티클 |
| `code/D9/app/twin.js` | `ikReachGroup` 빨간 빗금 바닥 오버레이(`setIkReachVisible`), `animateJogJoints` 부드러운 조그 재생, `onRobotPoseUpdated` 콜백 |
| `PRODUCT.md` | `impeccable` 제품 진실 기록 (`impeccable:product-schema 1`) |
| `code/D9/app/index.html`, `code/D9/app/app.css` | `impeccable` Operate 모드 모던 정밀 제어기 리디자인, 우측 스크롤 수정, A형 좌측 세로 인덱스 책갈피(`로봇` / `장애물` / `작업`), `IK 한계` 토글 |
| `code/D9/app/twin/operator_ui.js` | 3개 책갈피 탭 전환·자동 전환, `로봇` 조그/수치/그리퍼, `장애물` 인스펙터/`Delete` 단축키, `작업` 단순화 큐/반복/안전 게이트 |
| `code/D9/t04_twin_planner.py`, `code/D9/t05_twin_sim_and_api.py`, `code/D9/t06_twin_frontend_helpers.mjs` | 신규 기능 및 Review Focus 회귀 테스트 |
| `DESIGN.md`, `.impeccable/design.json` | 최종 구현 기준 `impeccable` 디자인 시스템 문서화 |

---

### Task 1: Backend IK 바닥 도달 맵 & 플랜지/관절 조그 플래너 (`twin_planner.py`)

**Files:**
- Modify: `code/D9/twin_planner.py`
- Test: `code/D9/t04_twin_planner.py`

**Interfaces:**
- Consumes: `twin_planner._load_deps`, `_flange_from_tip` (`pick_engine`), `check_linear_segment`, `_check_sample_collisions`, `_check_pose_bounds`, `_gripper_volumes`, `_open_gripper_tiers`, `_object_to_obstacle`, `robot_view.link_frames`, `robot_view.matrix_pose`, `robot_view.solve`, `robot_view.joint_path`
- Produces:
  - `flange_pose_from_joints(root: Path | str, joints_deg: list[float] | tuple[float, ...]) -> list[float]` — returns `[x, y, z, rx, ry, rz]` rounded to 2 decimals.
  - `compute_ik_reach_map(root: Path | str, limits, table_z_mm: float = 0.0, step_mm: float = 15.0) -> dict` — cached per `(workspace_mm, round(table_z_mm, 1), round(z_travel, 1), round(tool_offset_mm, 2), tool_rotation_deg, home_joints_deg, round(step_mm, 2))`; returns `{ "x_min", "x_max", "y_min", "y_max", "step_mm", "cols", "rows", "reachable": list[int], "z_floor_mm", "z_travel_mm" }`.
  - `plan_jog(mode: str, target: list[float], *, root: Path | str, limits, gripper: dict, current_pose, current_joints: list[float], objects: list[dict], obstacles: list[dict], table_z_mm: float = 0.0, held_obj: dict | None = None) -> dict` — validates `mode in ("flange", "joint")` and returns `{ "ok", "mode", "path_joints", "end_joints", "end_tip_pose", "end_flange_pose", "collision", "colliding_obstacles", "collision_point", "reason" }`.

- [ ] **Step 1: Write the failing tests in `code/D9/t04_twin_planner.py`**

Add a `TestReachMapAndJog(unittest.TestCase)` test class covering:
- `test_flange_pose_from_joints_matches_fk`: verifies `flange_pose_from_joints(CODE_ROOT, home_joints)` returns 6 finite floats matching `robot_view.matrix_pose(link_frames(dh, home_joints)[6])` within `0.05`.
- `test_compute_ik_reach_map_shape_and_cache`: calls `compute_ik_reach_map(CODE_ROOT, limits, table_z_mm=0.0, step_mm=15.0)` twice; verifies keys (`x_min`, `x_max`, `y_min`, `y_max`, `step_mm`, `cols`, `rows`, `reachable`, `z_floor_mm`, `z_travel_mm`), `len(reachable) == cols * rows`, values strictly `0` or `1`, inner-base corner `(0..45, -115..-100)` has `0`, far outer corner `(420..450, -480..-450)` has `0`, workspace center `(200, -260)` has `1`, and second call returns cached result faster (< 5 ms).
- `test_plan_jog_flange_valid_and_collision_rejected`: from a reachable pose inside `workspace_mm`, verifies a +20 mm flange X jog succeeds (`ok=True`, `len(path_joints) >= 2`, `end_flange_pose[0]` increased by ~20 mm); then places a blocking obstacle directly on that segment and verifies `plan_jog` returns `ok=False`, `collision=True`, and lists the blocking obstacle ID.
- `test_plan_jog_joint_valid_and_zmin_or_obstacle_rejected`: verifies a small valid J1 +5° jog returns `ok=True` with smooth `path_joints`; verifies a joint target that dips tip `z < limits.z_min_mm` or hits an active obstacle returns `ok=False` with a non-empty Korean `reason`.

- [ ] **Step 2: Run the new tests to verify they fail**

Run: `& "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" -m unittest t04_twin_planner.TestReachMapAndJog -v` (with cwd `code/D9`)
Expected: FAIL with `AttributeError` (`flange_pose_from_joints` / `compute_ik_reach_map` / `plan_jog` not defined).

- [ ] **Step 3: Implement `flange_pose_from_joints`, `compute_ik_reach_map`, and `plan_jog` in `code/D9/twin_planner.py`**

- `_IK_REACH_CACHE: dict[tuple, dict]` protected by `_IK_REACH_CACHE_LOCK = threading.Lock()`.
- `flange_pose_from_joints(root, joints_deg)`: loads `dh`, computes `rv.matrix_pose(rv.link_frames(dh, joints_deg)[6])`, rounds each value to 2 decimals.
- `compute_ik_reach_map(root, limits, table_z_mm=0.0, step_mm=15.0)`:
  - Cell grid covering `workspace_mm` XY with `cols = max(1, int(math.ceil((x_hi - x_lo) / step_mm)))`, `rows = max(1, int(math.ceil((y_hi - y_lo) / step_mm)))`; cell `(c, r)` center is `(min(x_hi, x_lo + (c + 0.5) * step_mm), min(y_hi, y_lo + (r + 0.5) * step_mm))`.
  - `z_floor = max(float(limits.z_min_mm), float(table_z_mm) + 23.0)`, `z_travel = min(float(limits.workspace_mm[2][1]), float(limits.travel_z_mm or 140.0))`, `z_mid = 0.5 * (z_floor + z_travel)`.
  - Neighbor BFS warm-start: find initial reachable seed near workspace center using `home_joints_deg`, propagate solved `q_travel` across 4-neighbors to accelerate convergence, and for each cell verify `q_travel is not None` AND `q_floor is not None` (seeded from `q_travel`) AND `q_mid is not None` (continuous vertical check, no `JUMP_DEG` break on `z_travel -> z_mid -> z_floor` using `q_travel` and `q_floor`). Row-major `reachable[r * cols + c]` (`0` or `1`).
- `plan_jog(...)`:
  - `mode == "flange"`: converts target 6-tuple flange pose to tip pose via `rv.pose_matrix(target) @ np.linalg.inv(to_flange)`, checks `_check_pose_bounds`, and calls `check_linear_segment` against active obstacles + non-held objects.
  - `mode == "joint"`: validates 6 finite angles within `[-360.0, 360.0]`, computes `rv.joint_path(current_joints, target)` (sampling at least every 2°), validates endpoint tip pose with `_check_pose_bounds`, validates every intermediate sample tip `z >= limits.z_min_mm` and `_check_sample_collisions` against active obstacles + non-held objects.

- [ ] **Step 4: Run `t04_twin_planner.py` (full suite) to verify pass**

Run: `& "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" -m unittest t04_twin_planner -v` (with cwd `code/D9`)
Expected: All tests PASS.

- [ ] **Step 5: Commit Task 1**

```bash
git add code/D9/twin_planner.py code/D9/t04_twin_planner.py
git commit -m "feat(D9): add cached IK floor reachability map and flange/joint jog planner"
```

---

### Task 2: Backend `/api/twin/jog`, `ik_reach_map`, `current_flange_pose`, & Non-Blocking Real Sync (`twin_sim.py`, `9_app.py`)

**Files:**
- Modify: `code/D9/twin_sim.py`
- Modify: `code/D9/9_app.py`
- Test: `code/D9/t05_twin_sim_and_api.py`

**Interfaces:**
- Consumes: Task 1's `twin_planner.flange_pose_from_joints`, `twin_planner.compute_ik_reach_map`, `twin_planner.plan_jog`.
- Produces:
  - `SimWorld.flange_pose_from_joints(joints_deg: list[float] | tuple[float, ...]) -> list[float]`
  - `SimWorld.set_gripper_state(action: str, *, all_obstacles: list[dict] | None = None) -> dict` (updates gripper open/close + object pickup/drop via `apply_waypoint` without modifying `snapshot()` keys)
  - `GET /api/twin` adds `"ik_reach_map"`, `"current_flange_pose"`, `"tool_offset_mm"`
  - `GET /api/twin/run_status` adds `"current_flange_pose"`
  - `POST /api/twin/jog` registered in `POST_ROUTES` (`App.twin_jog`): accepts `{ "mode": "flange"|"joint"|"gripper", "target"?: [6 floats], "delta"?: { "axis": str, "step": float }, "action"?: "open"|"close" }`.

- [ ] **Step 1: Write the failing tests in `code/D9/t05_twin_sim_and_api.py`**

Add `TestJogAndIkReachApi(unittest.TestCase)` covering:
- `test_twin_includes_ik_reach_map_and_flange_pose`: calls `app.twin({})` in `sim` mode; verifies `ik_reach_map` has `cols`, `rows`, `reachable`, `current_flange_pose` has 6 floats, `tool_offset_mm > 0`, and `SimWorld.snapshot()` still has its exact 8 keys.
- `test_sim_jog_flange_delta_and_absolute_updates_sim`: sends `delta: {"axis": "x", "step": 20.0}` and absolute `target` to `app.twin_jog(...)` (starting from a reachable workspace pose); verifies `ok=True`, `applied=True`, `len(path_joints) >= 2`, `current_flange_pose` updates, and `current_joints` persisted in `SimWorld`.
- `test_sim_jog_joint_and_collision_rejection`: sends valid J1 delta (`+5.0°`) → `ok=True`; sends joint move colliding with an obstacle or dipping below `z_min_mm` → `ok=False` and `SimWorld` joints remain unchanged.
- `test_sim_jog_gripper_open_close`: calls `mode="gripper", action="close"` and `action="open"` in `sim` mode; verifies `gripper_open` toggles cleanly.
- `test_real_jog_never_moves_hardware_and_resolves_delta_from_live_read`: mocks a `real=True` `App` with mocked `robot_io.read_now()` returning a shifted live flange pose (different from `home_pose`); verifies:
  1. `mode="gripper"` raises `Reply(..., 400)`.
  2. `mode="flange", delta={"axis": "x", "step": 10.0}` resolves against the mocked live `read_now()` pose (NOT `home_pose`), returns `ok=True, requires_confirm=True, plan={..., "token": ...}`, and calls zero motion methods.
- `test_real_twin_nonblocking_watch_pose`: verifies `App.twin({})` in `real=True` reads non-blockingly from an existing `self.watch` if present, and never opens a new socket when `self.watch is None`.

- [ ] **Step 2: Run the new tests to verify they fail**

Run: `& "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" -m unittest t05_twin_sim_and_api.TestJogAndIkReachApi -v` (with cwd `code/D9`)
Expected: FAIL (`twin_jog` / `ik_reach_map` missing).

- [ ] **Step 3: Implement `twin_sim.py` helpers and `9_app.py` routes & pose sync**

- In `code/D9/twin_sim.py`:
  - Add `flange_pose_from_joints(self, joints_deg)` returning `[round(v, 2) + 0.0 for v in rv.matrix_pose(rv.link_frames(dh, joints_deg)[6])]`.
  - Add `set_gripper_state(self, action: str, *, all_obstacles=None)` invoking `apply_waypoint` at current pose/joints with `gripper_action=action` so object grasp/release behaves consistently with `SimWorld`.
- In `code/D9/9_app.py`:
  - Add helper `_watch_live_pose_unlocked(self)` that ONLY reads cached/non-blocking status from `self.watch` if `self.watch is not None` (swallowing socket/SafetyError and never opening a connection).
  - Add `ik_reach_map`, `current_flange_pose`, and `tool_offset_mm` to `App.twin()`, `current_flange_pose` to `TwinRunner.status()` and `App.twin_sim_reset()`.
  - Add `App.twin_jog(self, body)` and register `"/api/twin/jog": App.twin_jog` in `POST_ROUTES`:
    - Reject `409 BUSY` if `self.twin_runner.is_active()`.
    - Resolve `delta` (`axis` in `("x","y","z","rx","ry","rz")` or `("j1".."j6")`, finite `step`) server-side against `SimWorld` (`sim`) or live `robot_io.read_now(True, limits)` (`real`).
    - In `sim`: handle `gripper` via `self.sim.set_gripper_state(...)` + invalidate vault/bump epoch; handle `flange`/`joint` via `planner.plan_jog(...)` and on `ok=True` call `self.sim.set_live_joints(res["end_joints"])`, invalidate vault/bump epoch, and return `{ ok: True, applied: True, mode, path_joints, current_joints, current_pose, current_flange_pose, gripper_open, held_object_id, objects }`.
    - In `real`: reject `mode == "gripper"` with `Reply("실제 장비에서는 펜던트 또는 확인된 이동 경로를 통해서만 그리퍼를 조작할 수 있습니다.", 400)`. For `flange`/`joint`, compute target tip pose (converting flange or FK of joint target), run `planner.plan_request({"action": "direct_move", "target": {...}}, ..., vault=self.vault)`, bind token to `plan_epoch`, and return `{ ok: bool(plan.get("ok")), requires_confirm: True, plan, reason: plan.get("reason", "") }`.

- [ ] **Step 4: Run `t05_twin_sim_and_api.py` (full suite) to verify pass**

Run: `& "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" -m unittest t05_twin_sim_and_api -v` (with cwd `code/D9`)
Expected: All existing + new tests PASS.

- [ ] **Step 5: Commit Task 2**

```bash
git add code/D9/twin_sim.py code/D9/9_app.py code/D9/t05_twin_sim_and_api.py
git commit -m "feat(D9): expose /api/twin/jog, ik_reach_map, and live flange pose telemetry"
```

---

### Task 3: Frontend Pure Helpers, 3D Obstacle Drag/Hitbox Fix, & Floor IK Red Overlay (`scene_helpers.js`, `gizmo.js`, `twin.js`)

**Files:**
- Modify: `code/D9/app/twin/scene_helpers.js`
- Modify: `code/D9/app/twin/gizmo.js`
- Modify: `code/D9/app/twin.js`
- Test: `code/D9/t06_twin_frontend_helpers.mjs`

**Interfaces:**
- Consumes: Task 2's `/api/twin` fields (`ik_reach_map`, `current_flange_pose`, `tool_offset_mm`) and `/api/twin/jog` `path_joints`.
- Produces:
  - In `scene_helpers.js`:
    - `isPointReachableInMap(x, y, reachMap) -> boolean` (returns `true` if `reachMap` is null/empty; maps `(x, y)` to clamped `(col, row)` cell and returns `reachable[row * cols + col] === 1`).
    - `clampObstacleNumericPatch(obs, patch, workspaceBox) -> obs` (validates finite numbers, clamps `width_x_mm`/`width_y_mm` to `[20, span]`, `height_mm` to `[10, 350]`, `yaw_deg` to `[-180, 180]`, and clamps `x_mm`/`y_mm` keeping full footprint inside `workspaceBox`).
    - `resolveGoDispatch({ pausedConfirmToken, draftPlan, activeTask, loopMode, macroSteps, repeatCount, repeatInfinite, autoDest }) -> { kind: "resume"|"draft"|"auto_remaining"|"fixed_sequence"|"none", label: string, runnable: boolean }`
    - `shouldStopBeforeAutoExecute({ real, plan }) -> boolean` (returns `true` if `real === true` or `plan?.status === "detour_proposed"` or `!plan?.ok`).
    - `canDeleteSelectedObstacleOnKey({ key, activeTag, isContentEditable, hasOpenDialog, selectedObstacle }) -> boolean`
  - In `twin.js` (`twinScene` API):
    - `setIkReachVisible(enabled: boolean)`, `isIkReachVisible() -> boolean`
    - `animateJogJoints(pathJoints: number[][], finalPatch?: object)` (plays smooth 60fps joint animation over ~0.25–0.45s then applies `finalPatch` cleanly)
    - `getCurrentPoseSnapshot() -> { current_joints, current_pose, current_flange_pose, gripper_open, tool_offset_mm }`

- [ ] **Step 1: Write the failing unit tests in `code/D9/t06_twin_frontend_helpers.mjs`**

Add Node tests for:
- `isPointReachableInMap`: reachable cell → `true`, unreachable cell → `false`, edge/clamped coordinates, missing map → `true`.
- `clampObstacleNumericPatch`: oversized width/height/XY clamped strictly inside `workspaceBox`, cylinder keeps `width_y_mm === width_x_mm`, `NaN` patch fields preserve original value.
- `resolveGoDispatch`: verifies exact priority order (`resume` > `draft` > `auto_remaining` > `fixed_sequence` > `none`) and Korean button labels (`새 경로 확정 · 이어가기`, `로봇 이동 실행 (1회)`, `자동 수거 실행`, `작업 순서 실행 (2단계 × 3회)`, `작업 순서 실행 (2단계 × 무한)`).
- `shouldStopBeforeAutoExecute`: `sim` + `clear` → `false`; `sim` + `detour_proposed` → `true`; `real` + `clear` → `true`; `ok: false` → `true`.
- `canDeleteSelectedObstacleOnKey`: `Delete`/`Backspace` with `source: "manual"` outside inputs → `true`; inside `<INPUT>`/`<TEXTAREA>`/`<SELECT>` or open dialog → `false`; `source: "auto"` → `false`.

- [ ] **Step 2: Run `t06_twin_frontend_helpers.mjs` to verify new tests fail**

Run: `node --test code/D9/t06_twin_frontend_helpers.mjs`
Expected: FAIL (missing exported helper functions).

- [ ] **Step 3: Implement pure helpers in `code/D9/app/twin/scene_helpers.js`**

Export `isPointReachableInMap`, `clampObstacleNumericPatch`, `resolveGoDispatch`, `shouldStopBeforeAutoExecute`, `canDeleteSelectedObstacleOnKey` with zero DOM/Three.js dependencies.

- [ ] **Step 4: Run `t06_twin_frontend_helpers.mjs` to verify pass**

Run: `node --test code/D9/t06_twin_frontend_helpers.mjs`
Expected: All tests PASS.

- [ ] **Step 5: Fix obstacle gizmo hitbox/body-drag & add IK hover indicator in `code/D9/app/twin/gizmo.js`**

- Reposition `zHitMesh`: `CylinderGeometry(20, 20, 90, 12).rotateX(Math.PI / 2)` at `z = 61` (local `z = +16 .. +106` above obstacle top face), completely separating it from obstacle top surface (`z = 0`).
- Move `cornerHandles` in `showObstacleHandles(obs)` from `z = 8` to `z = h + 2` (top corners) so resizing is unobscured from oblique/top views.
- In `onPointerDown` (`mode === "edit"`): after checking handles, check `findHitObstacle(obsMeshes)`. If hit obstacle has `source === "manual"`, select it (`onSelectObstacle(obs.id)`) and start a pending body-drag (`type: "obs_move"`, `hasDragged: false`, `startClientX/Y`) on plane `obs.z_base_mm` (`ev.stopImmediatePropagation()`, disable `OrbitControls`). In `onPointerMoveDrag`, only start moving once pointer moves `> DRAG_START_PX`; in `finishDrag`, only call `onObstacleCommit` if `hasDragged` is true (so simple clicks just select cleanly without redundant API writes!).
- In `updateHover` (`pick_place` / `direct_move` floor hover): query `isPointReachableInMap(cl.x, cl.y, c.ikReachMap)`. When `false` (and `c.ikReachVisible !== false`), render `floorReticle` in `#dc2626` with tag `"도달 불가 구역"`.

- [ ] **Step 6: Add floor IK red overlay & smooth jog animation in `code/D9/app/twin.js`**

- Add `ikReachGroup` to `scene` (default visible: `ikReachVisible = true`).
- `buildIkReachOverlay(d, z0)`: draws `d.ik_reach_map` on an offscreen `<canvas>` (8px per cell with smoothed edge & crisp diagonal red hatching `rgba(220, 38, 38, 0.24)` + border stroke `rgba(220, 38, 38, 0.65)`), maps onto a `PlaneGeometry(x_max - x_min, y_max - y_min)` centered at `((x_min+x_max)/2, (y_min+y_max)/2, z0 + 0.5)` with `depthWrite: false, transparent: true, renderOrder: 1`.
- Pass `ikReachMap: data?.ik_reach_map || null` and `ikReachVisible` in `gizmo`'s `getContext()`.
- Add `animateJogJoints(pathJoints, finalPatch)` using the existing `rafId` loop (smooth playback over ~260–420 ms, applying `finalPatch` on completion and invoking `callbacks.onRobotPoseUpdated`).
- Expose `setIkReachVisible`, `isIkReachVisible`, `animateJogJoints`, `getCurrentPoseSnapshot` on `twinScene`.

- [ ] **Step 7: Verify JS module syntax and `t06` tests**

Run: `node --test code/D9/t06_twin_frontend_helpers.mjs`
Expected: PASS.

- [ ] **Step 8: Commit Task 3**

```bash
git add code/D9/app/twin/scene_helpers.js code/D9/app/twin/gizmo.js code/D9/app/twin.js code/D9/t06_twin_frontend_helpers.mjs
git commit -m "feat(D9): fix obstacle body-drag/hitbox, add floor IK red overlay and jog animation"
```

---

### Task 4: Impeccable Setup (`PRODUCT.md`, Surface Brief) & Operator HMI Redesign (`index.html`, `app.css`)

**Files:**
- Create: `PRODUCT.md`
- Create/Update: Impeccable surface brief via `impeccable surface-brief write code/D9/app/index.html ...`
- Modify: `code/D9/app/index.html`
- Modify: `code/D9/app/app.css`

**Interfaces:**
- Consumes: Approved v2 bookmark architecture (`로봇` / `장애물` / `작업` A-style left vertical index rail), `impeccable/reference/craft-floor.md` (read immediately before editing UI).
- Produces: Stable DOM structure and IDs for Task 5 (`operator_ui.js`), verified scroll behavior on `.op-sidebar-scroll`, and modern precision robotics HMI styling across all states (`default`, `hover`, `focus-visible`, `active`, `disabled`, `error`, `selected`).

- [ ] **Step 1: Write `PRODUCT.md` at repo root (`impeccable:product-schema 1`)**

Capture the confirmed D9 product truth (Platform: `web`, Users: factory/lab robot operators + engineers + managers, Product Purpose: safe interactive 3D digital twin & direct control for HCR-3A collaborative robot with real-time collision/IK safety, Operating Context: local desktop/touchscreen HMI served by `9_app.py`, Capabilities & Constraints: Python single-source collision/IK, real-mode `moveLinear` safety interlocks, no build step). No visual tokens or palettes in `PRODUCT.md`.

- [ ] **Step 2: Write the Operate-mode Direction Contract via `impeccable surface-brief`**

Write a temp brief file in scratch and run:
`& "C:\Users\125\.agents\skills\impeccable\scripts\impeccable.cmd" surface-brief write code/D9/app/index.html <brief-file> code/D9/app/app.css`
Include all 6 required blocks (`THESIS`, `OWN-WORLD`, `STORY`, `FIRST VIEWPORT`, `FORM` with `seed: none (pinned)` quoting the user's bookmark & modern HMI direction, and the verbatim `FINISH` exit condition), then read it back with `surface-brief read code/D9/app/index.html` to verify all blocks are present.

- [ ] **Step 3: Read `C:\Users\125\.agents\skills\impeccable\reference\craft-floor.md` immediately before editing UI files**

Verify every craft-floor ban and reflex before modifying `index.html` and `app.css`.

- [ ] **Step 4: Redesign `code/D9/app/index.html` (`#view-operator` + header)**

- Keep all `#view-engineer`, `#view-manager`, `#confirm`, `#moving`, `#app-bar` IDs intact so `app.js` works unchanged.
- In `#twin-stage`:
  - Add `#twin-ik-toggle` (`IK 한계`, `aria-pressed="true"`) button to `.twin-toolbar-right`.
  - Add `#twin-ik-legend` subtle bottom-left legend pill (`빨간 구역: IK 도달 불가`).
- In `#op-sidebar` (wrapped in `.op-sidebar-dock`):
  - Left vertical bookmark rail `<nav class="bm-rail" role="tablist" aria-orientation="vertical" aria-label="제어 패널 책갈피">` with 3 buttons:
    - `#bm-tab-robot` (`data-sidebar-tab="robot"`): `로봇`
    - `#bm-tab-obstacles` (`data-sidebar-tab="obstacles"`): `장애물` + `<span id="op-obstacle-count" class="bm-count">0</span>`
    - `#bm-tab-task` (`data-sidebar-tab="task"`): `작업` + `<span id="op-task-count" class="bm-count">0</span>`
  - Sidebar header `.bm-head`: `#bm-panel-title`, `#bm-panel-meta`, and `#op-sync-pose` (`자세 읽기`, shown in `real` mode).
  - Persistent compact `#op-collision-card` pinned directly above `.op-sidebar-scroll` when active (never hidden inside another tab).
  - `.op-sidebar-scroll` containing 3 tab panels (`role="tabpanel"`):
    1. `#bm-pane-robot`: segmented `플랜지 좌표 (mm)` / `관절각 (deg)` switcher (`[data-jog-mode]`), step selector (`[data-jog-step]` = `1, 5, 10, 25`), 6 axis jog/input rows for Flange (`#jog-cart-rows`: `x, y, z, rx, ry, rz`) and Joint (`#jog-joint-rows`: `j1..j6`), `#op-jog-apply` (`입력값으로 이동`), `#op-jog-home` (`홈 자세`), complementary live telemetry grid (`#op-sub-telemetry`), gripper buttons (`#op-grip-open`, `#op-grip-close`), and compact direct-move gripper / via-point context bars (`#op-direct-gripper`, `#op-via-bar`).
    2. `#bm-pane-obstacles`: `#op-obs-inspector` selected manual obstacle card (name, `#op-obs-delete-sel` `삭제 (Del)`, 6 numeric fields `#obs-in-x`, `#obs-in-y`, `#obs-in-h`, `#obs-in-wx`, `#obs-in-wy`, `#obs-in-yaw`, 1-line gesture hint), empty selection prompt, and full scrollable `#op-obstacle-list` + `#op-obstacles-clear` (`수동 전체 삭제`).
    3. `#bm-pane-task`: segmented `순서 작업` (`fixed_sequence`) / `자동 수거` (`auto_remaining`), `#op-fixed-panel` (live draft card `#op-draft-card` + `#op-add-macro` `+ 아래 순서에 담기`, numbered `#op-step-list` + `#op-clear-steps`, compact repeat bar `#op-repeat-one` / `#op-repeat-minus` / `#op-repeat-val` / `#op-repeat-plus` / `#op-repeat-inf`, `#op-preview-all`, collapsed `<details class="op-adv-options">` for `#op-sim-respawn`/`#op-rescan-loop`/`#op-sim-auto`, compact preset bar `#op-macro-select`/`#op-macro-save`/`#op-macro-delete`), and `#op-auto-panel` (concise 1-card summary + `#op-auto-dest-label` + `#op-auto-sim-auto` + `#op-auto-preview`).
  - Remove `#twin-more` legacy drawer from `#view-operator`.
  - Keep pinned bottom `#op-confirm-box` (`#op-run-progress`, `#op-estop`, `#op-go`, `#op-stop-loop`).

- [ ] **Step 5: Rewrite `code/D9/app/app.css` with modern precision robotics HMI visual language**

- Replace dated teal/yellow variables with restrained precision tokens (`--bg-ground: #f4f6f8`, `--surface: #ffffff`, `--surface-muted: #f8fafc`, `--shell: #0f172a`, `--ink: #0f172a`, `--ink-2: #475569`, `--ink-3: #64748b`, `--line: #e2e8f0`, `--line-strong: #cbd5e1`, `--accent: #0284c7`, `--accent-hover: #0369a1`, `--ok: #16a34a`, `--warn: #d97706`, `--danger: #dc2626`, `--mono: "Cascadia Mono", "Consolas", ui-monospace, monospace`).
- Guarantee `.op-sidebar-scroll > * { flex-shrink: 0; }` and `.op-sidebar-scroll { flex: 1 1 auto; min-height: 0; overflow-y: auto; }` so scrolling ALWAYS works regardless of list length.
- Style `.bm-rail` A-style vertical index bookmarks seamlessly merged into `.op-sidebar` on desktop, converting cleanly to a crisp horizontal 3-tab bookmark strip on narrow/mobile viewports (`@media (max-width: 960px)`).
- Ensure `.twin-top-bar` right edge clears `.bm-rail` (`right: 3.2rem` on desktop) so bookmarks never collide with top toolbar buttons.
- Preserve responsive & clean styling for `#view-engineer`, `#view-manager`, and `dialog`.

- [ ] **Step 6: Commit Task 4**

```bash
git add PRODUCT.md code/D9/app/index.html code/D9/app/app.css
git commit -m "feat(D9): redesign operator HMI with impeccable tokens and left vertical bookmark tabs"
```

---

### Task 5: Operator UI Controller Wiring (`app/twin/operator_ui.js`)

**Files:**
- Modify: `code/D9/app/twin/operator_ui.js`
- Test: `code/D9/t06_twin_frontend_helpers.mjs`

**Interfaces:**
- Consumes: Task 2's `/api/twin/jog` & `current_flange_pose` / `ik_reach_map`, Task 3's `scene_helpers.js` helpers & `twinScene.setIkReachVisible` / `animateJogJoints`, Task 4's DOM IDs.
- Produces: Complete interactive behavior for all 3 bookmark tabs while preserving the exported `extractEditableViaPoints` function.

- [ ] **Step 1: Wire bookmark tabs & contextual auto-switching in `operator_ui.js`**

- Add `ui.activeTab` (`"robot" | "obstacles" | "task"`), `setSidebarTab(tab, opts)` updating `aria-selected`, `tabIndex`, `.active`, panel `[hidden]`, `#bm-panel-title`, `#bm-panel-meta`, and keyboard navigation (`ArrowUp`/`ArrowDown`/`Home`/`End` on `.bm-rail`).
- Auto-switch rules per spec Section 4.1:
  - `add_box`, `add_cylinder`, `edit`, or obstacle selection → `"obstacles"`.
  - `pick_place` destination picked or `+ 아래 순서에 담기` → `"task"`.
  - `direct_move` tool selected → `"robot"`.
- After `onObstacleCommit` for a newly created obstacle (when `ui.toolMode === "add_box" || ui.toolMode === "add_cylinder"`), switch `setToolMode("edit")` automatically so the next drag moves/edits it immediately.

- [ ] **Step 2: Wire `로봇` tab live telemetry, `−/+` delta jogs, numeric submit, gripper, & `real` sync**

- Track `ui.jogMode` (`"flange" | "joint"`), `ui.jogStep` (`1 | 5 | 10 | 25`), `ui.robotPose` (`current_joints`, `current_pose`, `current_flange_pose`, `gripper_open`), and `ui.jogInputsDirty` (never overwrite an input currently focused by the user!).
- `syncRobotTelemetry(snap)` populates Flange & Joint inputs + complementary 6-cell live readout + gripper active state; updates on `onDataLoaded`, `run_status` ticks, `onRobotPoseUpdated`, and `/api/twin/jog` replies.
- `−/+` buttons send `{ mode: ui.jogMode, delta: { axis, step: dir * ui.jogStep } }` to `POST /api/twin/jog`.
- `입력값으로 이동` (and Enter inside axis input) sends `{ mode: ui.jogMode, target: [6 parsed floats] }` to `POST /api/twin/jog`.
- Handle `/api/twin/jog` response:
  - If `res.ok && res.applied`: call `twinScene.animateJogJoints(res.path_joints, res)` and update `ui.robotPose`, clear collision card, show crisp status pill.
  - If `res.ok && res.requires_confirm && res.plan`: load `res.plan` as `ui.draftPlan` (`twinScene.setDraftPlan(res.plan, { showFloatingActions: true })`), update collision card & `#op-go` so operator reviews and confirms safely (`real` mode).
  - If `!res.ok`: show collision/reach-limit card & notice without moving.
- Wire `#op-grip-open` / `#op-grip-close`: in `sim`, call `POST /api/twin/jog` with `{ mode: "gripper", action }`; in `real`, disable buttons with tooltip `"실제 장비는 펜던트 또는 이동 경로로만 조작합니다"`.
- Wire `#op-sync-pose` (`real` mode): calls `POST /api/test/robot` and updates telemetry & 3D pose.

- [ ] **Step 3: Wire `장애물` tab selected inspector, `Delete`/`Backspace` shortcut, & scrollable list**

- `renderSelectedObstacleInspector()` populates `#op-obs-inspector` whenever a `manual` obstacle is selected; editing any of the 6 fields (`X, Y, H, W, D, Yaw`) on `change`/Enter runs `clampObstacleNumericPatch` and calls `commitObstacle(clamped)`.
- Add `window.addEventListener("keydown", ...)` using `canDeleteSelectedObstacleOnKey(...)` to call `deleteObstacle(ui.selectedObstacleId)` cleanly on `Delete` or `Backspace`.
- Render `#op-obstacle-list` highlighting the currently selected row, with checkbox toggle, click-to-select, and `✕` delete icon for manual obstacles.

- [ ] **Step 4: Wire `작업` tab simplified queue/repeat, smart defaults, & `#op-go` safety gate**

- Set smart defaults on init/mode sync: in `sim`, default `#op-sim-respawn` and `#op-sim-auto` and `#op-auto-sim-auto` to `checked = true` (unless user manually unchecked).
- `addCurrentTaskToMacro()` appends step to `ui.macroSteps`, **clears `ui.activeTask` / `ui.draftPlan` / `twinScene.clearDraftPlan()`** so `#op-go` cleanly shifts to `작업 순서 실행 (K단계 × N회)`, and updates `#op-task-count`.
- Use `resolveGoDispatch(...)` inside `refreshControls()` to drive `#op-go`'s exact enabled state and Korean label.
- Inside `handleApprove()`: if dispatch is `"fixed_sequence"` or `"auto_remaining"` and no up-to-date macro `ui.draftPlan` exists, auto-call `planTask(macroReq)` first; if `shouldStopBeforeAutoExecute({ real: isRealMode(), plan: res })` is `true`, display the 3D path + notice and return (requiring explicit operator confirmation on the next click); otherwise proceed to `askConfirm` + `/api/twin/execute`.
- Wire `#twin-ik-toggle` (`IK 한계`) to `twinScene.setIkReachVisible(!on)` and sync `#twin-ik-legend`.

- [ ] **Step 5: Run `t06_twin_frontend_helpers.mjs` to verify `extractEditableViaPoints` and all helpers pass**

Run: `node --test code/D9/t06_twin_frontend_helpers.mjs`
Expected: All tests PASS.

- [ ] **Step 6: Commit Task 5**

```bash
git add code/D9/app/twin/operator_ui.js
git commit -m "feat(D9): wire bookmark tabs, robot jog/numeric control, obstacle inspector, and intuitive task flow"
```

---

### Task 6: Full Test Suite Verification, Impeccable Live Inspection/Review & `DESIGN.md`

**Files:**
- Create: `DESIGN.md`, `.impeccable/design.json` (generated by `impeccable` documenter after finish review)
- Verify: `code/D9/t01`~`t06`, `.impeccable/review/*.png`, `impeccable detect --json`

- [ ] **Step 1: Run all D9 automated tests (Python + Node)**

Run:
```powershell
& "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" -m unittest discover -s code/D9 -p "t0[3-5]*.py" -v
node --test code/D9/t06_twin_frontend_helpers.mjs
```
Expected: Every test in `t03`, `t04`, `t05`, and `t06` PASSES with 0 failures.

- [ ] **Step 2: Run `impeccable detect --json` on modified UI files**

Run: `& "C:\Users\125\.agents\skills\impeccable\scripts\impeccable.cmd" detect --json code/D9/app/index.html code/D9/app/app.css`
Fix any mechanical findings before visual capture.

- [ ] **Step 3: Boot local sim server and inspect live render with `impeccable first-viewport` + interactive checks**

Start `python code/D9/9_app.py sim --no-browser --port 8765`, run:
`& "C:\Users\125\.agents\skills\impeccable\scripts\impeccable.cmd" first-viewport http://127.0.0.1:8765/ --thesis "#view-operator" --action "#op-go" --capture .impeccable/review`
Inspect `.impeccable/review/desktop.png` and `.impeccable/review/mobile.png` via `read_file`, plus verify live interactive flows (bookmark tab switching, robot jog, adding/dragging/deleting obstacles, scrolling obstacle list, red IK floor zone). Fix any visual gaps in one batch and re-verify once.

- [ ] **Step 4: Run fresh `impeccable` finish review & generate `DESIGN.md` + `.impeccable/design.json`**

Spawn fresh reviewer subagent with the screenshots, direction contract, `craft-floor.md`, and detect findings; act on disposition (`ship` / `fix`). Once `ship`, generate `DESIGN.md` and `.impeccable/design.json` from the built system via documenter, stop the temporary sim server, and commit.

```bash
git add DESIGN.md .impeccable/design.json
git commit -m "docs(D9): record impeccable DESIGN.md and design tokens for operator HMI"
```
