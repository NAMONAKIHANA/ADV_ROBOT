# Operator Interactive Digital Twin & Intuitive Loop Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build the 3-role dashboard shell (`작업자` | `엔지니어` | `관리자`) and the Operator (`작업자`) Interactive 3D Digital Twin with visual click-to-move/pick-and-place, floor-plus-Z-arrow manual obstacles/via-points, depth-camera auto obstacles, full-body HCR-3A collision detection & safe detour proposal, 3D floating icon confirmation (`✓`/`▲`/`✕` + Yes/No modal), and 2-mode macro loops (`fixed_sequence` & `auto_remaining`), supporting both `real`/`sim` and `eye_to_hand`/`eye_in_hand`.

**Architecture:** Python backend modules under `code/D9/` (`twin_obstacles.py`, `twin_planner.py`, `twin_sim.py`) act as the single source of truth for depth segmentation, HCR-3A FK/IK + link-capsule + gripper + held-object collision checking, workspace-bounded detour planning (Over-the-top → 2D XY A* + string-pulling → 3D layered A*), and single-use execution tokens. `code/D9/9_app.py` adds `sim`/`real` CLI dispatch, `/api/twin/*` and `/api/manager/summary` endpoints, and a non-blocking background `TwinRunner` worker with `paused_for_confirm`/`resume`/`stop`. The vanilla ES-module Three.js frontend (`code/D9/app/`) splits the UI into a persistent common header + 3 role tabs while preserving all existing Engineer D9 panels untouched.

**Tech Stack:** Python 3.11 (`C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe`), `numpy`, `opencv-python` (`cv2`), stdlib `http.server` / `threading` / `unittest`; Three.js (`code/D9/app/vendor/three.module.min.js`, `OrbitControls.js`), vanilla ES Modules, CSS3.

**Spec:** `docs/superpowers/specs/2026-12-28-operator-digital-twin-design.md`

## Global Constraints

- **Modification boundary:** Only create/edit files inside `code/D9/` (and `docs/superpowers/`). Never modify `code/D5`–`code/D8`, `code/dice_pick/hcr_bridge.script`, or `code/D9/pick_engine.py`.
- **Backward compatibility:** `App(root)` default `real=True`, all existing `/api/*` endpoints, `demo_log.csv` columns, `t01_camera_check.py`, and `t02_motion_timing.py` must continue working unchanged.
- **Hard safety cage:** Every Operator Twin target, via-point, and A* detour waypoint must stay strictly inside `D6/robot.json` `workspace_mm` XY (`X [0, 450]`, `Y [-480, -100]`) and Z (`[z_min_mm, workspace_mm.z[1]]`); real execution always calls `robot_io.move_to(..., xy_free=False)` and caps speed at `<= limits.speed_max_mm_s`.
- **Bridge protocol:** Only linear Cartesian moves (`move_linear` via `robot_io.move_to`) and gripper DO (`connect_gripper`) are sent; consecutive IK samples along every linear segment must satisfy `JUMP_DEG <= 10.0°`.
- **Zero-unconfirmed motion:** Clicking/dragging never moves the robot. Every `/api/twin/execute` and `/api/twin/resume` requires an unused single-use `token`, `confirm: true`, and `estop_ok: true`. Any new/changed path mid-loop in `real` mode pauses at `paused_for_confirm` and displays 3D floating `✓`/`▲`/`✕` icon controls with `"이 새로운 경로를 확정하고 작업을 이어서 하시겠습니까?"` (`예`/`아니오`) confirmation.
- **Zero numeric typing for operators:** All operator positioning, obstacle creation, via-points, and loop setup use 3D clicks, floor drags, vertical Z-arrow drags, and steppers/toggles.
- **Test runner:** Run Python tests with `& "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe"` from `code/D9` and JS syntax checks with `node --check`.

## Review Focus

- **Outer boundary obstacle intrusion:** An obstacle sitting up to `+80 mm` outside `workspace_mm` XY still projects its safety margin inside `workspace_mm`; A* must route around that projected margin while keeping all TCP waypoints strictly inside `workspace_mm` XY (tested in Task 2).
- **Narrow or too-tall obstacle-top landing:** Dropping an object onto an obstacle narrower than the object's base or too tall for HCR-3A IK/workspace Z must return `status: "blocked"` with `token: None` and a clear Korean reason rather than crashing or clipping (tested in Task 2).
- **Token reuse, staleness, and missing confirmation gates:** Reusing a consumed token, executing after obstacles mutate, or calling `/api/twin/execute` or `/api/twin/resume` without `confirm: true` and `estop_ok: true` must be rejected with zero robot motion (tested in Tasks 2 & 4).
- **Mid-loop `paused_for_confirm` and non-blocking `/api/twin/stop`:** A new obstacle appearing on Loop 2 in confirm-gated mode must pause at `paused_for_confirm` with a `resume_token` without moving; calling `/api/twin/stop` while paused or running must return immediately without blocking on execution locks and cleanly stop the worker (tested in Task 4).
- **Empty/corrupt persistence files and zero-object depth scan:** Missing or malformed `captures/manual_obstacles.json` / `captures/macros.json`, or a real depth scan containing 0 pickable objects (obstacles only or empty table), must degrade gracefully without raising unhandled errors (tested in Tasks 1 & 4).

---

### Task 1: Independent Depth Obstacle Extraction & Persistence (`twin_obstacles.py`)

**Files:**
- Create: `code/D9/twin_obstacles.py`
- Create: `code/D9/t03_twin_obstacles.py`

**Interfaces:**
- Consumes: `D6/robot_io.Limits`, `D3/robot_view` (`load_dh`, `link_frames`), `D8/find_cylinder.CLASSES`, `dice_pick` (`base_points`, `fit_table`).
- Produces:
  - `normalize_obstacle(raw: dict, default_source: str = "manual") -> dict` — validates/normalizes obstacle schema `{id, source, kind, label, x_mm, y_mm, z_base_mm, width_x_mm, width_y_mm, height_mm, yaw_deg, enabled}` (forces `width_y_mm = width_x_mm` for `"cylinder"`, clamps `height_mm` to `[10.0, 350.0]`).
  - `filter_arm_points(points_xyz: np.ndarray, dh: np.ndarray, joints_deg: list[float] | tuple[float, ...], radius_mm: float = 45.0) -> np.ndarray` — returns boolean keep-mask excluding points within `radius_mm` of HCR-3A link segments 1..6.
  - `segment_point_cloud(points_hw3: np.ndarray, valid_hw: np.ndarray, plane_coef: np.ndarray, workspace_mm: tuple, *, dh: np.ndarray | None = None, joints_deg: list[float] | None = None, exclude_arm: bool = False, classes: dict | None = None) -> tuple[list[dict], list[dict], float]` — returns `(pickable_objects, auto_obstacles, table_z_mm)`. Scans `workspace_mm` XY `+80 mm`, height `> 10.0 mm`, min cluster area `150 mm²`; allows 0, 1, or multiple objects of the same class; classifies unmatched or outer-band clusters as `source="auto"` obstacles without raising.
  - `scan_real_scene(root: Path, camera_session, limits, *, joints_deg: list[float] | None, camera_setup: str, fallback_objects_csv: Path | None = None) -> dict` — captures frame via `camera_session.capture()`, computes `(objects, auto_obstacles, table_z_mm, color, depth, intrinsics)` without modifying `D8/find_cylinder.py`.
  - `ManualObstacleStore(path: Path)` — `.load() -> list[dict]`, `.upsert(obs: dict) -> list[dict]`, `.delete(obs_id: str) -> list[dict]`, `.toggle(obs_id: str, enabled: bool) -> list[dict]`, `.clear() -> list[dict]`. Tolerates missing/corrupt JSON by returning `[]`.
  - `MacroStore(path: Path)` — `.load() -> list[dict]`, `.save(macro: dict) -> list[dict]`, `.delete(macro_id: str) -> list[dict]`. Tolerates missing/corrupt JSON by returning `[]`.

- [ ] **Step 1: Write failing unit tests in `code/D9/t03_twin_obstacles.py`**

Create `code/D9/t03_twin_obstacles.py` with `unittest.TestCase` covering:
- `test_segment_multiple_objects_and_auto_obstacles`: synthetic 120×120 base-frame grid with table at `z=0`, two cylinder-sized clusters (H 40 mm, Ø 40 mm inside workspace), one tall wall obstacle (80×60×110 mm inside workspace), and one outer-band obstacle centered 25 mm outside `workspace_mm` X max; assert `len(objects) == 2`, both have `class == "원통"` and unique `id`, and `len(auto_obstacles) == 2` (both `source == "auto"`, including the outer-band obstacle).
- `test_segment_zero_objects_and_small_clutter`: table with only a 15×15×18 mm clutter block (`area >= 150 mm²`, `h > 10 mm`) and an empty table; assert `objects == []` and no exception raised, with clutter detected as `auto` obstacle.
- `test_filter_arm_points_excludes_robot_links`: sample points along HCR-3A link 2–3 segment from `robot_view.link_frames` plus a distant obstacle point; assert points within 45 mm of links are excluded (`False`) while distant point is kept (`True`).
- `test_manual_obstacle_store_crud_and_corrupt_json`: write malformed JSON to temp file, verify `load() == []`, then `upsert` box & cylinder (verifying cylinder `width_y_mm == width_x_mm`), `toggle`, `delete`, reload persistence, and `clear`.
- `test_macro_store_crud_and_corrupt_json`: verify corrupt JSON recovery, `save`, update-by-id, reload persistence, and `delete`.

- [ ] **Step 2: Run test to verify it fails**

Run: `Push-Location "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9"; & "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" -m unittest t03_twin_obstacles.py -v; Pop-Location`
Expected: FAIL with `ModuleNotFoundError: No module named 'twin_obstacles'`.

- [ ] **Step 3: Implement `code/D9/twin_obstacles.py`**

Implement all functions/classes in the Interfaces block:
- Constants: `SCAN_OUTER_MARGIN_MM = 80.0`, `MIN_HEIGHT_MM = 10.0`, `GRID_CELL_MM = 5.0`, `MIN_AREA_MM2 = 150.0`, `ARM_EXCLUDE_RADIUS_MM = 45.0`, `DEFAULT_CLASSES = {"원통": {"height_mm": (35.0, 45.0), "width_mm": (34.0, 45.0)}, "주사위": {"height_mm": (39.0, 49.0), "width_mm": (42.0, 60.0)}}`.
- In `segment_point_cloud`: project above-table points (`h > MIN_HEIGHT_MM` inside `[x_lo - 80, x_hi + 80] × [y_lo - 80, y_hi + 80]`) onto a `5 mm` 2D grid, apply 3×3 morphological open/close via `cv2.morphologyEx`, run `cv2.connectedComponentsWithStats`, compute per-component 98th-percentile height and `cv2.minAreaRect` dimensions in mm. Match against `classes` only when center is inside `workspace_mm` XY; emit all other components (`area_mm2 >= 150`) as `source="auto"` obstacles.
- In `filter_arm_points`: compute joint origins from `link_frames(dh, joints_deg)[:7, :3, 3]` and vectorized point-to-segment distances for segments `0→1` through `5→6`.
- Atomic JSON writes (`.tmp` + `replace`) in `ManualObstacleStore` and `MacroStore`.

- [ ] **Step 4: Run tests to verify they pass**

Run: `Push-Location "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9"; & "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" -m unittest t03_twin_obstacles.py -v; Pop-Location`
Expected: PASS (5/5 tests OK).

- [ ] **Step 5: Commit**

```bash
git add code/D9/twin_obstacles.py code/D9/t03_twin_obstacles.py
git commit -m "feat(D9): add independent depth obstacle extraction and stores"
```

---

### Task 2: Full-Body Collision Checker, Surface-Aware Placement & Workspace-Bounded Detour Planner (`twin_planner.py`)

**Files:**
- Create: `code/D9/twin_planner.py`
- Create: `code/D9/t04_twin_planner.py`

**Interfaces:**
- Consumes: `D3/robot_view` (`load_dh`, `link_frames`, `pose_matrix`, `solve`, `JUMP_DEG`), `D6/robot_io` (`Limits`, `Pose`, `check_pose`), `D8/grasp_check` (`checked_depth`), `D8/gripper_io` (jaw dimensions & `grip_depth`), `D9/pick_engine` (`_flange_from_tip`, `gripper_shape`, `read_settings`), `D9/twin_obstacles` obstacle/object dicts.
- Produces:
  - Constants: `SAFETY_MARGIN_MM = 15.0`, `CLEARANCE_MM = 55.0`, `SAMPLE_STEP_MM = 15.0`, `GRID_STEP_MM = 15.0`, `ARM_LINK_RADII_MM = (55.0, 55.0, 55.0, 45.0, 45.0, 45.0)`.
  - `point_obstacle_distance(pts_n3: np.ndarray, obs: dict) -> np.ndarray` and `segment_hits_obstacle(p0: np.ndarray, p1: np.ndarray, radius_mm: float, obs: dict, margin_mm: float = SAFETY_MARGIN_MM) -> bool` — exact local-frame (`-yaw_deg`) capsule-to-AABB (`box`) and capsule-to-cylinder (`cylinder`) tests.
  - `check_linear_segment(dh: np.ndarray, to_flange: np.ndarray, limits, start_pose, end_pose, start_joints: list[float], obstacles: list[dict], *, gripper: dict, held_obj: dict | None = None, ignore_obs_ids: set[str] = set(), landing_obs_id: str | None = None, landing_z_mm: float | None = None) -> dict` — returns `{ok, reason, colliding_ids, collision_point, joints_seq, end_joints}`; validates `workspace_mm` XY+Z (`xy_free=False`), continuous IK (`JUMP_DEG <= 10°`), gripper+held-object volume, and HCR-3A link 1–6 capsules.
  - `check_jaw_clearance(center_xy: tuple[float, float], grip_z_mm: float, jaw0_deg: float, gripper: dict, obstacles: list[dict], *, ignore_ids: set[str] = set()) -> str` — geometric 3-jaw open/close sweep clearance against all active obstacles & non-target objects; returns `""` if clear else Korean blocking reason.
  - `plan_transit(dh, to_flange, limits, start_pose, end_pose, start_joints, obstacles, *, gripper, held_obj=None, ignore_ids=set()) -> dict` — checks direct linear transit; if blocked by obstacles, evaluates Candidate A (Over-the-top), Candidate B (workspace-bounded 2D XY A* + string-pulling, up to 2 local +30 mm inflation retries for upper-arm link clips), Candidate C (4-layer 3D A* inside `workspace_mm`), returning shortest valid path with `{status: "clear" | "detour_proposed" | "blocked", collision, colliding_obstacles, warning, detour_summary, detour_type, direct_waypoints, safe_waypoints, joints_seq, end_joints, reason}`.
  - `plan_request(req: dict, *, root: Path, limits, gripper: dict, current_pose, current_joints: list[float], objects: list[dict], obstacles: list[dict], table_z_mm: float, vault: "PlanVault") -> dict` — supports `action: "pick_place" | "direct_move" | "home" | "macro"` (including chained multi-object `fixed_sequence` and initial preview for `auto_remaining`); computes surface-aware placement Z (`z_surface + H_obj - grip_depth`), landing footprint check, vertical pick/place legs, transit detours, `path_joints`, `estimated_s`, and registers a single-use token in `vault` when `status != "blocked"`.
  - `PlanVault` — `.issue(plan_record: dict) -> str`, `.consume(token: str) -> dict | None`, `.invalidate_all() -> None` (called whenever obstacles mutate or scene re-scans).

- [ ] **Step 1: Write failing unit tests in `code/D9/t04_twin_planner.py`**

Create `code/D9/t04_twin_planner.py` using real `D3/robot_model/hcr3a.npz` + `D6/robot.json` limits covering:
- `test_direct_clear_pick_place_on_floor`: pick cylinder at `(160, -200, z_top=40)` → place on floor `(300, -340, z_surface=0)` with no obstacles; assert `status == "clear"`, `collision is False`, `token` is non-empty, `place_z == 0 + 40 - 17 == 23.0`, and vertical approach/descend/retreat waypoints exist.
- `test_short_obstacle_prefers_over_or_safe_detour`: place 70 mm tall obstacle directly between pick and place; assert `collision is True`, `status == "detour_proposed"`, colliding obstacle ID reported, `direct_path` differs from `safe_path`, and every waypoint in `safe_path` is strictly inside `workspace_mm` XY+Z and passes `check_linear_segment`.
- `test_tall_obstacle_uses_xy_detour_inside_workspace`: place 240 mm tall obstacle (too tall for HCR-3A Z reach over top) between `(150, -220)` and `(330, -220)`; assert `status == "detour_proposed"`, `detour_type` uses XY/3D detour, every waypoint satisfies `0 <= x <= 450` and `-480 <= y <= -100`, and no link/tool collision occurs.
- `test_outer_boundary_obstacle_projects_into_workspace_without_leaving_cage` *(Review Focus #1)*: place a tall obstacle centered at `x = 465` (15 mm outside `workspace_mm` X max, `width_x = 40`) near a path along `x = 435`; assert collision is detected and the safe detour routes inward (`x < 435`) while keeping every waypoint strictly inside `[0, 450] × [-480, -100]`.
- `test_obstacle_top_landing_valid_and_narrow_or_too_tall_blocked` *(Review Focus #2)*:
  - Valid wide platform (`120 × 120 × H 50 mm`): assert `status in ("clear", "detour_proposed")`, release `z == 50 + 40 - 17 == 73.0`, and vertical descent onto `landing_obstacle_id` succeeds.
  - Narrow pole (`25 × 25 × H 50 mm`, narrower than 40 mm cylinder): assert `status == "blocked"`, `token is None`, reason mentions 안착 면적.
  - Very tall tower (`120 × 120 × H 295 mm`, exceeding `workspace_mm.z[1]` / IK reach): assert `status == "blocked"`, `token is None`.
- `test_chained_multi_object_macro_preserves_order`: plan `fixed_sequence` macro with Object 1 → Dest 1 followed by Object 2 → Dest 2; assert Step 2 starts from Step 1's end pose/joints, treats Object 1 at its new Dest 1 location as an obstacle during Step 2, and preserves exact selection order.
- `test_plan_vault_single_use_and_invalidation` *(Review Focus #3)*: verify `consume(token)` returns plan once, second `consume(token)` returns `None`, and `invalidate_all()` invalidates outstanding unused tokens.

- [ ] **Step 2: Run test to verify it fails**

Run: `Push-Location "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9"; & "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" -m unittest t04_twin_planner.py -v; Pop-Location`
Expected: FAIL with `ModuleNotFoundError: No module named 'twin_planner'`.

- [ ] **Step 3: Implement `code/D9/twin_planner.py`**

Implement the exact collision, placement, A* detour, macro chaining, and `PlanVault` logic:
- Strict `workspace_mm` bounds check on every target, via-point, and A* cell (`x_lo <= x <= x_hi`, `y_lo <= y <= y_hi`, `z_min <= z <= z_hi`).
- A* grid uses `heapq` over `GRID_STEP_MM = 15.0` cells strictly inside `workspace_mm` XY; obstacles are tested at every cell with inflation `footprint_radius + SAFETY_MARGIN_MM` (so outer `+80 mm` obstacles automatically mark boundary cells occupied).
- Line-of-sight string-pulling keeps minimal `move_linear` waypoints, validated end-to-end with `check_linear_segment` (retrying with `+30 mm` inflation on offending obstacles up to 2 times if upper-arm links clip).
- 3D layered fallback runs A* across 4 Z strata inside `[max(z_min + 20, table_z + 40), z_hi]` when pure over-the-top and fixed-Z XY detour fail.
- Each planned waypoint carries `{name, x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg, speed_mm_s, gripper_action, step_index, object_id, is_detour}` and `detour_midpoint` (3D anchor point for the floating `✓`/`▲`/`✕` buttons).

- [ ] **Step 4: Run tests to verify they pass**

Run: `Push-Location "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9"; & "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" -m unittest t04_twin_planner.py -v; Pop-Location`
Expected: PASS (all tests OK).

- [ ] **Step 5: Commit**

```bash
git add code/D9/twin_planner.py code/D9/t04_twin_planner.py
git commit -m "feat(D9): add full-body collision checker and workspace-bounded detour planner"
```

---

### Task 3: Offline Simulation World (`twin_sim.py`)

**Files:**
- Create: `code/D9/twin_sim.py`
- Modify: `code/D9/t03_twin_obstacles.py` (or create unit tests inside `t05_twin_sim_and_api.py` — let's keep a dedicated fast test block in `t05_twin_sim_and_api.py` or test `SimWorld` directly in `t03_twin_obstacles.py`? Better: create `t05_twin_sim_and_api.py` starting with `SimWorld` tests in Task 3 and extending with API/Runner tests in Task 4!)
- Create: `code/D9/t05_twin_sim_and_api.py`

**Interfaces:**
- Consumes: `D6/robot_io.Limits`, `D3/robot_view` (`load_dh`, `link_frames`, `matrix_pose`, `pose_matrix`), `D9/pick_engine` (`_flange_from_tip`).
- Produces:
  - `SimWorld(root: Path, limits)` with:
    - `.reset() -> dict` — restores virtual robot to `home_joints_deg`, `gripper_open = True`, `held_object_id = None`, `table_z_mm = 0.0`, 3 pickable objects (`sim_cyl_1` 원통 at `(110, -210)`, `sim_dice_1` 주사위 at `(120, -350)`, `sim_cyl_2` 원통 at `(190, -400)`), and 1 auto obstacle (`obs_auto_1` box `80 × 70 × 110 mm` at `(225, -280)` right between objects and the right side of the workspace).
    - `.snapshot() -> dict` — returns `{current_joints, current_pose, gripper_open, held_object_id, objects, auto_obstacles, table_z_mm, camera}`.
    - `.apply_waypoint(wp: dict, joints_deg: list[float], *, all_obstacles: list[dict]) -> None` — updates virtual robot pose/joints; on `gripper_action == "close"` attaches nearest object within 25 mm (`held_object_id`); on `gripper_action == "open"` drops held object onto table or obstacle top beneath it (updating object `x_mm, y_mm, z_top_mm`).
    - `.respawn_for_fixed_loop(steps: list[dict]) -> None` — restores virtual objects at any `pick_place` source coordinates that were vacated during a `fixed_sequence` loop when `sim_respawn` is enabled.

- [ ] **Step 1: Write failing `SimWorld` tests in `code/D9/t05_twin_sim_and_api.py`**

Add `TestSimWorld(unittest.TestCase)` covering:
- `test_initial_scene_and_reset`: assert 3 objects + 1 auto obstacle inside `workspace_mm`, `gripper_open is True`, `held_object_id is None`, and `.reset()` restores state after mutation.
- `test_pick_and_stack_on_obstacle_top`: move to `sim_cyl_1`, close gripper (verify `held_object_id == "sim_cyl_1"`), move over `obs_auto_1` (height 110 mm), open gripper; verify `sim_cyl_1` now rests at `z_top_mm == 110.0 + 40.0 == 150.0`.
- `test_respawn_for_fixed_loop`: after moving `sim_cyl_1` to a new position, call `respawn_for_fixed_loop` with the step's pick info; assert a pickable object is available again at the source coordinates.

- [ ] **Step 2: Run test to verify it fails**

Run: `Push-Location "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9"; & "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" -m unittest t05_twin_sim_and_api.py -v; Pop-Location`
Expected: FAIL with `ModuleNotFoundError: No module named 'twin_sim'`.

- [ ] **Step 3: Implement `code/D9/twin_sim.py`**

Implement `SimWorld` cleanly using `robot_view.load_dh()`, `D6/robot.json` (with safe fallback `Limits` if missing), and `D6/T_base_cam.json` (falling back to a fixed overhead `eye_to_hand` camera looking down at the center of `workspace_mm`).

- [ ] **Step 4: Run tests to verify they pass**

Run: `Push-Location "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9"; & "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" -m unittest t05_twin_sim_and_api.py -v; Pop-Location`
Expected: PASS (3/3 tests OK).

- [ ] **Step 5: Commit**

```bash
git add code/D9/twin_sim.py code/D9/t05_twin_sim_and_api.py
git commit -m "feat(D9): add offline SimWorld state and obstacle-stacking simulation"
```

---

### Task 4: Backend Integration, `TwinRunner` Async Loop Worker & API Routes (`9_app.py`)

**Files:**
- Modify: `code/D9/9_app.py`
- Modify: `code/D9/t05_twin_sim_and_api.py`

**Interfaces:**
- Consumes: `twin_obstacles`, `twin_planner`, `twin_sim`, existing `pick_engine`, `readiness`, `grasp_view`.
- Produces (HTTP API + `App` methods):
  - `App(root: Path, real: bool = True)` — preserves `App(root)` default `real=True`; parses CLI `python 9_app.py real | sim [--port PORT] [--no-browser]`.
  - `GET /api/twin` — adds `mode` (`"real"|"sim"`), `camera_setup` (`"eye_to_hand"|"eye_in_hand"`), `current_joints`, `current_pose`, `gripper_open`, `held_object_id`, `obstacles` (auto + manual), `macros`, `table_z_mm`, `run_status`.
  - `GET /api/twin/run_status` — unlocked fast poll returning `TwinRunner` state: `{ok, state: "idle"|"running"|"paused_for_confirm"|"done"|"stopped"|"error", stop_requested, loop_mode, loop_current, loop_total, step_index, step_total, waypoint_index, current_joints, held_object_id, pending_confirm, message, error}`.
  - `GET /api/manager/summary` — read-only counts from `demo_log.csv` and `app_log.csv`.
  - `POST /api/twin/scan` — scans scene (`twin_obstacles.scan_real_scene` in `real` with `eye_to_hand` relaxation / `eye_in_hand` home check; `SimWorld.snapshot()` in `sim`), invalidates `PlanVault`, returns updated `objects`, `obstacles`, `table_z_mm`, `camera_setup`, `arm_in_view_warning`.
  - `POST /api/twin/obstacles` — `{action: "upsert"|"delete"|"toggle"|"clear", ...}`, invalidates `PlanVault`, returns updated combined `obstacles`.
  - `POST /api/twin/plan` — unlocked by `motion_lock` so operators can also re-plan edited via-points during `paused_for_confirm` (yellow `▲` edit flow); calls `twin_planner.plan_request(...)`, returns plan result + single-use `token`.
  - `POST /api/twin/execute` — requires `{token, confirm: true, estop_ok: true}` (optional `loop_mode: "fixed_sequence"|"auto_remaining"`, `repeat_count`, `rescan_each_loop`, `sim_respawn`, `sim_auto_continue`), starts background `TwinRunner` worker holding a dedicated `motion_lock`, returns immediately `{ok: true, started: true}`.
  - `POST /api/twin/resume` — unlocked by `self.lock` (uses runner condition variable!), requires `{token, confirm: true, estop_ok: true}` matching `pending_confirm.token`, resumes a `paused_for_confirm` loop (accepts optional `override_plan_token` produced by `/api/twin/plan` if the user clicked yellow `▲` to edit via-points before confirming!).
  - `POST /api/twin/stop` — unlocked by `self.lock`, immediately sets `stop_requested = True` and wakes `paused_for_confirm` condition so the worker terminates cleanly.
  - `POST /api/twin/macros` — `{action: "save"|"delete", ...}` via `MacroStore`.
  - `POST /api/twin/sim/reset` — resets `SimWorld` (400 in `real` mode) and invalidates `PlanVault`.

- [ ] **Step 1: Add failing API & `TwinRunner` tests to `code/D9/t05_twin_sim_and_api.py`**

Add `TestTwinApiAndRunner(unittest.TestCase)` using `App(ROOT, real=False)` (plus mocked `real=True` robot/camera tests) covering:
- `test_twin_get_obstacles_plan_and_sim_execute`: call `GET /api/twin`, `POST /api/twin/obstacles` (upsert manual wall), `POST /api/twin/plan` (pick→place across wall → expect `detour_proposed` + `token`), verify `POST /api/twin/execute` without `estop_ok` is rejected, then execute with `confirm=True, estop_ok=True`, poll `GET /api/twin/run_status` until `state == "done"`, verify virtual object moved and token cannot be reused *(Review Focus #3)*.
- `test_fixed_sequence_ordered_multi_object_loop_and_respawn`: plan a 2-object ordered `fixed_sequence` macro with `repeat_count=2, sim_respawn=True, sim_auto_continue=True`; execute and verify `loop_current == 2`, `state == "done"`, and execution order matches selection order.
- `test_auto_remaining_loop_pauses_for_confirm_and_resumes_or_stops` *(Review Focus #4)*: run `auto_remaining` loop with `sim_auto_continue=False`; assert worker pauses at `state == "paused_for_confirm"` with `pending_confirm["token"]` before moving the next object; verify calling `/api/twin/resume` without `confirm=True` is rejected; verify valid `/api/twin/resume` executes that object and pauses for the next; then call `/api/twin/stop` while paused and verify it returns immediately (`< 0.5 s`) and transitions worker to `state == "stopped"`.
- `test_real_mid_loop_obstacle_change_pauses_for_confirm` *(Review Focus #4)*: with mocked `RealRobot` (`move_to(..., xy_free=False)` asserted!) and mocked `scan_real_scene` that injects a new blocking obstacle on Loop 2, assert `real` loop pauses at `paused_for_confirm` with a new detour `resume_token` and NEVER moves automatically without `/api/twin/resume`.
- `test_obstacle_mutation_invalidates_pending_token` *(Review Focus #3)*: plan path → upsert manual obstacle → attempt execute with old token → rejected.
- `test_manager_summary_and_zero_object_scan` *(Review Focus #5)*: verify `GET /api/manager/summary` returns counts cleanly and mocked `real` scan with 0 pickable objects returns `ok: True, objects: []`.

- [ ] **Step 2: Run tests to verify they fail**

Run: `Push-Location "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9"; & "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" -m unittest t05_twin_sim_and_api.py -v; Pop-Location`
Expected: FAIL with missing `real` parameter / missing `/api/twin/*` routes.

- [ ] **Step 3: Implement changes in `code/D9/9_app.py`**

Update `code/D9/9_app.py` cleanly:
- Add `App.__init__(self, root: Path, real: bool = True)`: initialize `self.real`, `self.sim = SimWorld(...)` when `not real`, `self.manual_obstacles = ManualObstacleStore(...)`, `self.macros = MacroStore(...)`, `self.vault = PlanVault()`, `self.auto_obstacles = []`, `self.twin_objects_cache = []`, `self.twin_runner = TwinRunner(self)`. Only open `CameraSession` lazily / in `real` mode so `sim` never requires Mech-Eye SDK.
- Implement `TwinRunner` with a `threading.Condition` for `paused_for_confirm` + `resume(token, override_plan)` + `request_stop()` so `POST /api/twin/stop`, `POST /api/twin/resume`, and `GET /api/twin/run_status` NEVER block on `self.lock`.
- In `real` execution inside `TwinRunner`: connect `robot_io.connect(True, limits)` & `pick_engine.connect_gripper(...)`, enforce `xy_free=False` and `speed <= limits.speed_max_mm_s` on every `robot_io.move_to`, check `stop_requested` between every linear segment, and disconnect cleanly in `finally`.
- Register unlocked routes (`GET /api/twin/run_status`, `GET /api/manager/summary`, `POST /api/twin/stop`, `POST /api/twin/resume`, `POST /api/twin/plan` only reading state) carefully while keeping motion-mutating routes guarded by `self.lock` / `motion_lock`.
- Update `main()` CLI parser to accept `real` or `sim` plus optional `--port <int>` and `--no-browser`.

- [ ] **Step 4: Run all Python tests including `t01` and `t02` regressions**

Run: `Push-Location "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9"; & "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" t01_camera_check.py; & "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" t02_motion_timing.py; & "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" -m unittest t03_twin_obstacles.py t04_twin_planner.py t05_twin_sim_and_api.py -v; Pop-Location`
Expected: PASS across `t01`, `t02`, `t03`, `t04`, `t05`.

- [ ] **Step 5: Commit**

```bash
git add code/D9/9_app.py code/D9/t05_twin_sim_and_api.py
git commit -m "feat(D9): add sim/real twin APIs, eye-to-hand scan, and pause-confirm loop runner"
```

---

### Task 5: 3-Role Dashboard Shell, Common Header & Modal Confirmations (`index.html`, `app.css`, `app.js`)

**Files:**
- Modify: `code/D9/app/index.html`
- Modify: `code/D9/app/app.css`
- Modify: `code/D9/app/app.js`

**Interfaces:**
- Produces (DOM IDs & globals consumed by `twin.js` and `twin/operator_ui.js`):
  - Role tabs: `[data-role-tab="operator"|"engineer"|"manager"]`, view sections `#view-operator` (default visible), `#view-engineer` (contains all existing `#check-list`, `#panel-run`, `#panel-grid`, `#panel-test` with original IDs untouched), `#view-manager` (`#manager-summary-cards`).
  - Common top bar: `#mode`, `#camera-setup-badge`, `#link-robot`, `#link-camera`, `#link-gripper`, `#busy`, `#summary`.
  - Operator workbench layout inside `#view-operator`:
    - Left 3D stage: `#twin-stage` containing `#twin-view`, floating top-left mode toolbar (`[data-twin-tool="pick_place"|"direct_move"|"via_point"|"add_box"|"add_cylinder"|"edit"]`), floating top-right view actions (`#twin-scan`, `#twin-all`, `#twin-top`, `#twin-home-btn`, `#twin-sim-reset`), 3D-projected floating detour action anchor `#twin-path-actions` containing 3 circular icon buttons (`#twin-act-approve` green `✓`, `#twin-act-edit` yellow `▲`, `#twin-act-reject` red `✕`), floating bottom playback bar (`#twin-play`, `#twin-scrub`, `#twin-speed`, `#twin-status-pill`).
    - Right operator panel `#op-sidebar`: `#op-guide-card` (contextual step instructions + direct-move gripper toggle + `#op-add-macro`), `#op-collision-card`, `#op-macro-card` (loop mode tabs `fixed_sequence` / `auto_remaining`, `#op-step-list`, repeat stepper `-`/`+`/`연속`, `sim_respawn` / `rescan_each_loop` / `sim_auto_continue` toggles, `#op-preview-all`, preset save/load), `#op-obstacles-drawer`, and pinned bottom `#op-confirm-box` (`#op-estop`, `#op-go`, `#op-stop-loop`).
  - `window.appConfirm(title, text, items, okLabel, cancelLabel = "아니오")` exposed by `app.js` for `"예" / "아니오"` confirmation modals (including exact copy `"이 새로운 경로를 확정하고 작업을 이어서 하시겠습니까?"`).

- [ ] **Step 1: Update `code/D9/app/index.html` with 3-role shell and Operator HMI markup**

Preserve every existing element ID inside `#view-engineer` so `app.js`'s Engineer workflows continue working with zero breakage. Move `#twin-view` and the new Operator workbench controls into `#view-operator` (active by default) and add `#view-manager`.

- [ ] **Step 2: Update `code/D9/app/app.css` with full-viewport Operator HMI styling**

Style the shared top bar, role switcher tabs, full-viewport (`height: calc(100vh - var(--bar-h))`) 2-column Operator layout (no page scroll fighting Three.js zoom!), floating translucent toolbars, pulsing crimson collision card, circular 3D overlay buttons (`✓` `#16a34a`, `▲` `#eab308`, `✕` `#dc2626` with crisp white/dark SVG icons and hover tooltips), macro step cards, and responsive tablet/laptop fallback.

- [ ] **Step 3: Update `code/D9/app/app.js` for role switching, shared LEDs, `sim` mode badge, Manager summary & `window.appConfirm`**

- Wire `[data-role-tab]` switching (`operator` default; persist last role in `sessionStorage`, dispatch `window.dispatchEvent(new CustomEvent("role-changed", { detail: { role } }))` so Three.js resizes when switching back to `operator`).
- In `sim` mode (`state.real === false`), show `"시뮬레이션 모드 · 가상 로봇"` pill, skip real hardware readiness blocking on the Operator tab, and populate `#manager-summary-cards` from `GET /api/manager/summary`.
- Export `window.appConfirm` and `window.appApi` so ES modules in `app/twin/` reuse the exact same API and `<dialog id="confirm">` modal.

- [ ] **Step 4: Verify JS syntax and static serving**

Run: `node --check "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9\app\app.js"`
Expected: Exit code 0 (no syntax errors).

- [ ] **Step 5: Commit**

```bash
git add code/D9/app/index.html code/D9/app/app.css code/D9/app/app.js
git commit -m "feat(D9): add 3-role dashboard shell and Operator HMI layout"
```

---

### Task 6: Interactive 3D Gizmos, Obstacle Authoring, Detour Visualization & Floating 3D Confirmation Anchor (`twin/gizmo.js`, `twin.js`)

**Files:**
- Create: `code/D9/app/twin/gizmo.js`
- Modify: `code/D9/app/twin.js`

**Interfaces:**
- Produces (`code/D9/app/twin/gizmo.js`):
  - `createGizmoController({ scene, camera, domElement, controls, getContext, callbacks })` where `getContext()` supplies `{ workspaceBox, tableZ, objects, obstacles, toolMode, selectedId }` and `callbacks` handles `{ onPickObject(obj), onPickDestination(dest), onDirectTarget(pos), onAddViaPoint(pos), onObstacleDraft(obs), onObstacleCommit(obs), onSelectObstacle(id), onViaPointMoved(idx, pos), onRender() }`.
  - Features implemented cleanly in `gizmo.js`:
    1. **Raycasting & surface detection**: tests pickable object meshes, obstacle top faces (`normal.z > 0.7`), and the table plane (`z = tableZ`). Clamps every target/via-point/obstacle XY strictly inside `workspaceBox` XY, showing a red edge clamp indicator if cursor leaves the cage.
    2. **Hover visuals**: highlights hovered pickable object; shows teal floor reticle (`바닥에 놓기`) or amber obstacle-top highlight (`장애물 위에 놓기`) when choosing destination.
    3. **Floor footprint drag → Vertical Z-arrow gizmo**:
       - In `add_box` / `add_cylinder`: pointerdown+drag on table floor sets center & `width_x_mm`/`width_y_mm` (click without drag creates default `80 × 80 × 60 mm`), then selects the obstacle and attaches the vertical Z-arrow gizmo.
       - **Vertical Z-arrow gizmo** (reused for obstacles, direct targets, and via-points): bright amber 3D shaft + cone pointing `+Z`, dashed vertical drop-line down to `tableZ`, and live floating height sprite (`높이 110 mm`). Dragging the arrow locks `controls.enabled = false`, projects pointer ray onto the camera-facing vertical plane through `(x, y)`, updates Z smoothly (clamped to obstacle `[10, 350]` or workspace `[z_min, z_max]`), and fires `onObstacleCommit` / `onDirectTarget` / `onViaPointMoved` on pointerup!
       - Floor XY move & corner resize handles on selected manual obstacles.
    4. **3D-to-2D Floating Action Anchor (`projectToOverlay(worldPos3, overlayEl)`)**: projects the detour midpoint `(x, y, z + 55)` into screen pixel coordinates relative to `#twin-stage` on every camera render so the circular `✓` / `▲` / `✕` buttons track the 3D green detour path smoothly and hide if behind the camera.
- Produces (`code/D9/app/twin.js`):
  - Exposes `TwinScene` controller instance passed into `initOperatorUI(twinScene)` (`twin/operator_ui.js`), with methods:
    - `reload()`, `setToolMode(mode)`, `setDraftPlan(planResult)`, `clearDraftPlan()`, `setViaPoints(points)`, `setLiveRobotState(joints, heldObjectId)`, `setViewTop()`, `setViewAll()`, `playPlan(speed)`, `scrubPlan(fraction)`, `highlightCollidingObstacles(ids)`.
  - Renders:
    - HCR-3A links, gripper, wrist or fixed camera (`on_wrist` flag), projected table photo (when available), pickable objects (with sequence order badge `1`, `2`, ... when queued in `fixed_sequence` macro!), auto obstacles (slate-blue translucent + wireframe), manual obstacles (indigo/amber solid + selectable), colliding obstacles (pulsing crimson `#dc2626` + warning outline).
    - **Blocked direct path**: dashed red line (`#dc2626`) + red collision sphere at `collision_point`.
    - **Safe detour path**: thick solid green tube/line (`#16a34a`) + numbered waypoint spheres + live projected `#twin-path-actions` (`✓` / `▲` / `✕`).

- [ ] **Step 1: Implement `code/D9/app/twin/gizmo.js`**

Build clean raycasting, workspace XY clamping, floor footprint drag, vertical Z-arrow drag with drop-line + height tag, via-point editing handles, and `projectToOverlay`.

- [ ] **Step 2: Upgrade `code/D9/app/twin.js` to integrate `gizmo.js`, obstacle/detour rendering, scrubbing, and `operator_ui.js` hook**

Keep `twin.js` focused on 3D scene rendering & playback, delegating interaction state/API orchestration to `operator_ui.js`. Ensure `role-changed` triggers `resize()` + `render()`.

- [ ] **Step 3: Verify JS module syntax**

Run: `node --check "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9\app\twin\gizmo.js"; node --check "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9\app\twin.js"`
Expected: Exit code 0 for both files.

- [ ] **Step 4: Commit**

```bash
git add code/D9/app/twin/gizmo.js code/D9/app/twin.js
git commit -m "feat(D9): add 3D floor-plus-Z-arrow gizmos and collision/detour rendering"
```

---

### Task 7: Operator UI, 3D Floating Confirmation Flow, Macro/Loop Builder & End-to-End Verification (`twin/operator_ui.js`)

**Files:**
- Create: `code/D9/app/twin/operator_ui.js`
- Modify: `code/D9/app/twin.js` (wire `initOperatorUI` call on load if not yet wired)

**Interfaces:**
- Consumes: `TwinScene` API from `twin.js`, `window.appConfirm`, `window.appApi`, `/api/twin/*` endpoints.
- Produces: Complete operator workflow:
  1. **Mode Toolbar & Plain-Korean Prompts**:
     - `물체 옮기기`: click object → click destination (floor or obstacle top) → automatically calls `POST /api/twin/plan` → shows clear/detour preview + floating `✓`/`▲`/`✕` buttons on detour path! Also offers `+ 매크로 단계 추가` (keeping selection order 1, 2, 3...).
     - `직접 이동`: click floor XY → drag Z-arrow up/down → optional gripper (`유지`/`열기`/`닫기`) → calls `POST /api/twin/plan`.
     - `경유점`: click floor XY + drag Z-arrow to insert/adjust intermediate via-points into the active task → immediately re-plans through those via-points.
     - `장애물 추가 (상자 / 원기둥)` & `선택 / 편집`: persists manual obstacles via `POST /api/twin/obstacles` and automatically re-plans any active draft path so collision warning updates right away!
  2. **3D Floating Confirmation Icons (`✓` / `▲` / `✕`) + Modal Dialogs**:
     - **Green `✓`**: checks e-stop checkbox (reminds if unchecked in `real`), opens `window.appConfirm("새 경로 확정", "이 새로운 경로를 확정하고 작업을 이어서 하시겠습니까?", summaryItems, "예", "아니오")`. On `예`: calls `/api/twin/resume` (if `paused_for_confirm`) or `/api/twin/execute` (if single/macro draft).
     - **Yellow `▲`**: populates editable via-points from the proposed detour's intermediate waypoints, switches tool mode to `via_point`, shows hint `"경유점의 바닥 위치나 Z 화살표를 움직여 경로를 수정하세요"`, and re-plans on drag release (if paused in a loop, feeds the edited plan's `token` as `override_plan_token` when the operator then clicks `✓`).
     - **Red `✕`**: opens `window.appConfirm("작업 취소", "현재 경로를 취소하고 작업을 정지하시겠습니까?", [...], "예", "아니오")`. On `예`: calls `/api/twin/stop` (if running/paused) or clears draft plan.
  3. **Macro & 2-Mode Loop Panel**:
     - Switcher: **`고정 위치 순서 반복`** (multiple object→destination steps remembered in clicked order, reorder/delete, repeat `1회` / `- N회 +` / `연속`, `sim` auto-respawn toggle, `real` rescan toggle) vs. **`남은 물체 자동 감지`** (destination click + automatic loop until 0 objects remain).
     - Preset save/load/delete via `POST /api/twin/macros`.
     - `전체 경로 미리보기` chains and animates the entire macro in 3D before execution.
     - Live `GET /api/twin/run_status` polling every 250 ms while `running` or `paused_for_confirm`, syncing live robot joints to 3D, displaying `"반복 2 / 3회 · 1단계 실행 중"`, and automatically surfacing the 3D `✓`/`▲`/`✕` buttons whenever `state === "paused_for_confirm"`.

- [ ] **Step 1: Implement `code/D9/app/twin/operator_ui.js` and connect it in `twin.js`**

Write `code/D9/app/twin/operator_ui.js` cleanly with clear state management, zero required numeric inputs, full keyboard accessibility, and exact confirmation dialogs.

- [ ] **Step 2: Verify JS syntax across all frontend files**

Run: `node --check "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9\app\app.js"; node --check "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9\app\twin.js"; node --check "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9\app\twin\gizmo.js"; node --check "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9\app\twin\operator_ui.js"`
Expected: Exit code 0 for all 4 JS files.

- [ ] **Step 3: Run full Python test suite (all new + existing D9 regression tests)**

Run: `Push-Location "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9"; & "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" t01_camera_check.py; & "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" t02_motion_timing.py; & "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" -m unittest t03_twin_obstacles.py t04_twin_planner.py t05_twin_sim_and_api.py -v; Pop-Location`
Expected: PASS (100% pass, zero failures/errors).

- [ ] **Step 4: Live browser smoke test in `sim` mode**

Start `python 9_app.py sim --port 8766 --no-browser`, verify in headless/webview browser (`browser` subagent) that:
1. All 3 role tabs (`작업자`, `엔지니어`, `관리자`) render cleanly with zero console/page errors.
2. On `작업자` tab: 3D HCR-3A robot, 3 objects, and auto obstacle render; clicking an object + clicking across the obstacle triggers the crimson obstacle highlight, dashed red blocked path, solid green detour path, and floating 3D `✓`/`▲`/`✕` icon circles.
3. Clicking `✓` opens the `"이 새로운 경로를 확정하고 작업을 이어서 하시겠습니까?"` (`예`/`아니오`) modal; confirming moves the simulated robot & object cleanly.
4. Adding a manual obstacle and dragging its Z-arrow updates obstacle height and triggers re-planning.
5. `엔지니어` tab shows preserved M1~M12 readiness checks and automated run UI.
Then stop the temporary test server cleanly.

- [ ] **Step 5: Commit**

```bash
git add code/D9/app/twin/operator_ui.js code/D9/app/twin.js
git commit -m "feat(D9): add Operator macro/loop UI and 3D floating confirmation workflow"
```
