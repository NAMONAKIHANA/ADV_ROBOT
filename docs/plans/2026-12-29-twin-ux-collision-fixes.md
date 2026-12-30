# D9 디지털 트윈 UX 개선 및 충돌·애니메이션 버그 수정 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Fix obstacle-top object clipping & false tilted-gripper collisions, add 3D directional path arrows & sequential badges, replace via/direct Z-arrows with camera-aligned 4-way 3D drag, separate reach-limit warnings from obstacle collisions, add smooth 60fps simulated motion pacing, add a toggleable 10 mm / 50 mm precision grid with snap, and add real-time cursor + side-panel coordinate readouts in `code/D9/`.

**Architecture:** Python (`code/D9/twin_planner.py`, `twin_sim.py`, `9_app.py`) remains the single source of truth for full-body collision checking, IK, workspace-cage enforcement, and simulation state pacing (`sim_animate`). Pure frontend math/formatting helpers live in `code/D9/app/twin/scene_helpers.js` so Node unit tests can pin them directly, while `gizmo.js`, `twin.js`, `operator_ui.js`, `index.html`, and `app.css` handle camera-plane 4-way dragging, 10 mm grid snap, 60fps joint interpolation, path visualization, and read-only coordinate HUDs.

**Tech Stack:** Python 3.11 (`C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe`), `numpy`, stdlib `unittest`/`threading`; Three.js ES modules (`code/D9/app/vendor/three.module.min.js`), vanilla JS/HTML/CSS, Node v24 (`node --check`, `node --test`).

**Spec:** `docs/superpowers/specs/2026-12-29-twin-ux-collision-fixes-design.md`

## Global Constraints

- **Modification boundary:** Only create/edit files inside `code/D9/` (and `docs/superpowers/`). Never modify `code/D5`–`code/D8`, `code/D9/pick_engine.py`, or `hcr_bridge.script`.
- **Single source of truth for collision/IK:** Never duplicate collision checks in browser JS; Python `twin_planner.py` remains the sole collision & IK authority.
- **Hard workspace cage:** All via-points, direct-move targets, and grid-snapped coordinates must remain strictly clamped inside `workspace_mm` XY and Z (`[x0, x1] × [y0, y1] × [z0, z1]`).
- **Read-only coordinates:** Never add numeric keyboard typing forms for operator coordinates; provide read-only real-time tracking displays only (cursor floating HUD + `#op-guide-card` bar).
- **Preserve Engineer/Manager & `real` safety:** Do not alter Engineer/Manager tab layouts or `real` mode safety/confirmation policies.
- **Test compatibility & speed:** Existing tests (`t01`–`t05`) must continue passing without slowing down (`sim_animate` defaults to `False`). Run Python tests with `& "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe"` from `code/D9`, JS syntax with `node --check`, and JS unit tests with `node --test`.

## Review Focus

- **Tilted open gripper false bottom-hemisphere vs real side/body contact:** A tilted open gripper hovering `>= margin_mm` above an obstacle/object must not raise a false bottom-hemisphere collision, and an obstacle clearing the narrower upper body (`closed_d/2 + thick`) above the `28 mm` jaw zone must not collide, while genuine tilted side-rim and upper-body hits must still be caught (tested in Task 1).
- **Re-picking an obstacle-top object and returning home afterward:** After placing an object onto an active obstacle top, immediately planning `"home"` must succeed without false collision, and re-picking that obstacle-top object back to the floor must exempt only its supporting obstacle (`support_obs_id`) while still blocking if another obstacle intrudes (tested in Task 1).
- **`sim_animate=True` mid-motion stop & waypoint count invariant:** Calling `/api/twin/stop` during animated simulation must terminate within `< 0.5 s`, `SimWorld.apply_waypoint()` must still be called exactly once per waypoint, and omitting `sim_animate` must keep fast default execution (tested in Task 2).
- **Screen-plane 3D drag + 10 mm grid snap at non-multiple workspace Z bounds (`z_min = 15 mm`) & Z-arrow isolation:** Grid-snapped coordinates must never escape `workspace_mm` (especially `z0 = 15 mm`), and `via_point` / `direct_move` modes must never activate the manual-obstacle upward Z-arrow (tested in Task 3).
- **Approach-leg detour leakage, clear-path single midpoint, and non-collision reach-limit alerts:** `extractEditableViaPoints` must ignore `is_detour` points from the approach leg (`before close`), produce 1 midpoint for a clear `pick_place` carry leg, and a `blocked` plan with `collision: false` and `colliding_obstacles: []` (even with `collision_point` present) must classify as `"reach_limit"` rather than `"collision"` (tested in Tasks 3 & 5).

---

## File Structure

- **Modify `code/D9/twin_planner.py`**: Exact flat-ended finite cylinder vs box/cylinder distance in `_tool_cylinder_hits_obstacle()`, 2-tier open gripper check in `_check_sample_collisions()`, and `support_obs_id` re-pick exemption in `_plan_pick_place_step()`.
- **Modify `code/D9/t04_twin_planner.py`**: Unit tests covering tilted flat-ended cylinder accuracy, 2-tier open gripper body/jaw zones, obstacle-top re-pick, and post-stack home return.
- **Modify `code/D9/twin_sim.py`**: Add `SimWorld.set_live_joints()`, `SimWorld.held_carry_dz_mm()`, and `SimWorld.tip_positions_for_joints()` (keeping `snapshot()`'s 8-key schema untouched for full `t05` compatibility).
- **Modify `code/D9/9_app.py`**: Add optional `sim_animate` (default `False`) to `/api/twin/execute` & `/api/twin/resume`, FK waypoint-to-frame splitting, ~`160 mm/s` (~`30 ms` tick) paced frame stepping with `0.25 s` gripper pause, and `held_carry_dz_mm` in `TwinRunner.status()`.
- **Modify `code/D9/t05_twin_sim_and_api.py`**: Unit tests for `sim_animate=True` frame pacing, `apply_waypoint` once-per-waypoint invariant, held-object carry tracking, immediate mid-animation `/api/twin/stop`, and `resume` `sim_animate` propagation.
- **Create `code/D9/app/twin/scene_helpers.js`**: Pure DOM-free helpers for object `zBase`, 10 mm grid snap + 3D workspace clamping, view-plane drag math, Z-arrow target resolution (manual obstacles only), sequential circular path badge selection & direction arrow placement specs, collision vs reach-limit alert classification, and 60fps joint lerp + `carry_dz` held-object center Z.
- **Create `code/D9/t06_twin_frontend_helpers.mjs`**: Node `node --test` suite testing `scene_helpers.js` and `extractEditableViaPoints` from `operator_ui.js`.
- **Modify `code/D9/app/twin/gizmo.js`**: Object hover `zBase`, manual-obstacle-only `zArrowGroup`, camera-facing 4-way arrow gizmo (`move4Group`) + view-plane 3D drag for via-points & direct targets with hit priority, 10 mm grid snap + reticle snap ring, and real-time `onCursorCoords` callback.
- **Modify `code/D9/app/twin.js`**: Object `zBase` in `buildObjects()`, 3D path direction cones + sequential circular badges (`1, 2, 3…`), collision vs `"도달 한계"` 3D markers, 60fps joint interpolation + `carry_dz` held-object tracking, toggleable 10 mm / 50 mm precision grid layer + axis tick labels, `#twin-coord-hud` positioning, and `setPrecisionGrid` / `updateCameraFacing` wiring.
- **Modify `code/D9/app/index.html` & `code/D9/app/app.css`**: `#i-grid` SVG icon, `#twin-grid-toggle` toolbar button, `#twin-coord-hud` floating cursor badge, `#op-coord-bar` read-only coordinate bar inside `#op-guide-card`, and `.op-collision-card.reach-limit` styling.
- **Modify `code/D9/app/twin/operator_ui.js`**: Export & fix `extractEditableViaPoints()`, split collision vs `"도달 불가 · 이동 범위 확인"` card, pass `sim_animate: !isRealMode()` on execute/resume, shorten `running` polling to `60 ms` (`250 ms` paused), wire `#twin-grid-toggle`, and update `#op-coord-bar` with last-pinned fallback.

---

### Task 1: Exact Flat-Ended Cylinder Collision, 2-Tier Open Gripper & Obstacle-Top Re-Pick

**Files:**
- Modify: `code/D9/twin_planner.py:285-335, 428-560, 1473-1655`
- Test: `code/D9/t04_twin_planner.py`

**Interfaces:**
- Consumes: Existing `twin_planner` helpers (`_obs_params`, `_to_local_pts`, `_point_inside_obs_xy`, `check_jaw_clearance`, `check_linear_segment`, `LANDING_Z_TOL_MM`, `SAFETY_MARGIN_MM`, `EPS`).
- Produces:
  - `_tool_cylinder_hits_obstacle(top_pt: np.ndarray, bottom_pt: np.ndarray, radius_mm: float, obs: dict, margin_mm: float = SAFETY_MARGIN_MM) -> bool` — exact minimum Euclidean distance between a flat-ended finite cylinder (`top_pt..bottom_pt`, `radius_mm`) and box/cylinder `obs`, returning `True` iff distance `< margin_mm - EPS` (or intersecting when `margin_mm <= EPS`).
  - `_open_gripper_tiers(gripper: dict | None, limits) -> tuple[float, float, float]` — returns `(jaw_length_mm, jaw_radius_mm, body_radius_mm)` using `jaw_length_mm = 28.0`, `jaw_r = open_d/2 + thick`, `body_r = closed_d/2 + thick`.
  - `_check_sample_collisions(..., jaw_len: float = 0.0, body_r: float | None = None)` — tests 2 cylinders (lower jaw + upper body) when `held_r <= 0.0` and `jaw_len > 0.0` and `body_r is not None`.
  - `_plan_pick_place_step(...)` — detects supporting obstacle `support_obs_id` where XY overlaps (`_point_inside_obs_xy(..., tol_mm=1.0)`) and `abs(obs_z_top - obj_z_base) <= LANDING_Z_TOL_MM`; exempts `support_obs_id` in `check_jaw_clearance` when `pick_z >= obj_z_base - EPS` and passes `landing_obs_id=support_obs_id, landing_z_mm=obj_z_base` to `chk_down` and `chk_up`.

- [ ] **Step 1: Write failing tests in `code/D9/t04_twin_planner.py`**

Add four test methods to `TestTwinPlanner`:
```python
def test_tilted_flat_cylinder_no_false_bottom_hemisphere_and_real_hits(self) -> None:
    import twin_planner as tp

    # 12 deg tilted open-jaw cylinder (R=63.95) 35 mm above box top (135 mm) -> rim min Z ~156.7, clearance 21.7 > 15 -> NO hit
    tilt = math.radians(12.0)
    L = 172.0
    bot = np.array([200.0, -250.0, 170.0], dtype=float)
    top = np.array([200.0 - L * math.sin(tilt), -250.0, 170.0 + L * math.cos(tilt)], dtype=float)
    obs_box = _make_obs("below_box", 200.0, -250.0, 120.0, 120.0, 135.0)
    obs_cyl = _make_obs("below_cyl", 200.0, -250.0, 120.0, 120.0, 135.0, kind="cylinder")
    self.assertFalse(tp._tool_cylinder_hits_obstacle(top, bot, 63.95, obs_box, margin_mm=15.0))
    self.assertFalse(tp._tool_cylinder_hits_obstacle(top, bot, 63.95, obs_cyl, margin_mm=15.0))

    # Raise box top to 145 mm -> rim min Z ~156.7, clearance 11.7 < 15 -> MUST hit
    obs_box_close = _make_obs("below_close", 200.0, -250.0, 120.0, 120.0, 145.0)
    self.assertTrue(tp._tool_cylinder_hits_obstacle(top, bot, 63.95, obs_box_close, margin_mm=15.0))

def test_open_gripper_two_tier_body_vs_jaw_clearance(self) -> None:
    import twin_planner as tp

    # Vertical open gripper at (200, -250, z=100): jaw zone z=[100..128] R=63.95, body zone z=[128..272] R=25.5.
    # Obstacle floating at z=[150..230] with left face at x=250 (50 mm from axis):
    # clears body (25.5 + 15 = 40.5 < 50) and is above jaw zone (150 >= 128 + 15) -> must PASS.
    pose = self.robot_io.Pose(200.0, -250.0, 100.0, self.limits.tool_rotation_deg)
    q = _solve_pose(self.robot_view, self.dh, self.to_flange, self.home_joints, pose)
    obs_body_clear = _make_obs("high_side", 280.0, -250.0, 60.0, 40.0, 80.0, z_base_mm=150.0)
    chk_ok = tp.check_linear_segment(
        self.dh, self.to_flange, self.limits, pose, pose, q, [obs_body_clear],
        gripper=self.gripper, held_obj=None,
    )
    self.assertTrue(chk_ok["ok"], chk_ok)

    # Move same obstacle left face to x=235 (35 mm from axis < 25.5 + 15 = 40.5) -> upper body MUST hit.
    obs_body_hit = _make_obs("high_hit", 265.0, -250.0, 60.0, 40.0, 80.0, z_base_mm=150.0)
    chk_hit = tp.check_linear_segment(
        self.dh, self.to_flange, self.limits, pose, pose, q, [obs_body_hit],
        gripper=self.gripper, held_obj=None,
    )
    self.assertFalse(chk_hit["ok"])
    self.assertIn("high_hit", chk_hit["colliding_ids"])

def test_repick_object_from_obstacle_top_and_home_after_stack(self) -> None:
    import twin_planner as tp

    plat = _make_obs("obs_auto_1", 245.0, -290.0, 60.0, 90.0, 110.0)
    obj_on_top = _make_cylinder("sim_cyl_1", 245.0, -290.0, height_mm=40.0, diam_mm=40.0, z_base_mm=110.0)
    vault = tp.PlanVault()

    # 1) Home return from place_above_pose (z = 150 + 55 = 205) right above obstacle-top object must be clear (no false collision)
    place_above = self.robot_io.Pose(245.0, -290.0, 205.0, self.limits.tool_rotation_deg)
    q_above = _solve_pose(self.robot_view, self.dh, self.to_flange, self.home_joints, place_above)
    res_home = tp.plan_request(
        {"action": "home"},
        root=CODE_ROOT, limits=self.limits, gripper=self.gripper,
        current_pose=place_above, current_joints=q_above,
        objects=[obj_on_top], obstacles=[plat], table_z_mm=0.0, vault=vault,
    )
    self.assertTrue(res_home["ok"], res_home)
    self.assertEqual(res_home["status"], "clear")
    self.assertEqual(res_home["colliding_obstacles"], [])

    # 2) Re-pick obj_on_top from obs_auto_1 top and place back onto table floor (100, -180)
    res_repick = tp.plan_request(
        {
            "action": "pick_place",
            "object_id": "sim_cyl_1",
            "place": {"x_mm": 100.0, "y_mm": -180.0, "z_surface_mm": 0.0, "landing_obstacle_id": None},
        },
        root=CODE_ROOT, limits=self.limits, gripper=self.gripper,
        current_pose=self.home_pose, current_joints=self.home_joints.tolist(),
        objects=[obj_on_top], obstacles=[plat], table_z_mm=0.0, vault=vault,
    )
    self.assertTrue(res_repick["ok"], res_repick)
    self.assertIn(res_repick["status"], ("clear", "detour_proposed"))
    close_wp = next(wp for wp in res_repick["safe_path"] if wp["gripper_action"] == "close")
    self.assertAlmostEqual(close_wp["z_mm"], 133.0, places=2)
    _assert_inside_workspace(self, self.limits, res_repick["safe_path"])

    # 3) Non-supporting obstacle intruding beside the obstacle-top object must still block jaw clearance
    intruder = _make_obs("side_intruder", 305.0, -290.0, 20.0, 20.0, 160.0)
    res_blocked = tp.plan_request(
        {
            "action": "pick_place",
            "object_id": "sim_cyl_1",
            "place": {"x_mm": 100.0, "y_mm": -180.0, "z_surface_mm": 0.0},
        },
        root=CODE_ROOT, limits=self.limits, gripper=self.gripper,
        current_pose=self.home_pose, current_joints=self.home_joints.tolist(),
        objects=[obj_on_top], obstacles=[plat, intruder], table_z_mm=0.0, vault=vault,
    )
    self.assertFalse(res_blocked["ok"])
    self.assertEqual(res_blocked["status"], "blocked")
```

- [ ] **Step 2: Run new tests to verify they fail**

Run: `Push-Location "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9"; & "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" -m unittest t04_twin_planner.TestTwinPlanner.test_tilted_flat_cylinder_no_false_bottom_hemisphere_and_real_hits t04_twin_planner.TestTwinPlanner.test_open_gripper_two_tier_body_vs_jaw_clearance t04_twin_planner.TestTwinPlanner.test_repick_object_from_obstacle_top_and_home_after_stack -v; Pop-Location`
Expected: FAIL on all 3 tests (tilted capsule false hit, 1-tier open gripper body hit, and re-pick/home collision).

- [ ] **Step 3: Implement flat-ended finite cylinder distance, 2-tier open gripper, and obstacle-top re-pick in `code/D9/twin_planner.py`**

1. Implement `_tool_cylinder_hits_obstacle(top_pt, bottom_pt, radius_mm, obs, margin_mm=SAFETY_MARGIN_MM) -> bool`:
   - Transform `[top_pt, bottom_pt]` into `obs` local frame via `_to_local_pts` to get `a, b, hx, hy, hz, kind`; `r = max(0.0, float(radius_mm))`, `thresh = max(0.0, float(margin_mm))`.
   - Compute `v = b - a`, `L = float(np.linalg.norm(v))`. If `L <= 1e-9`, fall back to `_local_point_dist_sq(a, hx, hy, hz, kind) < (r + thresh) ** 2 - EPS`.
   - Unit axis `u = v / L`, midpoint `c_mid = 0.5 * (a + b)`, half-length `hl = 0.5 * L`.
   - Vertical fast path (`abs(u[2]) > 0.999999`): compute exact `dz = max(0.0, min(a[2], b[2]) - hz, -hz - max(a[2], b[2]))`, `d_xy` in local XY (`hypot(mx, my) - hx` for cylinder else `hypot(max(|mx|-hx,0), max(|my|-hy,0))`), `d_rad = max(0.0, d_xy - r)`; return `math.hypot(d_rad, dz) < thresh - EPS` (or `<= 1e-6` when `thresh <= EPS`).
   - General tilted case: define exact Euclidean projections:
     - `proj_obs(p)`: clamp `z` to `[-hz, hz]`; for `box` clamp `x, y` to `[-hx, hx], [-hy, hy]`; for `cylinder` project `(x, y)` onto disk of radius `hx`.
     - `proj_cyl(q)`: `rel = q - a`, `s = dot(rel, u)`, `s_c = clamp(s, 0.0, L)`, `rad = rel - s * u`, if `||rad|| > r`: `rad *= r / ||rad||`, return `a + s_c * u + rad`.
     - Separating-plane lower bound for unit `n`: `h_obs(n) = hx*|n0| + hy*|n1| + hz*|n2|` (`box`) or `hx*hypot(n0, n1) + hz*|n2|` (`cylinder`); `un = dot(u, n)`; `h_cyl_neg(n) = dot(c_mid, -n) + hl*|un| + r*sqrt(max(0.0, 1.0 - un*un))`; `lb = -h_cyl_neg(n) - h_obs(n)`.
   - Quick separating-axis screen along `(±e_x, ±e_y, ±e_z, ±u)`: if any `lb >= thresh - EPS` (or `lb > 1e-6` when `thresh <= EPS`), return `False`.
   - Convex alternating projections (`p = proj_cyl(proj_obs(c_mid))`, then loop up to 48 iterations: `q = proj_obs(p)`, `p = proj_cyl(q)`):
     - `diff = p - q`, `ub = ||diff||`.
     - If `thresh > EPS`: return `True` if `ub < thresh - EPS`; if `ub > 1e-12`, test `n = diff / ub` and return `False` if `lb(n) >= thresh - EPS`; stop early when `ub - lb <= 1e-4`.
     - If `thresh <= EPS`: return `True` if `ub <= 1e-6`; test `n = diff / ub` and return `False` if `lb(n) > 1e-6`.
   - Final decision: `ub < thresh - EPS` (or `ub <= 1e-6` when `thresh <= EPS`).
2. Add `_open_gripper_tiers(gripper: dict | None, limits) -> tuple[float, float, float]` returning `(jaw_len_mm, 0.5 * open_d + thick, 0.5 * closed_d + thick)` with default `jaw_length_mm = 28.0`.
3. Update `_check_sample_collisions` and `check_linear_segment` to pass `jaw_len, body_r`: when `held_r <= 0.0` and `jaw_len > 0.0` and `body_r is not None`, test lower jaw cylinder `(jaw_top_pos, tip_pos, gripper_r)` and upper body cylinder `(flange_pos, jaw_top_pos, body_r)` (when `gripper_len > eff_jaw_len + 1e-6`).
4. Update `_plan_pick_place_step`:
   - Compute `obj_z_base = obj_z_top - obj_h`.
   - Find `support_obs_id`: first `obs` in `active_obstacles` with `_point_inside_obs_xy(float(target_obj["x_mm"]), float(target_obj["y_mm"]), obs, tol_mm=1.0)` and `abs((float(obs["z_base_mm"]) + float(obs["height_mm"])) - obj_z_base) <= LANDING_Z_TOL_MM`.
   - Build `pick_ignore = {target_id}`; if `support_obs_id is not None and pick_z >= obj_z_base - EPS`: `pick_ignore.add(support_obs_id)`. Pass `ignore_ids=pick_ignore` to `check_jaw_clearance`.
   - Pass `landing_obs_id=support_obs_id, landing_z_mm=obj_z_base if support_obs_id is not None else None` to both `chk_down` and `chk_up`.

- [ ] **Step 4: Run `t04_twin_planner.py` to verify all planner tests pass**

Run: `Push-Location "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9"; & "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" -m unittest t04_twin_planner.py -v; Pop-Location`
Expected: PASS (all existing + 3 new tests OK).

- [ ] **Step 5: Commit**

```bash
git add code/D9/twin_planner.py code/D9/t04_twin_planner.py
git commit -m "fix(D9): exact flat-ended cylinder collision, 2-tier open gripper, and obstacle-top re-pick"
```

---

### Task 2: Backend Simulation Frame Pacing & Live Joint Tracking

**Files:**
- Modify: `code/D9/twin_sim.py:255-345`
- Modify: `code/D9/9_app.py:45-55, 130-150, 260-360, 410-520, 625-735, 1985-2010`
- Test: `code/D9/t05_twin_sim_and_api.py`

**Interfaces:**
- Consumes: `SimWorld._pose_from_joints`, `TwinRunner._interruptible_wait`, `TwinRunner._exec_plan`.
- Produces:
  - `SimWorld.set_live_joints(joints_deg: list[float] | tuple[float, ...]) -> dict` — thread-safely updates `_current_joints`, `_current_pose` via FK, and held object's `(x_mm, y_mm, z_top_mm)` using `_carry_dz_mm`, returning a snapshot dict.
  - `SimWorld.held_carry_dz_mm() -> float` — thread-safely returns `round(float(self._carry_dz_mm), 2) + 0.0` (leaves `snapshot()`'s 8-key schema unchanged).
  - `SimWorld.tip_positions_for_joints(joints_list: list[list[float]]) -> list[tuple[float, float, float]]` — computes FK tip `(x, y, z)` positions for waypoint-to-frame splitting.
  - `TwinRunner.status()` adds `"held_carry_dz_mm": self._held_carry_dz_mm` (`float | None`).
  - `_split_path_joints_by_waypoints(safe_path: list[dict], path_joints: list[list[float]], tip_positions: list[tuple[float, float, float]]) -> list[int]` in `9_app.py` — monotonic FK distance matching returning exact frame index in `path_joints` per waypoint.
  - `/api/twin/execute` and `/api/twin/resume` accept optional `sim_animate: bool` (default `False`). When `sim_animate=True` in `sim` mode, `_exec_plan` steps through intermediate `path_joints` frames at `SIM_ANIMATE_SPEED_MM_S = 160.0` (`SIM_ANIMATE_TICK_S = 0.03` s per tick via `_interruptible_wait`), pauses `SIM_GRIPPER_PAUSE_S = 0.25` s on `"close"` / `"open"`, calls `sim.apply_waypoint()` once per waypoint, and responds immediately to `/api/twin/stop`.

- [ ] **Step 1: Write failing tests in `code/D9/t05_twin_sim_and_api.py`**

Add tests covering `SimWorld.set_live_joints` + `sim_animate=True` execution, stop responsiveness, and fast default compatibility:
```python
def test_sim_world_set_live_joints_moves_held_object_smoothly(self) -> None:
    from twin_sim import SimWorld

    limits = _load_limits()
    sim = SimWorld(CODE_ROOT, limits)
    auto_obs = sim.snapshot()["auto_obstacles"]
    sim.apply_waypoint(
        {"x_mm": 100.0, "y_mm": -180.0, "z_mm": 23.0, "gripper_action": "close", "object_id": "sim_cyl_1"},
        list(limits.home_joints_deg or [0.0] * 6),
        all_obstacles=auto_obs,
    )
    self.assertAlmostEqual(sim.held_carry_dz_mm(), 17.0, places=2)
    snap = sim.set_live_joints(list(limits.home_joints_deg or [0.0] * 6))
    cyl = next(o for o in snap["objects"] if o["id"] == "sim_cyl_1")
    self.assertAlmostEqual(cyl["x_mm"], snap["current_pose"][0], places=1)
    self.assertAlmostEqual(cyl["y_mm"], snap["current_pose"][1], places=1)
    self.assertAlmostEqual(cyl["z_top_mm"], snap["current_pose"][2] + 17.0, places=1)

def test_sim_animate_paces_intermediate_frames_and_stops_immediately(self) -> None:
    import time

    d9 = self._import_app()
    with tempfile.TemporaryDirectory() as tmp:
        root = _make_temp_root(tmp)
        app = d9.App(root, real=False)
        try:
            app.twin_obstacles({"action": "toggle", "id": "obs_auto_1", "enabled": False})
            plan = app.twin_plan({
                "action": "pick_place",
                "object_id": "sim_cyl_1",
                "place": {"x_mm": 300.0, "y_mm": -180.0, "z_surface_mm": 0.0},
            })
            self.assertTrue(plan["ok"], plan.get("reason"))

            counts = {"wp": 0, "live": 0}
            orig_wp = app.sim.apply_waypoint
            orig_live = app.sim.set_live_joints
            app.sim.apply_waypoint = lambda *a, **kw: (counts.__setitem__("wp", counts["wp"] + 1), orig_wp(*a, **kw))[1]
            app.sim.set_live_joints = lambda *a, **kw: (counts.__setitem__("live", counts["live"] + 1), orig_live(*a, **kw))[1]

            app.twin_execute({"token": plan["token"], "confirm": True, "estop_ok": True, "sim_animate": True})
            final = _wait_for_state(app, {"done", "error", "stopped"}, timeout_s=15.0)
            self.assertEqual(final["state"], "done", final.get("error"))
            self.assertEqual(counts["wp"], len(plan["safe_path"]))
            self.assertGreater(counts["live"], len(plan["safe_path"]))

            # Mid-animation stop must abort in < 0.5 s
            plan2 = app.twin_plan({
                "action": "pick_place",
                "object_id": "sim_dice_1",
                "place": {"x_mm": 320.0, "y_mm": -320.0, "z_surface_mm": 0.0},
            })
            self.assertTrue(plan2["ok"], plan2.get("reason"))
            app.twin_execute({"token": plan2["token"], "confirm": True, "estop_ok": True, "sim_animate": True})
            time.sleep(0.08)
            t0 = time.monotonic()
            app.twin_stop({})
            stopped = _wait_for_state(app, {"stopped", "done", "error"}, timeout_s=2.0)
            self.assertEqual(stopped["state"], "stopped")
            self.assertLess(time.monotonic() - t0, 0.5)

            # Default execute without sim_animate stays fast with 0 live frame steps
            counts["live"] = 0
            plan3 = app.twin_plan({"action": "home"})
            self.assertTrue(plan3["ok"], plan3.get("reason"))
            t1 = time.monotonic()
            app.twin_execute({"token": plan3["token"], "confirm": True, "estop_ok": True})
            fast = _wait_for_state(app, {"done", "error", "stopped"}, timeout_s=3.0)
            self.assertEqual(fast["state"], "done", fast.get("error"))
            self.assertEqual(counts["live"], 0)
            self.assertLess(time.monotonic() - t1, 0.5)
        finally:
            app.close()
```

- [ ] **Step 2: Run new tests to verify they fail**

Run: `Push-Location "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9"; & "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" -m unittest t05_twin_sim_and_api.TestSimWorld.test_sim_world_set_live_joints_moves_held_object_smoothly t05_twin_sim_and_api.TestTwinApiAndRunner.test_sim_animate_paces_intermediate_frames_and_stops_immediately -v; Pop-Location`
Expected: FAIL (`AttributeError: 'SimWorld' object has no attribute 'set_live_joints'`).

- [ ] **Step 3: Implement `SimWorld.set_live_joints` in `code/D9/twin_sim.py` and `sim_animate` pacing in `code/D9/9_app.py`**

1. In `code/D9/twin_sim.py`:
   - Add `held_carry_dz_mm(self) -> float`: under `self._lock`, return `round(float(self._carry_dz_mm), 2) + 0.0`.
   - Add `set_live_joints(self, joints_deg: list[float] | tuple[float, ...]) -> dict`: under `self._lock`, set `_current_joints`, recompute `_current_pose = self._pose_from_joints(self._current_joints)`, update held object `(x_mm, y_mm, z_top_mm)` if `_held_object_id is not None`, and return `self._snapshot_unlocked()`.
   - Add `tip_positions_for_joints(self, joints_list: list[list[float]]) -> list[tuple[float, float, float]]` helper using `self._dh` and `self._inv_to_flange`.
2. In `code/D9/9_app.py`:
   - Add constants `SIM_ANIMATE_SPEED_MM_S = 160.0`, `SIM_ANIMATE_TICK_S = 0.03`, `SIM_GRIPPER_PAUSE_S = 0.25`.
   - Implement `_split_path_joints_by_waypoints(safe_path, path_joints, tip_positions) -> list[int]` using monotonic cursor scan with local-minimum early stop (`best_d <= 2.0 and d > best_d + 0.5`).
   - Add `self._sim_animate = False` and `self._held_carry_dz_mm: float | None = None` to `TwinRunner.__init__`, include `"held_carry_dz_mm"` in `TwinRunner.status()`, and reset them in `reset_idle()`.
   - In `TwinRunner.start(token, body)`: read `sim_animate = bool(body.get("sim_animate", req.get("sim_animate", False)))` and store `self._sim_animate = sim_animate`.
   - In `TwinRunner.resume(token, override_plan_token=None, sim_animate=None)` and `App.twin_resume(body)`: if `"sim_animate"` is in `body`, pass `bool(body["sim_animate"])` and update `self._sim_animate`.
   - In `TwinRunner._exec_plan`: in the `else` (`not self.app.real`) branch, when `self._sim_animate` and `path_joints`:
     - Precompute `tip_positions = self.app.sim.tip_positions_for_joints(path_joints)` and `wp_frames = _split_path_joints_by_waypoints(safe_path, path_joints, tip_positions)`.
     - For `idx >= 1`, walk the cumulative time curve (`dt = max(d_mm / SIM_ANIMATE_SPEED_MM_S, max_jdiff / 120.0)`) of `path_joints[prev_f : cur_f + 1]` at `SIM_ANIMATE_TICK_S` intervals, linearly interpolating `q(t)`, calling `snap = self.app.sim.set_live_joints(q)`, updating `_current_joints`, `_held_object_id`, `_held_carry_dz_mm = self.app.sim.held_carry_dz_mm()`, and calling `self._interruptible_wait(step_dt)` (returning `False` on stop).
     - At each waypoint arrival, call `self.app.sim.apply_waypoint(wp, wp_joints, all_obstacles=all_obs)` exactly once, update `_waypoint_index`, `_step_index`, `_current_joints`, `_held_object_id`, `_held_carry_dz_mm = self.app.sim.held_carry_dz_mm()`, `_message`, and if `gripper_action in ("close", "open")`, wait `SIM_GRIPPER_PAUSE_S` via `_interruptible_wait`.
     - When `not self._sim_animate`: keep exact existing fast path (`SIM_WAYPOINT_S = 0.01`).

- [ ] **Step 4: Run `t05_twin_sim_and_api.py` (including existing tests for speed and schema compatibility)**

Run: `Push-Location "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9"; & "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" -m unittest t05_twin_sim_and_api.py -v; Pop-Location`
Expected: PASS (all existing + 2 new tests OK).

- [ ] **Step 5: Commit**

```bash
git add code/D9/twin_sim.py code/D9/9_app.py code/D9/t05_twin_sim_and_api.py
git commit -m "feat(D9): add sim_animate frame pacing and live joint updates"
```

---

### Task 3: Pure Frontend Helpers & 3D Interaction Upgrades (`scene_helpers.js`, `gizmo.js`)

**Files:**
- Create: `code/D9/app/twin/scene_helpers.js`
- Create: `code/D9/t06_twin_frontend_helpers.mjs`
- Modify: `code/D9/app/twin/gizmo.js:1-1619`

**Interfaces:**
- Consumes: `THREE` (in `gizmo.js`), `workspaceBox`, `tableZ`, `gridSnap` (`boolean`), `gridStepMm` (`10`), `callbacks.onCursorCoords`.
- Produces (`scene_helpers.js` — pure ES module, zero `THREE` or DOM imports):
  - `computeObjectZBase(obj: { z_top_mm?: number, height_mm?: number }, floorZ: number) -> number` — `Number.isFinite(zTop) ? Math.max(floorZ, zTop - h) : floorZ`.
  - `snapValueToGrid(val: number, stepMm = 10) -> number` — `Math.round(val / stepMm) * stepMm`.
  - `snapAndClampPoint3D(pt: { x_mm, y_mm, z_mm }, workspaceBox, { snap = false, stepMm = 10 } = {}) -> { x_mm, y_mm, z_mm, clamped, clampedX, clampedY, clampedZ, rawX, rawY, rawZ }` — snaps first when `snap` is true, then strictly clamps inside `workspaceBox` XY & Z (`round1`).
  - `resolveActiveZTargetInfo(ctx) -> { type: "obstacle", obs, x, y, zTip, zBase, labelText } | null` — returns ONLY manual obstacle Z-arrow targets (`via` and `direct` excluded).
  - `classifyDraftPlanAlert(plan) -> "none" | "collision" | "reach_limit" | "detour"` — returns `"collision"` / `"detour"` only when `plan.collision === true` or `(plan.colliding_obstacles?.length > 0)`; returns `"reach_limit"` when blocked without collision.
  - `computeSegmentArrowSpecs(a, b, spacingMm = 80, minDistMm = 12) -> Array<{ pos: [number, number, number], dir: [number, number, number] }>` — returns 0 specs if `dist < minDistMm`, 1 at midpoint if `< spacingMm`, else evenly spaced cones along `a -> b`.
  - `selectSequentialPathBadges(safeWps) -> Array<{ seq: number, index: number, x_mm: number, y_mm: number, z_mm: number, badgeOffset: [number, number, number], isGripper: boolean, isDetour: boolean }>` — selects start, end, detour, gripper-action, and corner (`angle >= 20°`) points, offsets stacked vertical gripper points to avoid overlap, and assigns sequential `1, 2, 3…`.
  - `stepJointsLerp(displayQ, targetQ, dtSec, rate = 18) -> { joints: number[], done: boolean }` and `computeHeldCenterZ(tipZ, objHeight, carryDz = 17) -> number`.
- Produces (`gizmo.js`):
  - Re-exports `clampXYToWorkspace` and `snapValueToGrid`.
  - `gizmo.updateCameraFacing()` — aligns camera-facing 4-way arrow gizmo (`move4Group`) to `camera.quaternion` on camera orbit/render.
  - `callbacks.onCursorCoords(info | null)` — emits `{ kind, x_mm, y_mm, z_mm, snapped, clientX, clientY }` on hover and drag, or `null` on `pointerleave`.

- [ ] **Step 1: Write failing Node unit tests in `code/D9/t06_twin_frontend_helpers.mjs`**

Create `code/D9/t06_twin_frontend_helpers.mjs` using `node:test` and `node:assert/strict` testing:
- `computeObjectZBase`: object on obstacle top (`z_top_mm: 150, height_mm: 40, floorZ: 0` → `110`), object on floor (`z_top_mm: 40` → `0`), missing `z_top_mm` → `floorZ`.
- `snapAndClampPoint3D`: with `snap: true, stepMm: 10` and `ws = [[0, 450], [-480, -100], [15, 320]]`, `(124.3, -236.8, 12.0)` → `(120, -240, 15)` with `clampedZ: true`; `(448, -96, 324)` → `(450, -100, 320)` strictly inside bounds.
- `resolveActiveZTargetInfo`: returns `null` in `via_point` and `direct_move` modes and for `via`/`direct` in `edit` mode; returns `{ type: "obstacle", ... }` only for selected manual obstacles in `edit`/`add_box`/`add_cylinder` when `!isRunning`.
- `classifyDraftPlanAlert`: `{ status: "blocked", collision: false, colliding_obstacles: [], collision_point: [100, -200, 300] }` → `"reach_limit"`; `{ status: "blocked", collision: true, colliding_obstacles: ["obs_1"] }` → `"collision"`; `{ status: "detour_proposed", collision: true, colliding_obstacles: ["obs_1"] }` → `"detour"`; `{ status: "clear" }` → `"none"`.
- `computeSegmentArrowSpecs`: `< 12 mm` → `[]`; `50 mm` → 1 midpoint arrow; `250 mm` → 3 evenly spaced arrows pointing along unit direction.
- `selectSequentialPathBadges`: 7-point pick-and-place path produces contiguous `seq: 1, 2, 3, ...` with no skipped integers and non-zero offset for vertically stacked gripper points.
- `stepJointsLerp` & `computeHeldCenterZ`: converges smoothly toward target joints and `computeHeldCenterZ(133, 40, 17) === 130`.

- [ ] **Step 2: Run Node test to verify it fails**

Run: `Push-Location "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9"; node --test t06_twin_frontend_helpers.mjs; Pop-Location`
Expected: FAIL with `ERR_MODULE_NOT_FOUND` for `./app/twin/scene_helpers.js`.

- [ ] **Step 3: Implement `code/D9/app/twin/scene_helpers.js` and update `code/D9/app/twin/gizmo.js`**

1. Implement all exported functions in `code/D9/app/twin/scene_helpers.js` matching the Interfaces block.
2. Update `code/D9/app/twin/gizmo.js`:
   - Import helpers from `./scene_helpers.js`.
   - Fix `pickHoverGroup.position.set(o.x_mm, o.y_mm, computeObjectZBase(o, tableZ))` in `updateHover()`.
   - Replace `resolveActiveZTarget(c)` with `resolveActiveZTargetInfo(c)` so `zArrowGroup` ONLY activates for manual obstacles (and remove `via`/`direct` branches from `z_arrow` drag handling).
   - Add camera-facing 4-way arrow gizmo (`move4Group`) with 4 orthogonal arrows (`+X, -X, +Y, -Y` in local camera XY plane), center ring, invisible hit sphere (`userData.gizmoHandle = "move4"`), vertical drop dashed line + floor dot + dynamic height/coord tag.
   - Add `updateCameraFacing()` (copies `camera.quaternion` onto `move4Group` and scales gently with camera distance) and expose it on the returned controller.
   - Show `move4Group` when hovering, selecting, or dragging a via-point (`via_point` / `edit`) or direct-move target (`direct_move` / `edit`), setting `domElement.style.cursor = "move"`.
   - Give `move4Hit`, `viaPointMeshes`, and `directTargetMesh` hit priority in `onPointerDown` (before floor click / orbit).
   - Implement `activeDrag.type === "move4"`: build a camera-parallel `viewPlane` through `anchor` using `camera.getWorldDirection(viewNormal)`, intersect pointer ray, apply `grabOffset`, run `snapAndClampPoint3D(..., { snap: Boolean(c.gridSnap), stepMm: c.gridStepMm || 10 })`, show `clampGroup` on boundary hit, emit preview (`onViaPointPreview` / `onDirectTargetPreview`) and `onCursorCoords`, and commit (`onViaPointMoved` / `onDirectTarget`) on pointerup.
   - Apply `10 mm` grid snapping when `c.gridSnap === true` to floor clicks/hovers, obstacle-top clicks/hovers, `add_box`/`add_cylinder` creation, and `obs_move`/`obs_resize` (always clamped inside `workspaceBox`), and add a visible grid-intersection highlight ring + `"격자 스냅"` suffix on hover reticles.
   - Emit `callbacks.onCursorCoords({ kind, x_mm, y_mm, z_mm, snapped, clientX, clientY })` during `updateHover` and `onPointerMoveDrag`, and `callbacks.onCursorCoords(null)` on `onPointerLeave`.

- [ ] **Step 4: Run JS syntax check and Node unit tests**

Run: `Push-Location "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9"; node --check app/twin/scene_helpers.js; node --check app/twin/gizmo.js; node --test t06_twin_frontend_helpers.mjs; Pop-Location`
Expected: PASS (0 syntax errors, all `scene_helpers` tests pass).

- [ ] **Step 5: Commit**

```bash
git add code/D9/app/twin/scene_helpers.js code/D9/app/twin/gizmo.js code/D9/t06_twin_frontend_helpers.mjs
git commit -m "feat(D9): add 4-way camera-plane drag, grid snap, zBase hover, and cursor coords in gizmo"
```

---

### Task 4: 3D Scene Upgrades in `app/twin.js`

**Files:**
- Modify: `code/D9/app/twin.js:1-1925`

**Interfaces:**
- Consumes: `code/D9/app/twin/scene_helpers.js`, `gizmo.updateCameraFacing()`, `callbacks.onCursorCoords`.
- Produces on `twinScene`:
  - `setPrecisionGrid(enabled: boolean) -> void` and `isPrecisionGridEnabled() -> boolean`.
  - `setLiveRobotState(jointsDeg, heldObjectId = null, labelText = null, carryDzMm = null)` — interpolates displayed joints smoothly at 60fps via `requestAnimationFrame` when `isRunning` (unless reduced motion) and tracks held object with `computeHeldCenterZ(tipZ, h, carryDzMm)`.
  - Updates `#twin-coord-hud` DOM position/text inside `#twin-stage` on cursor move/drag and forwards `onCursorCoords` to `operator_ui.js`.

- [ ] **Step 1: Verify current `twin.js` syntax and plan exact changes**

Run: `Push-Location "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9"; node --check app/twin.js; Pop-Location`
Expected: PASS (exit code 0).

- [ ] **Step 2: Implement 3D visual, interpolation, precision grid, and HUD updates in `code/D9/app/twin.js`**

1. Import `{ computeObjectZBase, classifyDraftPlanAlert, computeSegmentArrowSpecs, selectSequentialPathBadges, stepJointsLerp, computeHeldCenterZ }` from `./twin/scene_helpers.js`.
2. **Object `zBase` (Spec 4.1)**: In `buildObjects()`, compute `zBase = computeObjectZBase(o, floorZ)` and place mesh at `zBase + h * 0.5`, name label at `zBase + h + 24`, queue badge at `zBase + h + 58`; store `height: h` on each `heldById` entry.
3. **Path direction cones & sequential circular badges (Spec 4.2)**: In `buildDraftPath()`:
   - For each consecutive pair in `safeWps`, call `computeSegmentArrowSpecs(a, b, 80, 12)` and add bright lime 3D cone arrowheads with a thin white collar ring oriented along `dir`.
   - Call `selectSequentialPathBadges(safeWps)` and render circular sequential badges (`1, 2, 3…`) at `pos + badgeOffset` using `label(String(b.seq), ..., "#ffffff", 16, { circle: true, bg: b.isGripper ? "#15803d" : "#16a34a", renderOrder: 17 })`.
4. **Collision vs reach-limit 3D visuals (Spec 4.4)**: In `buildDraftPath()` and `setDraftPlan()`:
   - Use `const alertKind = classifyDraftPlanAlert(draftPlan); const hasCollision = alertKind === "collision" || alertKind === "detour";`.
   - Only draw red dashed `direct_path`, red pulsing `collisionSphere`/`collisionRing`, `"충돌 위험"` label, and red `collidingIds` obstacle highlights when `hasCollision` is `true`.
   - When `alertKind === "reach_limit"` and `collision_point` is present: draw an amber/purple marker (`#d97706` sphere + `#7c3aed` ring, non-pulsing) with `"도달 한계"` label (`bg: "rgba(255,247,237,0.96)", borderColor: "#d97706", color: "#9a3412"`), and set status pill to `setStatusPill("warn", "도달 한계")`.
5. **60fps joint interpolation + `carry_dz` held-object tracking (Spec 4.5)**:
   - Track `liveDisplayJoints`, `liveTargetJoints`, `liveInterpActive`, `liveLabelText`, `liveHeldCarryDz`.
   - Update `setJoints(q, what)` to record `liveDisplayJoints = q.slice(0, 6)`.
   - Implement `applyLiveVisualPose(q, heldObjectId, labelText, carryDz)` placing the held object center at `(tipPos.x, tipPos.y, computeHeldCenterZ(tipPos.z, entry.height, carryDz))` (preserving upright orientation and label/badge offsets).
   - In `setLiveRobotState(jointsDeg, heldObjectId, labelText, carryDz)`: when `isRunning && liveDisplayJoints && !reducedMotionQuery.matches`, set `liveTargetJoints` and `liveInterpActive = true`, calling `ensureAnimLoop()`; otherwise snap immediately.
   - Include `liveInterpActive` in `needsAnimLoop()` and advance `stepJointsLerp` inside `tickAnim(nowMs)`. Reset `liveInterpActive = false` on `load()`, `clearDraftPlan()`, `playPlan()`, and `setRunningState(false)` (snapping to final target if present).
6. **Toggleable 10 mm / 50 mm precision grid layer (Spec 4.6)**:
   - Add `precisionGridGroup = new THREE.Group()` to `scene` (`visible = precisionGridEnabled`, default `false`).
   - Implement `buildPrecisionGrid(d, z0)` covering `d.box` XY at `z = z0 + 0.9`: `10 mm` minor `LineSegments`, `50 mm` major `LineSegments`, outer workspace border, and `50 mm` X/Y axis tick labels outside the workspace edges. Rebuild in `load()` and `applyScenePatch()` when `table_z_mm` changes.
   - Pass `gridSnap: precisionGridEnabled, gridStepMm: 10` in `gizmo`'s `getContext()`.
   - Expose `setPrecisionGrid(enabled)` and `isPrecisionGridEnabled()` on `twinScene`.
7. **Camera-facing gizmo sync & cursor HUD (Spec 4.3 & 4.7)**:
   - Call `gizmo.updateCameraFacing()` inside `render()`.
   - Handle `onCursorCoords(info)` from `gizmo`: update `#twin-coord-hud` visibility, text (`kind` + `X · Y · Z mm` + snap tag), and bottom-right cursor position clamped inside `#twin-stage`, and forward `info` to `callbacks.onCursorCoords`.

- [ ] **Step 3: Verify `twin.js` syntax**

Run: `Push-Location "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9"; node --check app/twin.js; Pop-Location`
Expected: PASS (exit code 0).

- [ ] **Step 4: Commit**

```bash
git add code/D9/app/twin.js
git commit -m "feat(D9): add path arrows, sequential badges, 60fps joint lerp, precision grid, and reach-limit visuals"
```

---

### Task 5: Operator UI, HTML & CSS Wiring + Full Regression Verification

**Files:**
- Modify: `code/D9/app/index.html:10-150`
- Modify: `code/D9/app/app.css:295-650`
- Modify: `code/D9/app/twin/operator_ui.js:1-1584`
- Test: `code/D9/t06_twin_frontend_helpers.mjs`

**Interfaces:**
- Consumes: `twinScene.setPrecisionGrid`, `twinScene.isPrecisionGridEnabled`, `twinScene.setLiveRobotState(joints, heldId, label, carryDz)`, `callbacks.onCursorCoords`, `classifyDraftPlanAlert` from `./scene_helpers.js`.
- Produces:
  - Exported `extractEditableViaPoints(plan, stepIndex = null) -> Array<{ x_mm, y_mm, z_mm }>` in `operator_ui.js` — extracts only carry-leg (`after close && before open`) detour/via points for `pick_place`, or a single clean midpoint between `집기 후 상승` and `놓기 위` when clear.
  - `#twin-grid-toggle` toolbar button toggling precision grid & 10 mm snap (default OFF).
  - `#twin-coord-hud` (floating beside cursor) and `#op-coord-bar` (inside `#op-guide-card`, read-only `X, Y, Z mm` retaining last selected/specified target when cursor leaves 3D canvas).
  - `#op-collision-card` separating `"도달 불가 · 이동 범위 확인"` (`.reach-limit`) from obstacle collision warnings.
  - `POLL_RUNNING_MS = 60` (`POLL_PAUSED_MS = 250`) and `sim_animate: !isRealMode()` sent on `/api/twin/execute` and `/api/twin/resume`.

- [ ] **Step 1: Add failing `extractEditableViaPoints` tests to `code/D9/t06_twin_frontend_helpers.mjs`**

Append tests importing `{ extractEditableViaPoints }` from `./app/twin/operator_ui.js`:
- `pick_place` with `is_detour: true` in approach leg (`before close`) and clear carry leg (`after close, before open`): must NOT include the approach detour point; must return 1 midpoint between `집기 후 상승` and `놓기 위`.
- `pick_place` with `is_detour: true` in carry leg: must return only the carry-leg detour point(s).
- Clear `pick_place` (`집기 위`, `집기(닫기)`, `집기 후 상승`, `놓기 위`, `놓기(열기)`, `놓기 후 상승`): must return exactly 1 midpoint `(avg x, avg y, avg z)` between `집기 후 상승` and `놓기 위` — never the duplicate fixed endpoints.
- Clear 2-point `direct_move`: returns 1 midpoint between start and end.

- [ ] **Step 2: Run Node test to verify the new `extractEditableViaPoints` tests fail**

Run: `Push-Location "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9"; node --test t06_twin_frontend_helpers.mjs; Pop-Location`
Expected: FAIL (`extractEditableViaPoints` not exported or returns approach detour / 3 fixed endpoints).

- [ ] **Step 3: Update `app/index.html`, `app/app.css`, and `app/twin/operator_ui.js`**

1. **`code/D9/app/index.html`**:
   - Add `<symbol id="i-grid" viewBox="0 0 20 20">` (3×3 grid lines) inside `<svg class="sprite">`.
   - Add `<button type="button" id="twin-grid-toggle" class="view-btn" aria-pressed="false" title="10 mm 정밀 격자와 격자 교차점 스냅을 켜거나 끕니다"><svg class="ic"><use href="#i-grid"/></svg><span>정밀 격자</span></button>` in `.twin-toolbar-right`.
   - Add `<div id="twin-coord-hud" class="twin-coord-hud" aria-hidden="true" hidden><span class="coord-hud-kind"></span><span class="coord-hud-xyz"></span></div>` inside `#twin-stage`.
   - Add read-only `#op-coord-bar` (`#op-coord-kind`, `#op-coord-snap`, `#op-coord-x`, `#op-coord-y`, `#op-coord-z`) inside `#op-guide-card` below `#op-guide-text`.
2. **`code/D9/app/app.css`**:
   - Add `.view-btn.active, .view-btn[aria-pressed="true"]` highlight style.
   - Add `.twin-coord-hud`, `.coord-hud-kind`, `.coord-hud-xyz` floating HUD styles (`pointer-events: none`, `tabular-nums`, crisp dark slate translucent badge).
   - Add `.op-coord-bar`, `.op-coord-head`, `.op-coord-kind`, `.op-coord-snap`, `.op-coord-grid`, `.op-coord-cell` styles (`tabular-nums`).
   - Add `.op-collision-card.reach-limit` calm amber/purple styling (`background: #fff7ed; border-color: #d97706; color: #7c2d12; animation: none;`) and `.op-collision-card.reach-limit .op-collision-head { color: #b45309; }`.
3. **`code/D9/app/twin/operator_ui.js`**:
   - Import `{ classifyDraftPlanAlert }` from `./scene_helpers.js`.
   - Export and rewrite `extractEditableViaPoints(plan, stepIndex = null)` to slice carry leg (`closeIdx + 1 .. openIdx`) for `pick_place` and return 1 clean midpoint on clear paths; update `handleEditDetour()` to pass `ui.editingStepIndex` and update `VIA_EDIT_HINT` + `direct_move` / `via_point` guide copy in `updateGuideText()` to describe the 4-way camera-plane arrow drag (`"경유점의 4방향 화살표를 드래그해 경로를 수정하세요"`).
   - Update `updateCollisionCard(plan, extraReason)`: use `classifyDraftPlanAlert(plan)`; toggle `.reach-limit` class and set title `"도달 불가 · 이동 범위 확인"` when `alertKind === "reach_limit"` (keeping `plan.reason` verbatim).
   - Update `handleApprove()`: send `sim_animate: !isRealMode()` in both `/api/twin/execute` and `/api/twin/resume` payloads.
   - Split polling interval into `POLL_RUNNING_MS = 60` and `POLL_PAUSED_MS = 250` in `scheduleNextPoll()`, and forward `st.held_carry_dz_mm` to `twinScene.setLiveRobotState(st.current_joints, st.held_object_id, progressText, st.held_carry_dz_mm)`.
   - Bind `#twin-grid-toggle` to `twinScene.setPrecisionGrid(...)` + `aria-pressed` + `.active` class + `#op-coord-snap` badge.
   - Wire `onCursorCoords` + `onPickObject` / `onPickDestination` / `onDirectTarget` / `onAddViaPoint` / `onViaPointMoved` to update `#op-coord-bar` live while hovering/dragging and retain the last pinned target coordinates when the cursor leaves the 3D canvas.

- [ ] **Step 4: Run full JS + Python verification suite**

Run:
```powershell
Push-Location "c:\Users\125\Desktop\오후택 강사님\vision-ai-robot-lab\code\D9"
node --check app/twin/scene_helpers.js
node --check app/twin/gizmo.js
node --check app/twin.js
node --check app/twin/operator_ui.js
node --check app/app.js
node --test t06_twin_frontend_helpers.mjs
& "C:\Users\125\Desktop\오후택 강사님\.venv\Scripts\python.exe" -m unittest t01_camera_check.py t02_motion_timing.py t03_twin_obstacles.py t04_twin_planner.py t05_twin_sim_and_api.py -v
Pop-Location
```
Expected: ALL JS syntax checks exit 0, ALL `t06_twin_frontend_helpers.mjs` tests PASS, and ALL Python tests (`t01`–`t05`) PASS with zero regressions.

- [ ] **Step 5: Commit**

```bash
git add code/D9/app/index.html code/D9/app/app.css code/D9/app/twin/operator_ui.js code/D9/t06_twin_frontend_helpers.mjs
git commit -m "feat(D9): add precision grid toggle, coord HUD/bar, reach-limit card, via fix, and 60ms sim polling"
```
