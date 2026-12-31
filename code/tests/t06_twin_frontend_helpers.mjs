import assert from "node:assert/strict";
import test from "node:test";

import * as sceneHelpers from "../app/twin/scene_helpers.js";
import {
  canDeleteSelectedObstacleOnKey,
  canDeleteViaPointOnKey,
  clampObstacleNumericPatch,
  findFreeFloorSpot,
  cameraRangeEnds,
  classifyDraftPlanAlert,
  computeHeldCenterZ,
  computeObjectZBase,
  computeSegmentArrowSpecs,
  isPointReachableInMap,
  resolveActiveZTargetInfo,
  resolveGoDispatch,
  selectSequentialPathBadges,
  shouldStopBeforeAutoExecute,
  snapAndClampPoint3D,
  snapValueToGrid,
  stepJointsLerp,
  verticalDragDeltaMm,
} from "../app/twin/scene_helpers.js";
import { extractEditableViaPoints } from "../app/twin/operator_ui.js";

test("computeObjectZBase computes base height on obstacle, floor, and missing z_top_mm", () => {
  assert.equal(computeObjectZBase({ z_top_mm: 150, height_mm: 40 }, 0), 110);
  assert.equal(computeObjectZBase({ z_top_mm: 40, height_mm: 40 }, 0), 0);
  assert.equal(computeObjectZBase({ z_top_mm: 40, height_mm: 40 }, 10), 10);
  assert.equal(computeObjectZBase({ z_top_mm: 20, height_mm: 40 }, 0), 0);
  assert.equal(computeObjectZBase({ height_mm: 40 }, 12), 12);
  assert.equal(computeObjectZBase({ z_top_mm: null, height_mm: 40 }, 12), 12);
  assert.equal(computeObjectZBase(null, 5), 5);
});

test("snapValueToGrid snaps to nearest step and avoids -0", () => {
  assert.equal(snapValueToGrid(124.3, 10), 120);
  assert.equal(snapValueToGrid(-236.8, 10), -240);
  assert.equal(Object.is(snapValueToGrid(-2, 10), 0), true);
  assert.equal(snapValueToGrid(12.6, 5), 15);
});

test("snapAndClampPoint3D snaps then strictly clamps inside workspaceBox", () => {
  const ws = [[0, 450], [-480, -100], [15, 320]];

  const lowZ = snapAndClampPoint3D(
    { x_mm: 124.3, y_mm: -236.8, z_mm: 12.0 },
    ws,
    { snap: true, stepMm: 10 },
  );
  assert.equal(lowZ.x_mm, 120);
  assert.equal(lowZ.y_mm, -240);
  assert.equal(lowZ.z_mm, 15);
  assert.equal(lowZ.clamped, true);
  assert.equal(lowZ.clampedX, false);
  assert.equal(lowZ.clampedY, false);
  assert.equal(lowZ.clampedZ, true);
  assert.equal(lowZ.rawX, 124.3);
  assert.equal(lowZ.rawY, -236.8);
  assert.equal(lowZ.rawZ, 12.0);

  const edge = snapAndClampPoint3D(
    { x_mm: 448, y_mm: -96, z_mm: 324 },
    ws,
    { snap: true, stepMm: 10 },
  );
  assert.equal(edge.x_mm, 450);
  assert.equal(edge.y_mm, -100);
  assert.equal(edge.z_mm, 320);

  const over = snapAndClampPoint3D(
    { x_mm: 458, y_mm: -92, z_mm: 326 },
    ws,
    { snap: true, stepMm: 10 },
  );
  assert.equal(over.x_mm, 450);
  assert.equal(over.y_mm, -100);
  assert.equal(over.z_mm, 320);
  assert.equal(over.clamped, true);
  assert.equal(over.clampedX, true);
  assert.equal(over.clampedY, true);
  assert.equal(over.clampedZ, true);

  const noSnap = snapAndClampPoint3D(
    { x_mm: 124.36, y_mm: -236.82, z_mm: 18.24 },
    ws,
    { snap: false, stepMm: 10 },
  );
  assert.equal(noSnap.x_mm, 124.4);
  assert.equal(noSnap.y_mm, -236.8);
  assert.equal(noSnap.z_mm, 18.2);
  assert.equal(noSnap.clamped, false);
});

test("resolveActiveZTargetInfo returns only manual obstacles when not running", () => {
  const manualObs = {
    id: "obs_m1",
    source: "manual",
    x_mm: 200,
    y_mm: -250,
    z_base_mm: 0,
    height_mm: 80,
  };
  const autoObs = {
    id: "obs_a1",
    source: "auto",
    x_mm: 100,
    y_mm: -200,
    z_base_mm: 0,
    height_mm: 60,
  };
  const viaPoints = [{ x_mm: 150, y_mm: -200, z_mm: 180 }];
  const directTarget = { x_mm: 250, y_mm: -300, z_mm: 120 };

  assert.equal(
    resolveActiveZTargetInfo({
      toolMode: "via_point",
      tableZ: 0,
      obstacles: [manualObs],
      selectedObstacleId: manualObs.id,
      viaPoints,
      selectedViaIndex: 0,
      directTarget,
      isRunning: false,
    }),
    null,
  );
  assert.equal(
    resolveActiveZTargetInfo({
      toolMode: "direct_move",
      tableZ: 0,
      obstacles: [manualObs],
      selectedObstacleId: manualObs.id,
      viaPoints,
      directTarget,
      isRunning: false,
    }),
    null,
  );
  assert.equal(
    resolveActiveZTargetInfo({
      toolMode: "edit",
      tableZ: 0,
      obstacles: [autoObs],
      selectedObstacleId: null,
      viaPoints,
      selectedViaIndex: 0,
      directTarget,
      isRunning: false,
    }),
    null,
  );
  assert.equal(
    resolveActiveZTargetInfo({
      toolMode: "edit",
      tableZ: 0,
      obstacles: [autoObs],
      selectedObstacleId: autoObs.id,
      viaPoints,
      directTarget,
      isRunning: false,
    }),
    null,
  );
  assert.equal(
    resolveActiveZTargetInfo({
      toolMode: "edit",
      tableZ: 0,
      obstacles: [manualObs],
      selectedObstacleId: manualObs.id,
      isRunning: true,
    }),
    null,
  );

  for (const mode of ["edit", "add_box", "add_cylinder"]) {
    const info = resolveActiveZTargetInfo({
      toolMode: mode,
      tableZ: 5,
      obstacles: [manualObs],
      selectedObstacleId: manualObs.id,
      isRunning: false,
    });
    assert.deepEqual(info, {
      type: "obstacle",
      obs: manualObs,
      x: 200,
      y: -250,
      zTip: 80,
      zBase: 5,
      labelText: "높이 80 mm",
    });
  }
});

test("classifyDraftPlanAlert distinguishes reach_limit, collision, detour, and none", () => {
  assert.equal(
    classifyDraftPlanAlert({
      status: "blocked",
      collision: false,
      colliding_obstacles: [],
      collision_point: [100, -200, 300],
    }),
    "reach_limit",
  );
  assert.equal(
    classifyDraftPlanAlert({
      status: "blocked",
      collision: true,
      colliding_obstacles: ["obs_1"],
    }),
    "collision",
  );
  assert.equal(
    classifyDraftPlanAlert({
      status: "blocked",
      collision: false,
      colliding_obstacles: ["obs_1"],
    }),
    "collision",
  );
  assert.equal(
    classifyDraftPlanAlert({
      status: "detour_proposed",
      collision: true,
      colliding_obstacles: ["obs_1"],
    }),
    "detour",
  );
  assert.equal(
    classifyDraftPlanAlert({
      status: "detour_proposed",
      collision: false,
      colliding_obstacles: [],
    }),
    "none",
  );
  assert.equal(classifyDraftPlanAlert({ status: "clear" }), "none");
  assert.equal(classifyDraftPlanAlert(null), "none");
});

test("computeSegmentArrowSpecs handles short, medium, and long segments", () => {
  assert.deepEqual(computeSegmentArrowSpecs([0, 0, 0], [10, 0, 0]), []);

  const mid = computeSegmentArrowSpecs([0, 0, 0], [50, 0, 0]);
  assert.equal(mid.length, 1);
  assert.deepEqual(mid[0].pos, [25, 0, 0]);
  assert.deepEqual(mid[0].dir, [1, 0, 0]);

  const long = computeSegmentArrowSpecs(
    { x_mm: 0, y_mm: 0, z_mm: 0 },
    { x_mm: 0, y_mm: 250, z_mm: 0 },
    80,
    12,
  );
  assert.equal(long.length, 3);
  assert.ok(Math.abs(long[0].pos[1] - 62.5) < 1e-6);
  assert.ok(Math.abs(long[1].pos[1] - 125.0) < 1e-6);
  assert.ok(Math.abs(long[2].pos[1] - 187.5) < 1e-6);
  for (const spec of long) {
    assert.deepEqual(spec.dir, [0, 1, 0]);
  }
});

test("selectSequentialPathBadges assigns contiguous numbers and offsets stacked gripper points", () => {
  const safeWps = [
    { x_mm: 0, y_mm: -200, z_mm: 220 },
    { x_mm: 120, y_mm: -200, z_mm: 180 },
    { x_mm: 120, y_mm: -200, z_mm: 40, gripper_action: "close" },
    { x_mm: 120, y_mm: -200, z_mm: 180 },
    { x_mm: 280, y_mm: -200, z_mm: 180 },
    { x_mm: 280, y_mm: -200, z_mm: 40, gripper_action: "open" },
    { x_mm: 280, y_mm: -200, z_mm: 180 },
  ];
  const badges = selectSequentialPathBadges(safeWps);
  assert.ok(badges.length >= 4);
  badges.forEach((b, i) => {
    assert.equal(b.seq, i + 1);
  });

  const closeBadge = badges.find((b) => b.index === 2);
  const abovePickBadge = badges.find((b) => b.index === 1);
  const openBadge = badges.find((b) => b.index === 5);
  assert.ok(closeBadge && closeBadge.isGripper);
  assert.ok(openBadge && openBadge.isGripper);
  assert.ok(abovePickBadge);
  assert.notDeepEqual(closeBadge.badgeOffset, [0, 0, 0]);
  assert.notDeepEqual(closeBadge.badgeOffset, abovePickBadge.badgeOffset);
});

test("stepJointsLerp converges smoothly and computeHeldCenterZ preserves tip offset", () => {
  const start = [0, 0, 0, 0, 0, 0];
  const target = [10, -20, 30, 0, 0, 0];
  const step1 = stepJointsLerp(start, target, 1 / 60, 18);
  assert.equal(step1.done, false);
  assert.ok(step1.joints[0] > 0 && step1.joints[0] < 10);
  assert.ok(step1.joints[1] < 0 && step1.joints[1] > -20);

  let cur = start;
  let done = false;
  for (let i = 0; i < 120; i += 1) {
    const r = stepJointsLerp(cur, target, 1 / 60, 18);
    cur = r.joints;
    done = r.done;
    if (done) break;
  }
  assert.equal(done, true);
  assert.deepEqual(cur, target);

  assert.equal(computeHeldCenterZ(133, 40, 17), 130);
});

test("extractEditableViaPoints ignores approach detours and returns one midpoint on clear carry leg", () => {
  const plan = {
    safe_path: [
      { label: "집기 위", x_mm: 100, y_mm: -200, z_mm: 180, step_index: 0 },
      { label: "우회 경유(접근)", x_mm: 60, y_mm: -140, z_mm: 240, is_detour: true, step_index: 0 },
      { label: "집기(닫기)", x_mm: 100, y_mm: -200, z_mm: 40, gripper_action: "close", step_index: 0 },
      { label: "집기 후 상승", x_mm: 100, y_mm: -200, z_mm: 180, step_index: 0 },
      { label: "놓기 위", x_mm: 300, y_mm: -280, z_mm: 200, step_index: 0 },
      { label: "놓기(열기)", x_mm: 300, y_mm: -280, z_mm: 40, gripper_action: "open", step_index: 0 },
      { label: "놓기 후 상승", x_mm: 300, y_mm: -280, z_mm: 200, step_index: 0 },
    ],
  };

  assert.deepEqual(extractEditableViaPoints(plan, 0), [
    { x_mm: 200, y_mm: -240, z_mm: 190 },
  ]);
});

test("extractEditableViaPoints returns only carry-leg detour points for pick_place", () => {
  const plan = {
    safe_path: [
      { label: "집기 위", x_mm: 100, y_mm: -200, z_mm: 180, step_index: 0 },
      { label: "접근 우회", x_mm: 50, y_mm: -120, z_mm: 250, is_detour: true, step_index: 0 },
      { label: "집기(닫기)", x_mm: 100, y_mm: -200, z_mm: 40, gripper_action: "close", step_index: 0 },
      { label: "집기 후 상승", x_mm: 100, y_mm: -200, z_mm: 180, step_index: 0 },
      { label: "운반 우회 1", x_mm: 180, y_mm: -220, z_mm: 260, is_detour: true, step_index: 0 },
      { label: "운반 우회 2", x_mm: 240, y_mm: -240, z_mm: 240, is_detour: true, step_index: 0 },
      { label: "놓기 위", x_mm: 300, y_mm: -260, z_mm: 180, step_index: 0 },
      { label: "놓기(열기)", x_mm: 300, y_mm: -260, z_mm: 40, gripper_action: "open", step_index: 0 },
      { label: "놓기 후 상승", x_mm: 300, y_mm: -260, z_mm: 180, step_index: 0 },
    ],
  };

  assert.deepEqual(extractEditableViaPoints(plan, 0), [
    { x_mm: 180, y_mm: -220, z_mm: 260 },
    { x_mm: 240, y_mm: -240, z_mm: 240 },
  ]);
});

test("extractEditableViaPoints returns single midpoint on clear pick_place and filters by stepIndex", () => {
  const plan = {
    safe_path: [
      { label: "집기 위", x_mm: 100, y_mm: -200, z_mm: 180, step_index: 0 },
      { label: "집기(닫기)", x_mm: 100, y_mm: -200, z_mm: 40, gripper_action: "close", step_index: 0 },
      { label: "집기 후 상승", x_mm: 100, y_mm: -200, z_mm: 180, step_index: 0 },
      { label: "놓기 위", x_mm: 300, y_mm: -200, z_mm: 180, step_index: 0 },
      { label: "놓기(열기)", x_mm: 300, y_mm: -200, z_mm: 40, gripper_action: "open", step_index: 0 },
      { label: "놓기 후 상승", x_mm: 300, y_mm: -200, z_mm: 180, step_index: 0 },
      { label: "집기 위", x_mm: 200, y_mm: -300, z_mm: 160, step_index: 1 },
      { label: "집기(닫기)", x_mm: 200, y_mm: -300, z_mm: 40, gripper_action: "close", step_index: 1 },
      { label: "집기 후 상승", x_mm: 200, y_mm: -300, z_mm: 160, step_index: 1 },
      { label: "놓기 위", x_mm: 400, y_mm: -340, z_mm: 220, step_index: 1 },
      { label: "놓기(열기)", x_mm: 400, y_mm: -340, z_mm: 40, gripper_action: "open", step_index: 1 },
      { label: "놓기 후 상승", x_mm: 400, y_mm: -340, z_mm: 220, step_index: 1 },
    ],
  };

  assert.deepEqual(extractEditableViaPoints(plan, 0), [
    { x_mm: 200, y_mm: -200, z_mm: 180 },
  ]);
  assert.deepEqual(extractEditableViaPoints(plan, 1), [
    { x_mm: 300, y_mm: -320, z_mm: 190 },
  ]);
  assert.deepEqual(extractEditableViaPoints(plan, 99), []);
});

test("extractEditableViaPoints returns single midpoint on clear 2-point direct_move", () => {
  const plan = {
    safe_path: [
      { label: "현재 위치", x_mm: 120, y_mm: -200, z_mm: 150 },
      { label: "이동 목표", x_mm: 280, y_mm: -320, z_mm: 210 },
    ],
  };

  assert.deepEqual(extractEditableViaPoints(plan), [
    { x_mm: 200, y_mm: -260, z_mm: 180 },
  ]);
});

test("extractEditableViaPoints preserves carry-leg custom vias and direct_move detours", () => {
  const carryViaPlan = {
    safe_path: [
      { label: "집기 위", x_mm: 100, y_mm: -200, z_mm: 180 },
      { label: "집기(닫기)", x_mm: 100, y_mm: -200, z_mm: 40, gripper_action: "close" },
      { label: "집기 후 상승", x_mm: 100, y_mm: -200, z_mm: 180 },
      { label: "경유점 1", x_mm: 190, y_mm: -250, z_mm: 230 },
      { label: "놓기 위", x_mm: 300, y_mm: -200, z_mm: 180 },
      { label: "놓기(열기)", x_mm: 300, y_mm: -200, z_mm: 40, gripper_action: "open" },
      { label: "놓기 후 상승", x_mm: 300, y_mm: -200, z_mm: 180 },
    ],
  };
  assert.deepEqual(extractEditableViaPoints(carryViaPlan), [
    { x_mm: 190, y_mm: -250, z_mm: 230 },
  ]);

  const directDetourPlan = {
    safe_path: [
      { label: "시작", x_mm: 100, y_mm: -200, z_mm: 150 },
      { label: "우회", x_mm: 200, y_mm: -260, z_mm: 250, is_detour: true },
      { label: "도착", x_mm: 300, y_mm: -200, z_mm: 150 },
    ],
  };
  assert.deepEqual(extractEditableViaPoints(directDetourPlan), [
    { x_mm: 200, y_mm: -260, z_mm: 250 },
  ]);
});

test("isPointReachableInMap resolves grid cells and defaults true when map is absent", () => {
  assert.equal(isPointReachableInMap(100, -200, null), true);
  const map = {
    x_min: 0, x_max: 60, y_min: -60, y_max: 0, step_mm: 30, cols: 2, rows: 2,
    // row 0: y in [-60,-30], row 1: y in [-30,0]
    reachable: [1, 0, 0, 1],
  };
  assert.equal(isPointReachableInMap(10, -50, map), true);
  assert.equal(isPointReachableInMap(50, -50, map), false);
  assert.equal(isPointReachableInMap(10, -10, map), false);
  assert.equal(isPointReachableInMap(50, -10, map), true);
  // Clamps out-of-range coordinates to nearest edge cell
  assert.equal(isPointReachableInMap(999, -999, map), false);
});

test("clampObstacleNumericPatch clamps box and cylinder strictly inside workspaceBox", () => {
  const ws = [[0, 450], [-480, -100], [15, 320]];
  const box = {
    id: "obs_1", source: "manual", kind: "box",
    x_mm: 200, y_mm: -250, z_base_mm: 0, width_x_mm: 80, width_y_mm: 80, height_mm: 60, yaw_deg: 0,
  };
  const clamped = clampObstacleNumericPatch(box, { x_mm: 440, y_mm: -50, width_x_mm: 100, height_mm: 999, yaw_deg: 270 }, ws);
  assert.equal(clamped.width_x_mm, 100);
  assert.equal(clamped.height_mm, 350);
  assert.equal(clamped.yaw_deg, 180);
  // Half width_x = 50 -> x_mm <= 400; half width_y = 40 -> y_mm <= -140
  assert.equal(clamped.x_mm, 400);
  assert.equal(clamped.y_mm, -140);

  const cyl = { ...box, kind: "cylinder" };
  const cylClamped = clampObstacleNumericPatch(cyl, { width_x_mm: 120, width_y_mm: 40, x_mm: NaN }, ws);
  assert.equal(cylClamped.width_x_mm, 120);
  assert.equal(cylClamped.width_y_mm, 120);
  assert.equal(cylClamped.x_mm, 200);
});

test("resolveGoDispatch enforces priority order and Korean button labels", () => {
  const base = {
    pausedConfirmToken: null,
    draftPlan: null,
    activeTask: null,
    loopMode: "fixed_sequence",
    macroSteps: [],
    repeatCount: 3,
    repeatInfinite: false,
    autoDest: null,
  };
  assert.deepEqual(resolveGoDispatch(base), { kind: "none", label: "로봇 이동 실행", runnable: false });

  // Priority 1: resume always wins
  const resResume = resolveGoDispatch({
    ...base,
    pausedConfirmToken: "tok_p",
    draftPlan: { ok: true, token: "tok_d", status: "clear" },
    macroSteps: [{ action: "pick_place" }],
  });
  assert.equal(resResume.kind, "resume");
  assert.equal(resResume.runnable, true);
  assert.equal(resResume.label, "새 경로 확정 · 이어가기");

  // Priority 2: explicit draft wins over queued macro steps
  const resDraft = resolveGoDispatch({
    ...base,
    draftPlan: { ok: true, token: "tok_d", status: "clear" },
    activeTask: { action: "home" },
    macroSteps: [{ action: "pick_place" }, { action: "pick_place" }],
  });
  assert.equal(resDraft.kind, "draft");
  assert.equal(resDraft.runnable, true);
  assert.equal(resDraft.label, "홈 자세 이동 실행");

  // Priority 3: auto_remaining when active tab mode is auto_remaining
  const resAuto = resolveGoDispatch({
    ...base,
    loopMode: "auto_remaining",
    autoDest: { x_mm: 200, y_mm: -200 },
    macroSteps: [{ action: "pick_place" }],
  });
  assert.equal(resAuto.kind, "auto_remaining");
  assert.equal(resAuto.runnable, true);
  assert.equal(resAuto.label, "자동 수거 실행");

  // Priority 4: fixed_sequence queue
  const resSeq = resolveGoDispatch({
    ...base,
    macroSteps: [{ action: "pick_place" }, { action: "pick_place" }],
    repeatCount: 3,
  });
  assert.equal(resSeq.kind, "fixed_sequence");
  assert.equal(resSeq.runnable, true);
  assert.equal(resSeq.label, "작업 순서 실행 (2단계 × 3회)");

  const resInf = resolveGoDispatch({
    ...base,
    macroSteps: [{ action: "pick_place" }, { action: "pick_place" }],
    repeatInfinite: true,
  });
  assert.equal(resInf.label, "작업 순서 실행 (2단계 × 무한)");
});

test("shouldStopBeforeAutoExecute gates real mode and unexpected detours", () => {
  assert.equal(shouldStopBeforeAutoExecute({ real: false, plan: { ok: true, status: "clear" } }), false);
  assert.equal(shouldStopBeforeAutoExecute({ real: false, plan: { ok: true, status: "detour_proposed" } }), true);
  assert.equal(shouldStopBeforeAutoExecute({ real: true, plan: { ok: true, status: "clear" } }), true);
  assert.equal(shouldStopBeforeAutoExecute({ real: false, plan: { ok: false, status: "blocked" } }), true);
});

test("canDeleteSelectedObstacleOnKey protects inputs, dialogs, and auto obstacles", () => {
  const manual = { id: "m1", source: "manual" };
  const auto = { id: "a1", source: "auto" };
  assert.equal(canDeleteSelectedObstacleOnKey({ key: "Delete", activeTag: "BODY", isContentEditable: false, hasOpenDialog: false, selectedObstacle: manual }), true);
  assert.equal(canDeleteSelectedObstacleOnKey({ key: "Backspace", activeTag: "BUTTON", isContentEditable: false, hasOpenDialog: false, selectedObstacle: manual }), true);
  assert.equal(canDeleteSelectedObstacleOnKey({ key: "Backspace", activeTag: "INPUT", isContentEditable: false, hasOpenDialog: false, selectedObstacle: manual }), false);
  assert.equal(canDeleteSelectedObstacleOnKey({ key: "Delete", activeTag: "TEXTAREA", isContentEditable: false, hasOpenDialog: false, selectedObstacle: manual }), false);
  assert.equal(canDeleteSelectedObstacleOnKey({ key: "Delete", activeTag: "BODY", isContentEditable: false, hasOpenDialog: true, selectedObstacle: manual }), false);
  assert.equal(canDeleteSelectedObstacleOnKey({ key: "Delete", activeTag: "BODY", isContentEditable: false, hasOpenDialog: false, selectedObstacle: auto }), false);
  assert.equal(canDeleteSelectedObstacleOnKey({ key: "Escape", activeTag: "BODY", isContentEditable: false, hasOpenDialog: false, selectedObstacle: manual }), false);
  assert.equal(canDeleteSelectedObstacleOnKey({ key: "Delete", activeTag: "BODY", operatorHidden: true, selectedObstacle: manual }), false);
  assert.equal(canDeleteSelectedObstacleOnKey({ key: "Backspace", activeTag: "BODY", hasModifier: true, selectedObstacle: manual }), false);
  assert.equal(canDeleteSelectedObstacleOnKey({ key: "Delete", activeTag: "BODY", isComposing: true, selectedObstacle: manual }), false);
});

test("vertical drag maps upward mouse movement to positive height", () => {
  assert.equal(verticalDragDeltaMm(-50, 1, 1), 50);
  assert.ok(verticalDragDeltaMm(20, 1, 0.8) < 0);
  assert.ok(Number.isFinite(verticalDragDeltaMm(-50, 1, 0)));
});

test("canDeleteViaPointOnKey deletes with Delete, Backspace, or Escape only when editing waypoints", () => {
  const base = { activeTag: "BODY", toolMode: "via_point", viaCount: 2 };
  for (const key of ["Delete", "Backspace", "Escape"]) assert.equal(canDeleteViaPointOnKey({ ...base, key }), true);
  assert.equal(canDeleteViaPointOnKey({ ...base, key: "Enter" }), false);
  for (const blocked of [
    { viaCount: 0 }, { activeTag: "INPUT" }, { hasOpenDialog: true }, { operatorHidden: true }, { hasModifier: true },
    { isComposing: true }, { isRepeat: true }, { isDragging: true }, { isRunning: true }, { toolMode: "pick_place" },
  ]) assert.equal(canDeleteViaPointOnKey({ ...base, key: "Escape", ...blocked }), false);
  assert.equal(canDeleteViaPointOnKey({ ...base, key: "Delete", toolMode: "edit" }), true);
  assert.equal(canDeleteViaPointOnKey({ ...base, key: "Delete", toolMode: "edit", selectedObstacle: { id: "m1" } }), false);
});

test("resolveGoDispatch does not fall through from auto_remaining without destination to hidden macroSteps", () => {
  const res = resolveGoDispatch({
    loopMode: "auto_remaining",
    autoDest: null,
    macroSteps: [{ action: "pick_place", object_id: "obj_1" }],
    repeatCount: 2,
  });
  assert.deepEqual(res, { kind: "none", label: "로봇 이동 실행", runnable: false });
});

test("computeIkOverlayMetrics and computeIkOverlayCellRect align non-divisible Y grid cells with isPointReachableInMap", () => {
  assert.equal(typeof sceneHelpers.computeIkOverlayMetrics, "function");
  assert.equal(typeof sceneHelpers.computeIkOverlayCellRect, "function");
  // Default workspace Y [-480, -100] (spanY=380), step=15 -> 26 rows, row 25 covers exact 5mm [-105, -100]
  const map = {
    x_min: 0, x_max: 450, y_min: -480, y_max: -100, step_mm: 15, cols: 30, rows: 26,
    reachable: Array(30 * 26).fill(1),
  };
  const m = sceneHelpers.computeIkOverlayMetrics(map, 16);
  // Canvas aspect matches world aspect (450 / 380) rather than inflated (450 / 390)
  assert.ok(Math.abs((m.width / m.height) - (450 / 380)) < 0.01);

  const row25 = sceneHelpers.computeIkOverlayCellRect(0, 25, map, m);
  const row24 = sceneHelpers.computeIkOverlayCellRect(0, 24, map, m);
  // Row 25 starts at top (y=0) and spans exact 5/380 of canvas height
  assert.ok(Math.abs(row25.y - 0) < 1e-6);
  assert.ok(Math.abs(row25.h - (5 / 380) * m.height) < 1e-6);
  // World y = -110 maps to canvas py = ((-100 - (-110)) / 380) * m.height, which must lie inside row 24, NOT row 25
  const pyMinus110 = ((-100 - (-110)) / 380) * m.height;
  assert.ok(pyMinus110 > row25.y + row25.h);
  assert.ok(pyMinus110 >= row24.y && pyMinus110 <= row24.y + row24.h);
});

test("resolveGripperJawHalfGapMm closes jaws when gripperOpen is false even without a held object", () => {
  assert.equal(typeof sceneHelpers.resolveGripperJawHalfGapMm, "function");
  const g = { open_mm: 72, closed_mm: 14 };
  assert.equal(sceneHelpers.resolveGripperJawHalfGapMm(g, { heldObjectId: null, gripperOpen: true }), 36);
  assert.equal(sceneHelpers.resolveGripperJawHalfGapMm(g, { heldObjectId: null, gripperOpen: false }), 7);
  assert.equal(sceneHelpers.resolveGripperJawHalfGapMm(g, { heldObjectId: "obj_1", heldObjectShortMm: 40, gripperOpen: false }), 20);
  assert.equal(sceneHelpers.resolveGripperJawHalfGapMm(g, { heldObjectId: "obj_1", heldObjectShortMm: 6, gripperOpen: false }), 7);
});

test("createJogAnimController cancels in-flight jog and suppresses stale finalPatch", () => {
  assert.equal(typeof sceneHelpers.createJogAnimController, "function");
  const ctrl = sceneHelpers.createJogAnimController();
  ctrl.start({
    path: [[0, 0, 0, 0, 0, 0], [10, 0, 0, 0, 0, 0]],
    startedMs: 1000,
    durationMs: 200,
    heldId: null,
    finalPatch: { current_joints: [10, 0, 0, 0, 0, 0] },
  });
  assert.equal(ctrl.isActive(), true);
  const mid = ctrl.step(1100);
  assert.equal(mid.active, true);
  assert.equal(mid.done, false);
  assert.ok(mid.joints[0] > 0 && mid.joints[0] < 10);

  // Cancel before completion -> next step must NOT emit done or finalPatch
  ctrl.cancel();
  assert.equal(ctrl.isActive(), false);
  const afterCancel = ctrl.step(1300);
  assert.equal(afterCancel.active, false);
  assert.equal(afterCancel.done, false);
  assert.equal(afterCancel.finalPatch, null);
});

test("resolveJogResponseState preserves real-mode target and hoists blocked collision plan", () => {
  assert.equal(typeof sceneHelpers.resolveJogResponseState, "function");
  const preview = sceneHelpers.resolveJogResponseState({
    ok: true,
    requires_confirm: true,
    target: { x_mm: 210, y_mm: -240, z_mm: 140, rx_deg: 180, ry_deg: 0, rz_deg: 0 },
    plan: { ok: true, status: "clear", token: "tok_1", safe_path: [{ x_mm: 210, y_mm: -240, z_mm: 140 }] },
    current_joints: [1, 2, 3, 4, 5, 6],
    current_flange_pose: [200, -240, 260, 180, 0, 0],
  });
  assert.equal(preview.kind, "preview");
  assert.deepEqual(preview.activeTask, {
    action: "direct_move",
    target: { x_mm: 210, y_mm: -240, z_mm: 140, rx_deg: 180, ry_deg: 0, rz_deg: 0 },
    via_points: [],
  });

  const blocked = sceneHelpers.resolveJogResponseState({
    ok: false,
    requires_confirm: true,
    plan: {
      ok: false,
      status: "blocked",
      collision: true,
      colliding_obstacles: ["obs_1"],
      collision_point: [220, -240, 140],
      reason: "장애물 충돌",
    },
    current_joints: [1, 2, 3, 4, 5, 6],
    current_flange_pose: [200, -240, 260, 180, 0, 0],
    reason: "장애물 충돌",
  });
  assert.equal(blocked.kind, "error");
  assert.equal(blocked.plan.collision, true);
  assert.deepEqual(blocked.plan.colliding_obstacles, ["obs_1"]);
  assert.equal(blocked.statusLabel, "충돌 차단");
  assert.equal(blocked.shouldShowDraft, true);
});

test("a STEP object keeps its size and starts on free floor", () => {
  const ws = [[0, 510], [-510, 0], [15, 320]];
  const step = { kind: "box", model: "0123456789abcdef", width_x_mm: 145.81, width_y_mm: 12.34, height_mm: 146.27, yaw_deg: 0 };
  const other = { x_mm: 255, y_mm: -255, width_x_mm: 60, width_y_mm: 90 };
  const spot = findFreeFloorSpot(step, [other], ws);
  assert.deepEqual([spot.width_x_mm, spot.width_y_mm, spot.height_mm], [145.81, 12.34, 146.27]);
  assert.ok(Math.hypot(spot.x_mm - 255, spot.y_mm + 255) >= Math.hypot(145.81, 12.34) / 2 + Math.hypot(60, 90) / 2);
  assert.equal(resolveActiveZTargetInfo({ toolMode: "edit", selectedObstacleId: "s", obstacles: [{ ...step, id: "s", source: "manual" }] }), null);
});

test("the camera range meets the floor and is cut off when it looks past it", () => {
  const down = cameraRangeEnds([100, -200, 500], [[0.5, 0, -1], [0, 0.4, -1]], 0);
  assert.deepEqual(down, { points: [[350, -200, 0], [100, 0, 0]], onFloor: true });
  const level = cameraRangeEnds([0, 0, 500], [[1, 0, 0], [0, 0, -1]], 0);
  assert.equal(level.onFloor, false);
  assert.deepEqual(level.points, [[1500, 0, 500], [0, 0, 0]]);
});
