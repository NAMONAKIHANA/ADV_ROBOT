// ADV_ROBOT 디지털 트윈 — 순수 계산 헬퍼 (DOM / Three.js 비의존 ES 모듈).
// Node.js 단위 테스트(t06_twin_frontend_helpers.mjs)와 브라우저 3D 씬/기즈모에서 공용으로 사용한다.

const DEFAULT_WS_BOX = [[-500, 500], [-500, 500], [15, 350]];
const CORNER_ANGLE_DEG = 20;

function normalizeZero(v) {
  return v === 0 ? 0 : v;
}

function round1(v) {
  return normalizeZero(Math.round(v * 10) / 10);
}

function clamp(v, lo, hi) {
  return lo > hi ? (lo + hi) * 0.5 : Math.max(lo, Math.min(hi, v));
}

function toFiniteNumber(value) {
  if (value === null || value === undefined || value === "") return NaN;
  const n = Number(value);
  return Number.isFinite(n) ? n : NaN;
}

function getWorkspaceBounds(workspaceBox) {
  const b = Array.isArray(workspaceBox) && workspaceBox.length >= 3 ? workspaceBox : DEFAULT_WS_BOX;
  const x0 = Number(b[0]?.[0] ?? -500);
  const x1 = Number(b[0]?.[1] ?? 500);
  const y0 = Number(b[1]?.[0] ?? -500);
  const y1 = Number(b[1]?.[1] ?? 500);
  const z0 = Number(b[2]?.[0] ?? 15);
  const z1 = Number(b[2]?.[1] ?? 350);
  return {
    x0: Math.min(x0, x1),
    x1: Math.max(x0, x1),
    y0: Math.min(y0, y1),
    y1: Math.max(y0, y1),
    z0: Math.min(z0, z1),
    z1: Math.max(z0, z1),
  };
}

function toXYZ(p) {
  if (Array.isArray(p)) {
    return [Number(p[0] ?? 0), Number(p[1] ?? 0), Number(p[2] ?? 0)];
  }
  if (p && typeof p.x_mm === "number") {
    return [Number(p.x_mm), Number(p.y_mm), Number(p.z_mm)];
  }
  return [Number(p?.x ?? 0), Number(p?.y ?? 0), Number(p?.z ?? 0)];
}

export function computeObjectZBase(obj, floorZ = 0) {
  const baseFloor = Number.isFinite(toFiniteNumber(floorZ)) ? Number(floorZ) : 0;
  if (!obj) return baseFloor;
  const zTop = toFiniteNumber(obj.z_top_mm);
  if (!Number.isFinite(zTop)) return baseFloor;
  const rawH = toFiniteNumber(obj.height_mm);
  const h = Number.isFinite(rawH) && rawH > 0 ? rawH : 0;
  return Math.max(baseFloor, zTop - h);
}

export function snapValueToGrid(val, stepMm = 10) {
  const step = Number.isFinite(stepMm) && stepMm > 0 ? stepMm : 10;
  return normalizeZero(Math.round(Number(val) / step) * step);
}

export function snapAndClampPoint3D(pt, workspaceBox, { snap = false, stepMm = 10 } = {}) {
  const bounds = getWorkspaceBounds(workspaceBox);
  const rawX = Number(pt?.x_mm ?? pt?.x ?? 0);
  const rawY = Number(pt?.y_mm ?? pt?.y ?? 0);
  const rawZ = Number(pt?.z_mm ?? pt?.z ?? 0);

  const sx = snap ? snapValueToGrid(rawX, stepMm) : rawX;
  const sy = snap ? snapValueToGrid(rawY, stepMm) : rawY;
  const sz = snap ? snapValueToGrid(rawZ, stepMm) : rawZ;

  const xMm = round1(clamp(sx, bounds.x0, bounds.x1));
  const yMm = round1(clamp(sy, bounds.y0, bounds.y1));
  const zMm = round1(clamp(sz, bounds.z0, bounds.z1));

  const clampedX = Math.abs(xMm - sx) > 0.05;
  const clampedY = Math.abs(yMm - sy) > 0.05;
  const clampedZ = Math.abs(zMm - sz) > 0.05;

  return {
    x_mm: xMm,
    y_mm: yMm,
    z_mm: zMm,
    clamped: clampedX || clampedY || clampedZ,
    clampedX,
    clampedY,
    clampedZ,
    rawX,
    rawY,
    rawZ,
  };
}

export function cameraRangeEnds(position, rays, floorZ, maxMm = 1500) {
  const ends = rays.map((ray) => {
    const length = Math.hypot(...ray);
    const reach = ray[2] < 0 ? (floorZ - position[2]) / ray[2] : Infinity;
    const onFloor = reach >= 0 && reach * length <= maxMm;
    const t = onFloor ? reach : maxMm / length;
    return { onFloor, point: position.map((v, i) => v + ray[i] * t) };
  });
  return { points: ends.map((e) => e.point), onFloor: ends.every((e) => e.onFloor) };
}

export function verticalDragDeltaMm(dyPx, mmPerPx, horizontalView) {
  return (-dyPx * mmPerPx) / Math.max(0.35, Math.abs(horizontalView));
}

export function resolveActiveZTargetInfo(ctx) {
  if (!ctx || ctx.isRunning) return null;
  const mode = ctx.toolMode || "pick_place";
  if (mode !== "edit" && mode !== "add_box" && mode !== "add_cylinder") return null;

  const tableZ = Number.isFinite(ctx.tableZ) ? ctx.tableZ : 0;
  const selectedObsId = ctx.selectedObstacleId ?? ctx.selectedId ?? null;
  const obstacles = Array.isArray(ctx.obstacles) ? ctx.obstacles : [];
  const selObs = selectedObsId ? obstacles.find((o) => o && o.id === selectedObsId) : null;
  if (!selObs || selObs.source !== "manual" || selObs.model) return null;

  const obsBase = toFiniteNumber(selObs.z_base_mm);
  const zBaseObs = Number.isFinite(obsBase) ? obsBase : tableZ;
  const rawH = toFiniteNumber(selObs.height_mm);
  const h = Number.isFinite(rawH) ? rawH : 60;

  return {
    type: "obstacle",
    obs: selObs,
    x: Number(selObs.x_mm),
    y: Number(selObs.y_mm),
    zTip: zBaseObs + h,
    zBase: tableZ,
    labelText: `높이 ${Math.round(h)} mm`,
  };
}

export function classifyDraftPlanAlert(plan) {
  if (!plan) return "none";
  const hasCollision = plan.collision === true
    || (Array.isArray(plan.colliding_obstacles) && plan.colliding_obstacles.length > 0);
  if (plan.status === "detour_proposed") {
    return hasCollision ? "detour" : "none";
  }
  if (plan.status === "blocked") {
    return hasCollision ? "collision" : "reach_limit";
  }
  if (hasCollision) return "collision";
  return "none";
}

export function computeSegmentArrowSpecs(a, b, spacingMm = 80, minDistMm = 12) {
  const [ax, ay, az] = toXYZ(a);
  const [bx, by, bz] = toXYZ(b);
  const dx = bx - ax;
  const dy = by - ay;
  const dz = bz - az;
  const dist = Math.hypot(dx, dy, dz);
  if (!Number.isFinite(dist) || dist < minDistMm) return [];

  const dir = [dx / dist, dy / dist, dz / dist];
  const spacing = Number.isFinite(spacingMm) && spacingMm > 0 ? spacingMm : 80;
  if (dist < spacing) {
    return [{
      pos: [(ax + bx) * 0.5, (ay + by) * 0.5, (az + bz) * 0.5],
      dir,
    }];
  }

  const count = Math.max(1, Math.floor(dist / spacing));
  const specs = [];
  for (let i = 0; i < count; i += 1) {
    const t = (i + 1) / (count + 1);
    specs.push({
      pos: [ax + dx * t, ay + dy * t, az + dz * t],
      dir,
    });
  }
  return specs;
}

function isCornerWaypoint(safeWps, idx) {
  if (idx <= 0 || idx >= safeWps.length - 1) return false;
  const prev = safeWps[idx - 1];
  const cur = safeWps[idx];
  const next = safeWps[idx + 1];
  const v1x = cur.x_mm - prev.x_mm;
  const v1y = cur.y_mm - prev.y_mm;
  const v1z = cur.z_mm - prev.z_mm;
  const v2x = next.x_mm - cur.x_mm;
  const v2y = next.y_mm - cur.y_mm;
  const v2z = next.z_mm - cur.z_mm;
  const len1 = Math.hypot(v1x, v1y, v1z);
  const len2 = Math.hypot(v2x, v2y, v2z);
  if (len1 < 1e-3 || len2 < 1e-3) return false;
  const cos = clamp((v1x * v2x + v1y * v2y + v1z * v2z) / (len1 * len2), -1, 1);
  const angleDeg = (Math.acos(cos) * 180) / Math.PI;
  return angleDeg >= CORNER_ANGLE_DEG;
}

export function selectSequentialPathBadges(safeWps) {
  if (!Array.isArray(safeWps) || safeWps.length === 0) return [];
  const out = [];

  for (let i = 0; i < safeWps.length; i += 1) {
    const wp = safeWps[i];
    if (!wp) continue;
    const x = Number(wp.x_mm);
    const y = Number(wp.y_mm);
    const z = Number(wp.z_mm);
    const isStart = i === 0;
    const isEnd = i === safeWps.length - 1;
    const isDetour = Boolean(wp.is_detour);
    const isGripper = Boolean(wp.gripper_action);
    const isCorner = isCornerWaypoint(safeWps, i);

    if (!isStart && !isEnd && !isDetour && !isGripper && !isCorner) continue;

    // 꼭짓점만 중복으로 바로 겹치는 경우는 건너뛰되, 시작·끝·우회·그리퍼 점은 유지한다.
    if (!isStart && !isEnd && !isDetour && !isGripper && out.length > 0) {
      const prev = out[out.length - 1];
      const dist = Math.hypot(x - prev.x_mm, y - prev.y_mm, z - prev.z_mm);
      if (dist < 2) continue;
    }

    let stackCount = 0;
    for (const prev of out) {
      const xyDist = Math.hypot(x - prev.x_mm, y - prev.y_mm);
      const zDist = Math.abs(z - prev.z_mm);
      if (xyDist < 30 && zDist < 160) stackCount += 1;
    }

    let badgeOffset = [0, 0, 20];
    if (stackCount > 0) {
      const side = stackCount % 2 === 1 ? 1 : -1;
      const ySign = Math.floor((stackCount - 1) / 2) % 2 === 0 ? -1 : 1;
      badgeOffset = [side * 26, ySign * 14, 12 + (stackCount - 1) * 8];
    }

    out.push({
      seq: out.length + 1,
      index: i,
      x_mm: x,
      y_mm: y,
      z_mm: z,
      badgeOffset,
      isGripper,
      isDetour,
    });
  }

  return out;
}

export function stepJointsLerp(displayQ, targetQ, dtSec, rate = 18) {
  if (!Array.isArray(targetQ) || targetQ.length === 0) {
    return { joints: [], done: true };
  }
  const targetNums = targetQ.map(Number);
  if (!Array.isArray(displayQ) || displayQ.length !== targetNums.length) {
    return { joints: targetNums, done: true };
  }
  const dt = Math.max(0, Number(dtSec) || 0);
  const k = Number.isFinite(rate) && rate > 0 ? rate : 18;
  const alpha = Math.min(1, 1 - Math.exp(-k * dt));
  const next = targetNums.map((tv, i) => {
    const dv = Number(displayQ[i]);
    return dv + (tv - dv) * alpha;
  });
  let maxDiff = 0;
  for (let i = 0; i < next.length; i += 1) {
    const d = Math.abs(targetNums[i] - next[i]);
    if (d > maxDiff) maxDiff = d;
  }
  if (maxDiff < 0.05) {
    return { joints: targetNums, done: true };
  }
  return { joints: next, done: false };
}

export function computeHeldCenterZ(tipZ, objHeight, carryDz = 17) {
  return Number(tipZ) + Number(carryDz) - Number(objHeight) * 0.5;
}

export function isPointReachableInMap(x, y, reachMap) {
  if (!reachMap || !Array.isArray(reachMap.reachable) || !reachMap.reachable.length) return true;
  const cols = Number(reachMap.cols);
  const rows = Number(reachMap.rows);
  const step = Number(reachMap.step_mm);
  const xMin = Number(reachMap.x_min);
  const yMin = Number(reachMap.y_min);
  if (![cols, rows, step, xMin, yMin].every(Number.isFinite) || cols <= 0 || rows <= 0 || step <= 0) {
    return true;
  }
  const c = Math.max(0, Math.min(cols - 1, Math.floor((Number(x) - xMin) / step)));
  const r = Math.max(0, Math.min(rows - 1, Math.floor((Number(y) - yMin) / step)));
  return Number(reachMap.reachable[r * cols + c]) === 1;
}

export function computeIkOverlayMetrics(reachMap, pxPerCell = 16) {
  if (!reachMap || !Array.isArray(reachMap.reachable)) return null;
  const cols = Number(reachMap.cols);
  const rows = Number(reachMap.rows);
  const step = Number(reachMap.step_mm);
  const xMin = Number(reachMap.x_min);
  const xMax = Number(reachMap.x_max);
  const yMin = Number(reachMap.y_min);
  const yMax = Number(reachMap.y_max);
  const spanX = xMax - xMin;
  const spanY = yMax - yMin;
  if (!(spanX > 0 && spanY > 0 && cols > 0 && rows > 0 && step > 0)) return null;
  const px = Math.max(1, Number(pxPerCell) || 16);
  return {
    cols,
    rows,
    step,
    xMin,
    xMax,
    yMin,
    yMax,
    spanX,
    spanY,
    width: Math.max(1, Math.round((spanX / step) * px)),
    height: Math.max(1, Math.round((spanY / step) * px)),
  };
}

export function computeIkOverlayCellRect(col, row, reachMap, metrics = null) {
  const m = metrics || computeIkOverlayMetrics(reachMap);
  if (!m) return null;
  const x0 = m.xMin + col * m.step;
  const x1 = Math.min(m.xMax, x0 + m.step);
  const y0 = m.yMin + row * m.step;
  const y1 = Math.min(m.yMax, y0 + m.step);
  const px0 = ((x0 - m.xMin) / m.spanX) * m.width;
  const px1 = ((x1 - m.xMin) / m.spanX) * m.width;
  const py0 = ((m.yMax - y1) / m.spanY) * m.height;
  const py1 = ((m.yMax - y0) / m.spanY) * m.height;
  return {
    x: px0,
    y: py0,
    w: Math.max(0, px1 - px0),
    h: Math.max(0, py1 - py0),
  };
}

export function resolveGripperJawHalfGapMm(
  gripperShape,
  { heldObjectId = null, heldObjectShortMm = null, gripperOpen = true } = {},
) {
  const openHalf = Number(gripperShape?.open_mm ?? 70) / 2;
  const closedHalf = Number(gripperShape?.closed_mm ?? 10) / 2;
  if (heldObjectId) {
    const objShort = Number(heldObjectShortMm);
    const desired = Number.isFinite(objShort) && objShort > 0 ? objShort / 2 : closedHalf;
    return Math.min(openHalf, Math.max(closedHalf, desired));
  }
  return gripperOpen === false ? closedHalf : openHalf;
}

export function createJogAnimController() {
  let anim = null;
  return {
    start({ path, startedMs = 0, durationMs = 200, heldId = null, finalPatch = null } = {}) {
      if (!Array.isArray(path) || path.length < 2) {
        anim = null;
        return false;
      }
      anim = {
        path: path.map((q) => q.slice(0, 6).map(Number)),
        startedMs: Number(startedMs) || 0,
        durationMs: Math.max(0, Number(durationMs) || 0),
        heldId,
        finalPatch,
      };
      return true;
    },
    cancel() {
      anim = null;
    },
    isActive() {
      return anim !== null;
    },
    step(nowMs) {
      if (!anim) return { active: false, done: false, joints: null, heldId: null, finalPatch: null };
      const elapsed = Math.max(0, Number(nowMs) - anim.startedMs);
      const frac = anim.durationMs > 0 ? Math.min(1, elapsed / anim.durationMs) : 1;
      const eased = 1 - Math.pow(1 - frac, 3);
      const path = anim.path;
      const maxIdx = path.length - 1;
      const fIdx = eased * maxIdx;
      const i0 = Math.min(maxIdx, Math.floor(fIdx));
      const i1 = Math.min(maxIdx, Math.ceil(fIdx));
      const t = fIdx - i0;
      const joints = path[i0].map((v, k) => v + (path[i1][k] - v) * t);
      const heldId = anim.heldId;
      if (frac >= 1) {
        const finalPatch = anim.finalPatch;
        anim = null;
        return { active: false, done: true, joints, heldId, finalPatch };
      }
      return { active: true, done: false, joints, heldId, finalPatch: null };
    },
  };
}

export function resolveJogResponseState(res) {
  if (!res || typeof res !== "object") {
    const reason = "로봇 제어 응답을 받지 못했습니다.";
    return {
      kind: "error",
      plan: { ok: false, status: "blocked", collision: false, colliding_obstacles: [], collision_point: null, reason },
      shouldShowDraft: false,
      statusLabel: "응답 없음",
      reason,
      activeTask: null,
    };
  }
  if (!res.ok) {
    const srcPlan = res.plan && typeof res.plan === "object" ? res.plan : null;
    const collision = Boolean(res.collision || srcPlan?.collision);
    const colliding = Array.isArray(res.colliding_obstacles) && res.colliding_obstacles.length
      ? res.colliding_obstacles
      : (Array.isArray(srcPlan?.colliding_obstacles) ? srcPlan.colliding_obstacles : []);
    const collisionPoint = res.collision_point || srcPlan?.collision_point || null;
    const reason = res.reason || srcPlan?.reason || "이동할 수 없는 자세입니다.";
    const plan = srcPlan
      ? { ...srcPlan, ok: false, collision, colliding_obstacles: colliding, collision_point: collisionPoint, reason }
      : { ok: false, status: "blocked", collision, colliding_obstacles: colliding, collision_point: collisionPoint, reason };
    return {
      kind: "error",
      plan,
      shouldShowDraft: Boolean(srcPlan || collision || collisionPoint),
      statusLabel: collision ? "충돌 차단" : "도달 불가",
      reason,
      activeTask: null,
    };
  }
  if (res.requires_confirm && res.plan) {
    const safePath = Array.isArray(res.plan.safe_path) ? res.plan.safe_path : [];
    const lastWp = safePath.length ? safePath[safePath.length - 1] : null;
    const rawTarget = res.target && typeof res.target === "object" ? res.target : lastWp;
    const target = rawTarget && Number.isFinite(Number(rawTarget.x_mm)) && Number.isFinite(Number(rawTarget.y_mm)) && Number.isFinite(Number(rawTarget.z_mm))
      ? {
          x_mm: Number(rawTarget.x_mm),
          y_mm: Number(rawTarget.y_mm),
          z_mm: Number(rawTarget.z_mm),
          ...(Number.isFinite(Number(rawTarget.rx_deg)) ? { rx_deg: Number(rawTarget.rx_deg) } : {}),
          ...(Number.isFinite(Number(rawTarget.ry_deg)) ? { ry_deg: Number(rawTarget.ry_deg) } : {}),
          ...(Number.isFinite(Number(rawTarget.rz_deg)) ? { rz_deg: Number(rawTarget.rz_deg) } : {}),
        }
      : null;
    return {
      kind: "preview",
      plan: res.plan,
      shouldShowDraft: true,
      statusLabel: "안전 미리보기",
      reason: res.reason || "",
      activeTask: { action: "direct_move", ...(target ? { target } : {}), via_points: [] },
    };
  }
  return {
    kind: "applied",
    plan: null,
    shouldShowDraft: false,
    statusLabel: "조그 이동 완료",
    reason: "",
    activeTask: null,
  };
}

export function findFreeFloorSpot(obs, others, ws, stepMm = 10) {
  const radius = (o) => Math.hypot(Number(o.width_x_mm ?? o.long_mm ?? o.size_mm ?? 60), Number(o.width_y_mm ?? o.short_mm ?? o.width_x_mm ?? o.size_mm ?? 60)) / 2;
  const own = radius(obs);
  const [xMid, yMid] = [(ws[0][0] + ws[0][1]) / 2, (ws[1][0] + ws[1][1]) / 2];
  let best = null;
  for (let x = ws[0][0]; x <= ws[0][1]; x += stepMm) {
    for (let y = ws[1][0]; y <= ws[1][1]; y += stepMm) {
      const spot = clampObstacleNumericPatch(obs, { x_mm: x, y_mm: y }, ws);
      const gap = Math.min(0, ...others.map((o) => Math.hypot(spot.x_mm - o.x_mm, spot.y_mm - o.y_mm) - own - radius(o)));
      const far = Math.hypot(spot.x_mm - xMid, spot.y_mm - yMid);
      if (!best || gap > best.gap || (gap === best.gap && far < best.far)) best = { spot, gap, far };
    }
  }
  return best.spot;
}

export function clampObstacleNumericPatch(obs, patch, workspaceBox) {
  const b = getWorkspaceBounds(workspaceBox);
  const spanX = Math.max(20, b.x1 - b.x0);
  const spanY = Math.max(20, b.y1 - b.y0);
  const kind = obs?.kind === "cylinder" ? "cylinder" : "box";

  const pickNum = (key, fallback) => {
    const raw = patch && Object.prototype.hasOwnProperty.call(patch, key) ? toFiniteNumber(patch[key]) : NaN;
    if (Number.isFinite(raw)) return raw;
    const prev = toFiniteNumber(obs?.[key]);
    return Number.isFinite(prev) ? prev : fallback;
  };

  let wx = clamp(pickNum("width_x_mm", 80), 20, kind === "cylinder" ? Math.min(spanX, spanY) : spanX);
  let wy = kind === "cylinder" ? wx : clamp(pickNum("width_y_mm", 80), 20, spanY);
  let h = Math.round(clamp(pickNum("height_mm", 60), 10, 350));
  if (obs?.model) {
    wx = Number(obs.width_x_mm);
    wy = Number(obs.width_y_mm);
    h = Number(obs.height_mm);
  }
  const yaw = round1(clamp(pickNum("yaw_deg", 0), -180, 180));

  let hx;
  let hy;
  if (kind === "cylinder") {
    hx = wx * 0.5;
    hy = wx * 0.5;
  } else {
    const rad = (yaw * Math.PI) / 180;
    const c = Math.abs(Math.cos(rad));
    const s = Math.abs(Math.sin(rad));
    hx = 0.5 * (wx * c + wy * s);
    hy = 0.5 * (wx * s + wy * c);
  }

  const cx = round1(clamp(pickNum("x_mm", (b.x0 + b.x1) * 0.5), b.x0 + hx, b.x1 - hx));
  const cy = round1(clamp(pickNum("y_mm", (b.y0 + b.y1) * 0.5), b.y0 + hy, b.y1 - hy));

  return {
    ...obs,
    kind,
    x_mm: cx,
    y_mm: cy,
    width_x_mm: obs?.model ? wx : round1(wx),
    width_y_mm: obs?.model ? wy : round1(wy),
    height_mm: h,
    yaw_deg: yaw,
  };
}

export function resolveGoDispatch({
  pausedConfirmToken = null,
  draftPlan = null,
  activeTask = null,
  loopMode = "fixed_sequence",
  macroSteps = [],
  repeatCount = 1,
  repeatInfinite = false,
  autoDest = null,
} = {}) {
  if (pausedConfirmToken) {
    const pausedEditFailed = Boolean(draftPlan && draftPlan.ok === false);
    return {
      kind: "resume",
      label: "새 경로 확정 · 이어가기",
      runnable: !pausedEditFailed,
    };
  }

  if (draftPlan && draftPlan.ok && draftPlan.token && activeTask?.action !== "macro") {
    let label = "로봇 이동 실행 (1회)";
    if (activeTask?.action === "home") label = "홈 자세 이동 실행";
    else if (draftPlan.status === "detour_proposed") label = "우회 경로 확정 · 이동";
    return {
      kind: "draft",
      label,
      runnable: true,
    };
  }

  if (loopMode === "auto_remaining" && autoDest) {
    return {
      kind: "auto_remaining",
      label: "자동 수거 실행",
      runnable: true,
    };
  }

  if (loopMode === "fixed_sequence" && Array.isArray(macroSteps) && macroSteps.length > 0) {
    const repLabel = repeatInfinite ? "무한" : `${Math.max(1, Number(repeatCount) || 1)}회`;
    return {
      kind: "fixed_sequence",
      label: `작업 순서 실행 (${macroSteps.length}단계 × ${repLabel})`,
      runnable: true,
    };
  }

  if (draftPlan && draftPlan.ok && draftPlan.token) {
    return {
      kind: "draft",
      label: draftPlan.status === "detour_proposed" ? "우회 경로 확정 · 이동" : "로봇 이동 실행",
      runnable: true,
    };
  }

  return {
    kind: "none",
    label: "로봇 이동 실행",
    runnable: false,
  };
}

export function shouldStopBeforeAutoExecute({ real = false, plan = null } = {}) {
  if (!plan || !plan.ok) return true;
  if (real) return true;
  if (plan.status === "detour_proposed") return true;
  return false;
}

export function canDeleteViaPointOnKey({
  key = "",
  activeTag = "",
  isContentEditable = false,
  hasOpenDialog = false,
  operatorHidden = false,
  hasModifier = false,
  isComposing = false,
  isRepeat = false,
  isDragging = false,
  isRunning = false,
  toolMode = "",
  viaCount = 0,
  selectedObstacle = null,
} = {}) {
  if (key !== "Delete" && key !== "Backspace" && key !== "Escape") return false;
  if (operatorHidden || hasModifier || isComposing || isRepeat) return false;
  if (hasOpenDialog || isContentEditable || isDragging || isRunning) return false;
  const tag = String(activeTag || "").toUpperCase();
  if (tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT") return false;
  if (viaCount < 1) return false;
  return toolMode === "via_point" || (toolMode === "edit" && !selectedObstacle);
}

export function canDeleteSelectedObstacleOnKey({
  key = "",
  activeTag = "",
  isContentEditable = false,
  hasOpenDialog = false,
  operatorHidden = false,
  hasModifier = false,
  isComposing = false,
  selectedObstacle = null,
} = {}) {
  if (key !== "Delete" && key !== "Backspace") return false;
  if (operatorHidden || hasModifier || isComposing) return false;
  if (hasOpenDialog || isContentEditable) return false;
  const tag = String(activeTag || "").toUpperCase();
  if (tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT") return false;
  if (!selectedObstacle || selectedObstacle.source !== "manual") return false;
  return true;
}
