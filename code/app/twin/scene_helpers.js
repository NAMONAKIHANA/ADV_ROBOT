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

export function resolveActiveZTargetInfo(ctx) {
  if (!ctx || ctx.isRunning) return null;
  const mode = ctx.toolMode || "pick_place";
  if (mode !== "edit" && mode !== "add_box" && mode !== "add_cylinder") return null;

  const tableZ = Number.isFinite(ctx.tableZ) ? ctx.tableZ : 0;
  const selectedObsId = ctx.selectedObstacleId ?? ctx.selectedId ?? null;
  const obstacles = Array.isArray(ctx.obstacles) ? ctx.obstacles : [];
  const selObs = selectedObsId ? obstacles.find((o) => o && o.id === selectedObsId) : null;
  if (!selObs || selObs.source !== "manual") return null;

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
