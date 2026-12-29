// D9 디지털 트윈 — 3D 인터랙션 기즈모 컨트롤러.
// - 레이캐스팅(물체, 장애물 윗면 normal.z > 0.7, 작업대 평면) 및 workspaceBox XY 클램핑(+ 경계 이탈 표시)
// - 호버 시각 효과(물체 강조, 바닥 놓기 레티클, 장애물 위 놓기 강조)
// - 바닥 드래그 장애물 생성(add_box / add_cylinder) + 클릭 시 기본 80×80×60 mm
// - 공용 수직 Z 화살표 기즈모(장애물 높이, 직접 이동 목표 Z, 경유점 Z) + 수직 점선 + 높이 태그
// - 선택된 수동 장애물의 XY 이동 / 모서리 크기 조절 핸들
// - 3D → 2D 플로팅 버튼 앵커 투영(projectToOverlay)
import * as THREE from "three";

const DEFAULT_WS_BOX = [[-500, 500], [-500, 500], [15, 350]];
const DEFAULT_OBS_WX = 80;
const DEFAULT_OBS_WY = 80;
const DEFAULT_OBS_H = 60;
const MIN_OBS_WIDTH_MM = 20;
const OBS_HEIGHT_MIN = 10;
const OBS_HEIGHT_MAX = 350;
const CLICK_TOL_PX = 6;
const DRAG_START_PX = 5;
const DIRECT_GRID_MM = 5;
const DIRECT_GRID_MAJOR_MM = 50;

const GIZMO_COLORS = {
  clamp: "#dc2626",
  pick: "#ea580c",
  floorReticle: "#0f6c80",
  topHighlight: "#eab308",
  direct: "#0284c7",
  gridPoint: "#dc2626",
  via: "#7c3aed",
  zArrow: "#f59e0b",
  zArrowHover: "#fbbf24",
  footprint: "#4f46e5",
  handle: "#f59e0b",
  handleMove: "#4f46e5",
};

function clamp(v, lo, hi) {
  return lo > hi ? (lo + hi) * 0.5 : Math.max(lo, Math.min(hi, v));
}

function round1(v) {
  return Math.round(v * 10) / 10;
}

function makeSpriteTexture(text, color, bg = "rgba(255,255,255,0.92)", borderColor = null) {
  const canvas = document.createElement("canvas");
  const ctx = canvas.getContext("2d");
  const font = '700 38px "Segoe UI", "Malgun Gothic", sans-serif';
  ctx.font = font;
  const padX = 22;
  canvas.width = Math.max(64, Math.ceil(ctx.measureText(text).width) + padX * 2);
  canvas.height = 60;
  drawTagCanvas(canvas, text, color, bg, borderColor);
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  return { canvas, tex };
}

function drawTagCanvas(canvas, text, color, bg = "rgba(255,255,255,0.94)", borderColor = null) {
  const ctx = canvas.getContext("2d");
  const font = '700 36px "Segoe UI", "Malgun Gothic", sans-serif';
  ctx.font = font;
  const padX = 20;
  const needW = Math.max(64, Math.ceil(ctx.measureText(text).width) + padX * 2);
  if (canvas.width !== needW || canvas.height !== 56) {
    canvas.width = needW;
    canvas.height = 56;
    ctx.font = font;
  }
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  const r = 12;
  const w = canvas.width - 4;
  const h = canvas.height - 4;
  ctx.beginPath();
  ctx.roundRect(2, 2, w, h, r);
  ctx.fillStyle = bg;
  ctx.fill();
  if (borderColor) {
    ctx.lineWidth = 4;
    ctx.strokeStyle = borderColor;
    ctx.stroke();
  }
  ctx.fillStyle = color;
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.fillText(text, canvas.width / 2, canvas.height / 2 + 1);
}

function createDynamicTag(text, color, px = 16, bg = "rgba(255,255,255,0.94)", borderColor = null) {
  const { canvas, tex } = makeSpriteTexture(text, color, bg, borderColor);
  const mat = new THREE.SpriteMaterial({
    map: tex,
    depthTest: false,
    transparent: true,
    sizeAttenuation: false,
  });
  const sprite = new THREE.Sprite(mat);
  sprite.renderOrder = 30;
  sprite.userData.labelPx = px;
  sprite.userData.lastText = text;
  sprite.userData.canvas = canvas;
  sprite.userData.color = color;
  sprite.userData.bg = bg;
  sprite.userData.borderColor = borderColor;
  return sprite;
}

function updateDynamicTag(sprite, text, camera, viewportH) {
  const colorChanged = sprite.userData.lastColor !== sprite.userData.color || sprite.userData.lastBorder !== sprite.userData.borderColor;
  if (sprite.userData.lastText !== text || colorChanged) {
    drawTagCanvas(
      sprite.userData.canvas,
      text,
      sprite.userData.color,
      sprite.userData.bg,
      sprite.userData.borderColor,
    );
    const oldTex = sprite.material.map;
    const newTex = new THREE.CanvasTexture(sprite.userData.canvas);
    newTex.colorSpace = THREE.SRGBColorSpace;
    sprite.material.map = newTex;
    sprite.material.needsUpdate = true;
    if (oldTex) oldTex.dispose();
    sprite.userData.lastText = text;
    sprite.userData.lastColor = sprite.userData.color;
    sprite.userData.lastBorder = sprite.userData.borderColor;
  }
  scaleSprite(sprite, camera, viewportH);
}

function scaleSprite(sprite, camera, viewportH) {
  const hPx = Math.max(360, viewportH || 560);
  const px = sprite.userData.labelPx || 16;
  const aspect = sprite.userData.canvas.width / Math.max(1, sprite.userData.canvas.height);
  const height = (px * 2 * Math.tan((camera.fov * Math.PI) / 360)) / hPx;
  sprite.scale.set(height * aspect, height, 1);
}

function disposeTree(obj) {
  if (!obj) return;
  obj.traverse((child) => {
    if (child.geometry) child.geometry.dispose();
    if (child.material) {
      const mats = Array.isArray(child.material) ? child.material : [child.material];
      mats.forEach((m) => {
        if (!m) return;
        ["map", "alphaMap", "bumpMap", "normalMap", "emissiveMap", "roughnessMap", "metalnessMap"].forEach((k) => {
          if (m[k] && typeof m[k].dispose === "function") m[k].dispose();
        });
        m.dispose();
      });
    }
  });
}

function getBoxBounds(workspaceBox) {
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

export function clampXYToWorkspace(x, y, workspaceBox, halfX = 0, halfY = 0) {
  const { x0, x1, y0, y1 } = getBoxBounds(workspaceBox);
  const cx = clamp(x, x0 + halfX, x1 - halfX);
  const cy = clamp(y, y0 + halfY, y1 - halfY);
  const clampedX = Math.abs(cx - x) > 0.05;
  const clampedY = Math.abs(cy - y) > 0.05;
  return {
    x: cx,
    y: cy,
    clamped: clampedX || clampedY,
    clampedX,
    clampedY,
    rawX: x,
    rawY: y,
    edgeX: x < x0 + halfX ? x0 : x > x1 - halfX ? x1 : null,
    edgeY: y < y0 + halfY ? y0 : y > y1 - halfY ? y1 : null,
  };
}

function snapToGrid(value, lo, hi) {
  const first = Math.ceil(lo / DIRECT_GRID_MM) * DIRECT_GRID_MM;
  const last = Math.floor(hi / DIRECT_GRID_MM) * DIRECT_GRID_MM;
  if (first > last) return clamp(value, lo, hi);
  return clamp(Math.round(value / DIRECT_GRID_MM) * DIRECT_GRID_MM, first, last) + 0;
}

export function snapXYToWorkspaceGrid(x, y, workspaceBox) {
  const { x0, x1, y0, y1 } = getBoxBounds(workspaceBox);
  const cl = clampXYToWorkspace(x, y, workspaceBox);
  return { ...cl, x: snapToGrid(cl.x, x0, x1), y: snapToGrid(cl.y, y0, y1) };
}

function directGridZ(workspaceBox, tableZ) {
  return Math.max(getBoxBounds(workspaceBox).z0, tableZ + 1);
}

function buildDirectGrid(workspaceBox, z) {
  const { x0, x1, y0, y1 } = getBoxBounds(workspaceBox);
  const minor = [];
  const major = [];
  const addLines = (lo, hi, push) => {
    for (let i = Math.ceil(lo / DIRECT_GRID_MM); i * DIRECT_GRID_MM <= hi; i += 1) {
      const at = i * DIRECT_GRID_MM;
      push(at % DIRECT_GRID_MAJOR_MM === 0 ? major : minor, at);
    }
  };
  addLines(x0, x1, (out, x) => out.push(x, y0, 0, x, y1, 0));
  addLines(y0, y1, (out, y) => out.push(x0, y, 0, x1, y, 0));

  const group = new THREE.Group();
  group.position.z = z;
  const fill = new THREE.Mesh(
    new THREE.PlaneGeometry(x1 - x0, y1 - y0),
    new THREE.MeshBasicMaterial({
      color: GIZMO_COLORS.direct, transparent: true, opacity: 0.08, side: THREE.DoubleSide, depthWrite: false,
    }),
  );
  fill.position.set((x0 + x1) * 0.5, (y0 + y1) * 0.5, -0.3);
  group.add(fill);
  [[minor, 0.22], [major, 0.65]].forEach(([points, opacity]) => {
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.Float32BufferAttribute(points, 3));
    group.add(new THREE.LineSegments(
      geometry,
      new THREE.LineBasicMaterial({ color: GIZMO_COLORS.direct, transparent: true, opacity, depthWrite: false }),
    ));
  });
  return group;
}

function obstacleHalfExtentsXY(wx, wy, yawDeg, kind) {
  if (kind === "cylinder") {
    const r = Math.max(0, wx * 0.5);
    return { hx: r, hy: r };
  }
  const rad = ((yawDeg || 0) * Math.PI) / 180;
  const c = Math.abs(Math.cos(rad));
  const s = Math.abs(Math.sin(rad));
  return {
    hx: 0.5 * (wx * c + wy * s),
    hy: 0.5 * (wx * s + wy * c),
  };
}

function clampObstacleToWorkspace(obs, workspaceBox) {
  const b = getBoxBounds(workspaceBox);
  const spanX = Math.max(10, b.x1 - b.x0);
  const spanY = Math.max(10, b.y1 - b.y0);
  const kind = obs.kind === "cylinder" ? "cylinder" : "box";
  let wx = clamp(Number(obs.width_x_mm ?? DEFAULT_OBS_WX), MIN_OBS_WIDTH_MM, Math.max(MIN_OBS_WIDTH_MM, Math.min(spanX, kind === "cylinder" ? spanY : spanX)));
  let wy = kind === "cylinder" ? wx : clamp(Number(obs.width_y_mm ?? DEFAULT_OBS_WY), MIN_OBS_WIDTH_MM, Math.max(MIN_OBS_WIDTH_MM, spanY));
  if (kind === "cylinder") {
    const maxD = Math.min(spanX, spanY);
    wx = Math.min(wx, maxD);
    wy = wx;
  }
  const { hx, hy } = obstacleHalfExtentsXY(wx, wy, obs.yaw_deg || 0, kind);
  const res = clampXYToWorkspace(Number(obs.x_mm), Number(obs.y_mm), workspaceBox, hx, hy);
  const h = Math.round(clamp(Number(obs.height_mm ?? DEFAULT_OBS_H), OBS_HEIGHT_MIN, OBS_HEIGHT_MAX));
  return {
    obs: {
      ...obs,
      kind,
      x_mm: round1(res.x),
      y_mm: round1(res.y),
      width_x_mm: round1(wx),
      width_y_mm: round1(wy),
      height_mm: h,
    },
    clampInfo: res,
  };
}

function buildRingLine(radius, color, segments = 48, z = 0) {
  const pts = [];
  for (let i = 0; i <= segments; i += 1) {
    const a = (i / segments) * Math.PI * 2;
    pts.push(new THREE.Vector3(Math.cos(a) * radius, Math.sin(a) * radius, z));
  }
  const g = new THREE.BufferGeometry().setFromPoints(pts);
  return new THREE.Line(g, new THREE.LineBasicMaterial({ color, depthTest: false, transparent: true, opacity: 0.95 }));
}

function buildRectLoop(wx, wy, color, z = 0, dashed = false) {
  const hx = wx * 0.5;
  const hy = wy * 0.5;
  const pts = [
    new THREE.Vector3(-hx, -hy, z),
    new THREE.Vector3(hx, -hy, z),
    new THREE.Vector3(hx, hy, z),
    new THREE.Vector3(-hx, hy, z),
    new THREE.Vector3(-hx, -hy, z),
  ];
  const g = new THREE.BufferGeometry().setFromPoints(pts);
  const mat = dashed
    ? new THREE.LineDashedMaterial({ color, dashSize: 10, gapSize: 6, depthTest: false, transparent: true, opacity: 0.95 })
    : new THREE.LineBasicMaterial({ color, depthTest: false, transparent: true, opacity: 0.95 });
  const l = new THREE.Line(g, mat);
  if (dashed) l.computeLineDistances();
  return l;
}

function buildGridDot(radius) {
  const dot = new THREE.Mesh(
    new THREE.SphereGeometry(radius, 16, 12),
    new THREE.MeshBasicMaterial({ color: GIZMO_COLORS.gridPoint, depthTest: false, transparent: true }),
  );
  dot.renderOrder = 30;
  dot.visible = false;
  return dot;
}

export function createGizmoController({
  scene,
  camera,
  domElement,
  controls,
  getContext,
  callbacks = {},
}) {
  const root = new THREE.Group();
  root.name = "gizmoRoot";
  scene.add(root);

  let directGrid = null;
  let directGridKey = "";
  const gridHoverDot = buildGridDot(4.5);
  const gridSelectedDot = buildGridDot(5);
  root.add(gridHoverDot, gridSelectedDot);

  const raycaster = new THREE.Raycaster();
  const pointerNdc = new THREE.Vector2();
  const tablePlane = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
  const verticalPlane = new THREE.Plane();
  const hitVec = new THREE.Vector3();
  const normalMat = new THREE.Matrix3();
  const worldNormal = new THREE.Vector3();
  const projVec = new THREE.Vector3();

  // ---- 경계 이탈 빨간 표시 ----
  const clampGroup = new THREE.Group();
  clampGroup.visible = false;
  const clampDot = new THREE.Mesh(
    new THREE.SphereGeometry(7, 16, 12),
    new THREE.MeshBasicMaterial({ color: GIZMO_COLORS.clamp, depthTest: false }),
  );
  clampDot.renderOrder = 25;
  const clampRing = buildRingLine(18, GIZMO_COLORS.clamp, 32, 0);
  clampRing.renderOrder = 25;
  const clampRayGeo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
  const clampRay = new THREE.Line(
    clampRayGeo,
    new THREE.LineBasicMaterial({ color: GIZMO_COLORS.clamp, depthTest: false, transparent: true, opacity: 0.9 }),
  );
  clampRay.renderOrder = 25;
  const clampTag = createDynamicTag("작업 범위 한계", GIZMO_COLORS.clamp, 14, "rgba(254,242,242,0.95)", GIZMO_COLORS.clamp);
  clampGroup.add(clampDot, clampRing, clampRay, clampTag);
  root.add(clampGroup);

  // ---- 호버 시각 효과 ----
  const hoverGroup = new THREE.Group();
  root.add(hoverGroup);

  const pickHoverGroup = new THREE.Group();
  pickHoverGroup.visible = false;
  const pickHoverRing = buildRingLine(28, GIZMO_COLORS.pick, 40, 2);
  pickHoverRing.renderOrder = 18;
  const pickHoverBox = new THREE.LineSegments(
    new THREE.EdgesGeometry(new THREE.BoxGeometry(1, 1, 1)),
    new THREE.LineBasicMaterial({ color: GIZMO_COLORS.pick, depthTest: false, transparent: true, opacity: 0.95 }),
  );
  pickHoverBox.renderOrder = 18;
  const pickHoverTag = createDynamicTag("클릭해 선택", GIZMO_COLORS.pick, 13, "rgba(255,247,237,0.95)", GIZMO_COLORS.pick);
  pickHoverGroup.add(pickHoverRing, pickHoverBox, pickHoverTag);
  hoverGroup.add(pickHoverGroup);

  const floorReticle = new THREE.Group();
  floorReticle.visible = false;
  const floorOuter = buildRingLine(26, GIZMO_COLORS.floorReticle, 40, 2);
  const floorInner = new THREE.Mesh(
    new THREE.CircleGeometry(6, 20),
    new THREE.MeshBasicMaterial({ color: GIZMO_COLORS.floorReticle, transparent: true, opacity: 0.85, side: THREE.DoubleSide, depthTest: false }),
  );
  floorInner.position.z = 2;
  const floorCrossGeo = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(-34, 0, 2), new THREE.Vector3(34, 0, 2),
    new THREE.Vector3(0, -34, 2), new THREE.Vector3(0, 34, 2),
  ]);
  const floorCross = new THREE.LineSegments(floorCrossGeo, new THREE.LineBasicMaterial({ color: GIZMO_COLORS.floorReticle, depthTest: false }));
  const floorTag = createDynamicTag("바닥에 놓기", GIZMO_COLORS.floorReticle, 14, "rgba(236,253,245,0.95)", GIZMO_COLORS.floorReticle);
  floorTag.position.set(0, 0, 32);
  floorReticle.add(floorOuter, floorInner, floorCross, floorTag);
  hoverGroup.add(floorReticle);

  const topHighlight = new THREE.Group();
  topHighlight.visible = false;
  const topRectFill = new THREE.Mesh(
    new THREE.PlaneGeometry(1, 1),
    new THREE.MeshBasicMaterial({ color: GIZMO_COLORS.topHighlight, transparent: true, opacity: 0.28, side: THREE.DoubleSide, depthTest: false }),
  );
  const topRectBorder = buildRectLoop(1, 1, GIZMO_COLORS.topHighlight, 0.5, false);
  const topDiscFill = new THREE.Mesh(
    new THREE.CircleGeometry(0.5, 40),
    new THREE.MeshBasicMaterial({ color: GIZMO_COLORS.topHighlight, transparent: true, opacity: 0.28, side: THREE.DoubleSide, depthTest: false }),
  );
  const topDiscBorder = buildRingLine(0.5, GIZMO_COLORS.topHighlight, 40, 0.5);
  const topSpotDot = new THREE.Mesh(
    new THREE.CircleGeometry(7, 20),
    new THREE.MeshBasicMaterial({ color: "#b45309", side: THREE.DoubleSide, depthTest: false }),
  );
  const topTag = createDynamicTag("장애물 위에 놓기", "#92400e", 14, "rgba(254,249,195,0.96)", GIZMO_COLORS.topHighlight);
  topHighlight.add(topRectFill, topRectBorder, topDiscFill, topDiscBorder, topSpotDot, topTag);
  hoverGroup.add(topHighlight);

  // ---- 바닥 드래그 미리보기 ----
  const footprintGroup = new THREE.Group();
  footprintGroup.visible = false;
  const fpBoxGeo = new THREE.BoxGeometry(1, 1, 1);
  const fpCylGeo = new THREE.CylinderGeometry(0.5, 0.5, 1, 32).rotateX(Math.PI / 2);
  const fpMat = new THREE.MeshStandardMaterial({ color: GIZMO_COLORS.footprint, transparent: true, opacity: 0.35, depthWrite: false, roughness: 0.5 });
  const fpBoxMesh = new THREE.Mesh(fpBoxGeo, fpMat);
  const fpCylMesh = new THREE.Mesh(fpCylGeo, fpMat);
  const fpRectLine = buildRectLoop(1, 1, GIZMO_COLORS.footprint, 2, true);
  const fpRingLine = buildRingLine(0.5, GIZMO_COLORS.footprint, 40, 2);
  const fpTag = createDynamicTag("80 × 80 mm", "#312e81", 14, "rgba(238,242,255,0.96)", GIZMO_COLORS.footprint);
  footprintGroup.add(fpBoxMesh, fpCylMesh, fpRectLine, fpRingLine, fpTag);
  root.add(footprintGroup);

  // ---- 공용 수직 Z 화살표 기즈모 ----
  const zArrowGroup = new THREE.Group();
  zArrowGroup.visible = false;
  const zShaftMat = new THREE.MeshStandardMaterial({ color: GIZMO_COLORS.zArrow, emissive: "#b45309", emissiveIntensity: 0.35, roughness: 0.35, depthTest: false });
  const zShaft = new THREE.Mesh(new THREE.CylinderGeometry(4.5, 4.5, 56, 16).rotateX(Math.PI / 2), zShaftMat);
  zShaft.position.z = 28;
  zShaft.renderOrder = 22;
  const zCone = new THREE.Mesh(new THREE.ConeGeometry(12.5, 24, 20).rotateX(Math.PI / 2), zShaftMat);
  zCone.position.z = 66;
  zCone.renderOrder = 22;
  const zBaseRing = buildRingLine(14, GIZMO_COLORS.zArrow, 28, 0);
  zBaseRing.renderOrder = 21;
  // Raycaster는 visible=false를 건너뛰므로 opacity:0 + depthWrite:false 히트 메쉬를 사용한다.
  const zHitMesh = new THREE.Mesh(
    new THREE.CylinderGeometry(24, 24, 108, 12).rotateX(Math.PI / 2),
    new THREE.MeshBasicMaterial({ transparent: true, opacity: 0, depthWrite: false, depthTest: false }),
  );
  zHitMesh.position.z = 42;
  zHitMesh.userData.gizmoHandle = "z_arrow";

  const zDropGeo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(0, 0, -10)]);
  const zDropLine = new THREE.Line(
    zDropGeo,
    new THREE.LineDashedMaterial({ color: GIZMO_COLORS.zArrow, dashSize: 9, gapSize: 7, depthTest: false, transparent: true, opacity: 0.9 }),
  );
  zDropLine.renderOrder = 20;
  const zFloorDot = new THREE.Mesh(
    new THREE.CircleGeometry(6, 16),
    new THREE.MeshBasicMaterial({ color: GIZMO_COLORS.zArrow, side: THREE.DoubleSide, depthTest: false }),
  );
  zFloorDot.renderOrder = 20;
  const zTag = createDynamicTag("높이 60 mm", "#78350f", 15, "rgba(255,251,235,0.96)", GIZMO_COLORS.zArrow);
  zArrowGroup.add(zShaft, zCone, zBaseRing, zHitMesh, zDropLine, zFloorDot, zTag);
  root.add(zArrowGroup);

  // ---- 선택된 수동 장애물의 XY 이동 / 모서리 크기 조절 핸들 ----
  const obsHandlesGroup = new THREE.Group();
  obsHandlesGroup.visible = false;
  const obsOutlineBox = new THREE.LineSegments(
    new THREE.EdgesGeometry(new THREE.BoxGeometry(1, 1, 1)),
    new THREE.LineBasicMaterial({ color: GIZMO_COLORS.handle, depthTest: false, transparent: true, opacity: 0.95 }),
  );
  obsOutlineBox.renderOrder = 19;
  const obsMoveHit = new THREE.Mesh(
    new THREE.CylinderGeometry(24, 24, 14, 20).rotateX(Math.PI / 2),
    new THREE.MeshBasicMaterial({ transparent: true, opacity: 0, depthWrite: false, depthTest: false }),
  );
  obsMoveHit.userData.gizmoHandle = "obs_move";
  const obsMoveRing = buildRingLine(18, GIZMO_COLORS.handleMove, 32, 0);
  obsMoveRing.renderOrder = 21;
  const obsMoveCross = new THREE.LineSegments(
    new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(-12, 0, 0), new THREE.Vector3(12, 0, 0),
      new THREE.Vector3(0, -12, 0), new THREE.Vector3(0, 12, 0),
    ]),
    new THREE.LineBasicMaterial({ color: GIZMO_COLORS.handleMove, depthTest: false }),
  );
  obsMoveCross.renderOrder = 21;
  const cornerHandles = [];
  const cornerGeo = new THREE.BoxGeometry(13, 13, 13);
  const cornerHitGeo = new THREE.SphereGeometry(20, 10, 8);
  const cornerMat = new THREE.MeshBasicMaterial({ color: GIZMO_COLORS.handle, depthTest: false });
  const cornerHitMat = new THREE.MeshBasicMaterial({ transparent: true, opacity: 0, depthWrite: false, depthTest: false });
  for (let i = 0; i < 4; i += 1) {
    const holder = new THREE.Group();
    const vis = new THREE.Mesh(cornerGeo, cornerMat);
    vis.renderOrder = 23;
    const hit = new THREE.Mesh(cornerHitGeo, cornerHitMat);
    hit.userData.gizmoHandle = "obs_resize";
    hit.userData.cornerIndex = i;
    holder.add(vis, hit);
    cornerHandles.push({ holder, hit });
    obsHandlesGroup.add(holder);
  }
  obsHandlesGroup.add(obsOutlineBox, obsMoveHit, obsMoveRing, obsMoveCross);
  root.add(obsHandlesGroup);

  // ---- 상태 ----
  let zTarget = null; // { type: "obstacle"|"direct"|"via", id?, viaIndex?, x, y, zTop, zBase, labelText }
  let activeDrag = null;
  let downInfo = null;
  let hoverDirty = false;
  let cachedViewportH = 560;
  let nextManualCounter = 1;

  function reqRender() {
    if (typeof callbacks.onRender === "function") callbacks.onRender();
  }

  function ctx() {
    return (typeof getContext === "function" ? getContext() : null) || {};
  }

  function getViewportH() {
    cachedViewportH = Math.max(360, domElement.clientHeight || 560);
    return cachedViewportH;
  }

  function setPointerFromEvent(ev) {
    const rect = domElement.getBoundingClientRect();
    if (!rect.width || !rect.height) return false;
    pointerNdc.x = ((ev.clientX - rect.left) / rect.width) * 2 - 1;
    pointerNdc.y = -((ev.clientY - rect.top) / rect.height) * 2 + 1;
    raycaster.setFromCamera(pointerNdc, camera);
    return true;
  }

  function intersectTable(z) {
    tablePlane.set(new THREE.Vector3(0, 0, 1), -z);
    const out = raycaster.ray.intersectPlane(tablePlane, hitVec);
    return out ? out.clone() : null;
  }

  function intersectVerticalPlaneThrough(anchor) {
    const dir = new THREE.Vector3().subVectors(camera.position, anchor);
    dir.z = 0;
    if (dir.lengthSq() < 1e-6) dir.set(0, -1, 0);
    dir.normalize();
    verticalPlane.setFromNormalAndCoplanarPoint(dir, anchor);
    const out = raycaster.ray.intersectPlane(verticalPlane, hitVec);
    return out ? out.clone() : null;
  }

  function detectObstacleTop(obstacleMeshes) {
    if (!Array.isArray(obstacleMeshes) || !obstacleMeshes.length) return null;
    const hits = raycaster.intersectObjects(obstacleMeshes, false);
    for (const hit of hits) {
      const obs = hit.object?.userData?.obstacle;
      if (!obs || obs.enabled === false) continue;
      if (!hit.face) continue;
      normalMat.getNormalMatrix(hit.object.matrixWorld);
      worldNormal.copy(hit.face.normal).applyMatrix3(normalMat).normalize();
      if (worldNormal.z > 0.7) {
        return {
          obs,
          point: hit.point.clone(),
          zTop: Number(obs.z_base_mm ?? 0) + Number(obs.height_mm ?? 60),
        };
      }
    }
    return null;
  }

  function findHitPickObject(objectMeshes) {
    if (!Array.isArray(objectMeshes) || !objectMeshes.length) return null;
    const hits = raycaster.intersectObjects(objectMeshes, false);
    for (const hit of hits) {
      const obj = hit.object?.userData?.pickObject;
      if (obj) return { obj, mesh: hit.object, point: hit.point.clone() };
    }
    return null;
  }

  function findHitObstacle(obstacleMeshes) {
    if (!Array.isArray(obstacleMeshes) || !obstacleMeshes.length) return null;
    const hits = raycaster.intersectObjects(obstacleMeshes, false);
    for (const hit of hits) {
      const obs = hit.object?.userData?.obstacle;
      if (obs && obs.enabled !== false) return { obs, mesh: hit.object, point: hit.point.clone() };
    }
    return null;
  }

  function findHitVia(viaPointMeshes) {
    if (!Array.isArray(viaPointMeshes) || !viaPointMeshes.length) return null;
    const hits = raycaster.intersectObjects(viaPointMeshes, false);
    for (const hit of hits) {
      const idx = hit.object?.userData?.viaIndex;
      if (typeof idx === "number") return { idx, mesh: hit.object, point: hit.point.clone() };
    }
    return null;
  }

  function showClampIndicator(clampInfo, z) {
    if (!clampInfo || !clampInfo.clamped) {
      clampGroup.visible = false;
      return;
    }
    clampGroup.visible = true;
    clampDot.position.set(clampInfo.x, clampInfo.y, z + 3);
    clampRing.position.set(clampInfo.x, clampInfo.y, z + 2);
    const dx = clampInfo.rawX - clampInfo.x;
    const dy = clampInfo.rawY - clampInfo.y;
    const len = Math.hypot(dx, dy);
    const visLen = Math.min(70, Math.max(24, len));
    const ux = len > 1e-4 ? dx / len : 0;
    const uy = len > 1e-4 ? dy / len : 0;
    const posAttr = clampRay.geometry.getAttribute("position");
    posAttr.setXYZ(0, clampInfo.x, clampInfo.y, z + 3);
    posAttr.setXYZ(1, clampInfo.x + ux * visLen, clampInfo.y + uy * visLen, z + 3);
    posAttr.needsUpdate = true;
    clampTag.position.set(clampInfo.x, clampInfo.y, z + 36);
    scaleSprite(clampTag, camera, getViewportH());
  }

  function syncDirectGrid(c) {
    const show = c.toolMode === "direct_move" && Array.isArray(c.workspaceBox);
    if (!show) {
      if (directGrid) directGrid.visible = false;
      gridHoverDot.visible = false;
      gridSelectedDot.visible = false;
      return;
    }
    const z = directGridZ(c.workspaceBox, Number.isFinite(c.tableZ) ? c.tableZ : 0);
    const key = JSON.stringify([c.workspaceBox, z]);
    if (key !== directGridKey) {
      if (directGrid) {
        root.remove(directGrid);
        disposeTree(directGrid);
      }
      directGrid = buildDirectGrid(c.workspaceBox, z);
      directGridKey = key;
      root.add(directGrid);
    }
    directGrid.visible = true;
    gridSelectedDot.visible = Boolean(c.directTarget);
    if (c.directTarget) gridSelectedDot.position.set(c.directTarget.x_mm, c.directTarget.y_mm, z);
  }

  function hideHoverVisuals() {
    gridHoverDot.visible = false;
    pickHoverGroup.visible = false;
    floorReticle.visible = false;
    topHighlight.visible = false;
    clampGroup.visible = false;
    if (hoverDirty) {
      hoverDirty = false;
      reqRender();
    }
  }

  function showZArrowAt(x, y, zTip, zBase, labelText, hovered = false) {
    zArrowGroup.visible = true;
    zArrowGroup.position.set(x, y, zTip);
    zShaftMat.color.set(hovered ? GIZMO_COLORS.zArrowHover : GIZMO_COLORS.zArrow);
    zShaftMat.emissiveIntensity = hovered ? 0.65 : 0.32;
    const dropLen = zBase - zTip;
    const posAttr = zDropLine.geometry.getAttribute("position");
    posAttr.setXYZ(0, 0, 0, 0);
    posAttr.setXYZ(1, 0, 0, dropLen);
    posAttr.needsUpdate = true;
    zDropLine.computeLineDistances();
    zFloorDot.position.set(0, 0, dropLen + 1.5);
    zFloorDot.visible = Math.abs(dropLen) > 4;
    zDropLine.visible = Math.abs(dropLen) > 4;
    zTag.position.set(0, 0, 102);
    updateDynamicTag(zTag, labelText, camera, getViewportH());
  }

  function showObstacleHandles(obs) {
    if (!obs || obs.source !== "manual") {
      obsHandlesGroup.visible = false;
      return;
    }
    const wx = Number(obs.width_x_mm || DEFAULT_OBS_WX);
    const wy = obs.kind === "cylinder" ? wx : Number(obs.width_y_mm || DEFAULT_OBS_WY);
    const h = Number(obs.height_mm || DEFAULT_OBS_H);
    const zb = Number(obs.z_base_mm || 0);
    const yawRad = ((Number(obs.yaw_deg || 0)) * Math.PI) / 180;

    obsHandlesGroup.visible = true;
    obsHandlesGroup.position.set(Number(obs.x_mm), Number(obs.y_mm), zb);
    obsHandlesGroup.rotation.set(0, 0, yawRad);

    obsOutlineBox.scale.set(wx + 4, wy + 4, h + 2);
    obsOutlineBox.position.set(0, 0, h * 0.5);

    const handleZ = Math.max(4, h * 0.5);
    obsMoveHit.position.set(0, 0, handleZ);
    obsMoveRing.position.set(0, 0, h + 2);
    obsMoveCross.position.set(0, 0, h + 2);

    const isCyl = obs.kind === "cylinder";
    const r = wx * 0.5;
    const pts = isCyl
      ? [[r, 0], [0, r], [-r, 0], [0, -r]]
      : [[-wx * 0.5, -wy * 0.5], [wx * 0.5, -wy * 0.5], [wx * 0.5, wy * 0.5], [-wx * 0.5, wy * 0.5]];
    cornerHandles.forEach(({ holder }, idx) => {
      holder.position.set(pts[idx][0], pts[idx][1], 8);
    });
  }

  function showFootprintPreview(obs, zBase) {
    if (!obs) {
      footprintGroup.visible = false;
      return;
    }
    const isCyl = obs.kind === "cylinder";
    const wx = Number(obs.width_x_mm || DEFAULT_OBS_WX);
    const wy = isCyl ? wx : Number(obs.width_y_mm || DEFAULT_OBS_WY);
    const h = Number(obs.height_mm || DEFAULT_OBS_H);
    footprintGroup.visible = true;
    footprintGroup.position.set(obs.x_mm, obs.y_mm, zBase);
    fpBoxMesh.visible = !isCyl;
    fpRectLine.visible = !isCyl;
    fpCylMesh.visible = isCyl;
    fpRingLine.visible = isCyl;
    if (isCyl) {
      fpCylMesh.scale.set(wx, wy, h);
      fpCylMesh.position.set(0, 0, h * 0.5);
      fpRingLine.scale.set(wx, wy, 1);
    } else {
      fpBoxMesh.scale.set(wx, wy, h);
      fpBoxMesh.position.set(0, 0, h * 0.5);
      fpRectLine.scale.set(wx, wy, 1);
    }
    const text = isCyl ? `Ø${Math.round(wx)} mm` : `${Math.round(wx)} × ${Math.round(wy)} mm`;
    fpTag.position.set(0, 0, h + 30);
    updateDynamicTag(fpTag, text, camera, getViewportH());
  }

  function resolveActiveZTarget(c) {
    const mode = c.toolMode || "pick_place";
    const tableZ = Number.isFinite(c.tableZ) ? c.tableZ : 0;
    const selectedObsId = c.selectedObstacleId ?? c.selectedId ?? null;
    const obstacles = Array.isArray(c.obstacles) ? c.obstacles : [];
    const selObs = selectedObsId ? obstacles.find((o) => o.id === selectedObsId) : null;
    const viaPoints = Array.isArray(c.viaPoints) ? c.viaPoints : [];
    const activeViaIdx = typeof c.selectedViaIndex === "number" && viaPoints[c.selectedViaIndex]
      ? c.selectedViaIndex
      : viaPoints.length - 1;
    const direct = c.directTarget || null;

    if (mode === "edit") {
      if (selObs && selObs.source === "manual" && !c.isRunning) {
        return {
          type: "obstacle",
          obs: selObs,
          x: selObs.x_mm,
          y: selObs.y_mm,
          zTip: selObs.z_base_mm + selObs.height_mm,
          zBase: tableZ,
          labelText: `높이 ${Math.round(selObs.height_mm)} mm`,
        };
      }
      if (activeViaIdx >= 0 && viaPoints[activeViaIdx]) {
        const vp = viaPoints[activeViaIdx];
        return {
          type: "via",
          viaIndex: activeViaIdx,
          pos: vp,
          x: vp.x_mm,
          y: vp.y_mm,
          zTip: vp.z_mm,
          zBase: tableZ,
          labelText: `경유 ${activeViaIdx + 1} · Z ${Math.round(vp.z_mm)} mm`,
        };
      }
      if (direct) {
        return {
          type: "direct",
          pos: direct,
          x: direct.x_mm,
          y: direct.y_mm,
          zTip: direct.z_mm,
          zBase: tableZ,
          labelText: `Z ${Math.round(direct.z_mm)} mm`,
        };
      }
      return null;
    }

    if ((mode === "add_box" || mode === "add_cylinder") && selObs && selObs.source === "manual" && !c.isRunning) {
      return {
        type: "obstacle",
        obs: selObs,
        x: selObs.x_mm,
        y: selObs.y_mm,
        zTip: selObs.z_base_mm + selObs.height_mm,
        zBase: tableZ,
        labelText: `높이 ${Math.round(selObs.height_mm)} mm`,
      };
    }

    if (mode === "via_point" && activeViaIdx >= 0 && viaPoints[activeViaIdx]) {
      const vp = viaPoints[activeViaIdx];
      return {
        type: "via",
        viaIndex: activeViaIdx,
        pos: vp,
        x: vp.x_mm,
        y: vp.y_mm,
        zTip: vp.z_mm,
        zBase: tableZ,
        labelText: `경유 ${activeViaIdx + 1} · Z ${Math.round(vp.z_mm)} mm`,
      };
    }

    if (mode === "direct_move" && direct) {
      return {
        type: "direct",
        pos: direct,
        x: direct.x_mm,
        y: direct.y_mm,
        zTip: direct.z_mm,
        zBase: tableZ,
        labelText: `Z ${Math.round(direct.z_mm)} mm`,
      };
    }
    return null;
  }

  function sync() {
    if (activeDrag) return;
    const c = ctx();
    syncDirectGrid(c);
    const mode = c.toolMode || "pick_place";
    const selectedObsId = c.selectedObstacleId ?? c.selectedId ?? null;
    const obstacles = Array.isArray(c.obstacles) ? c.obstacles : [];
    const selObs = selectedObsId ? obstacles.find((o) => o.id === selectedObsId) : null;

    if (!c.isRunning && selObs && selObs.source === "manual" && (mode === "edit" || mode === "add_box" || mode === "add_cylinder")) {
      showObstacleHandles(selObs);
    } else {
      obsHandlesGroup.visible = false;
    }

    zTarget = resolveActiveZTarget(c);
    if (zTarget) {
      showZArrowAt(zTarget.x, zTarget.y, zTarget.zTip, zTarget.zBase, zTarget.labelText, false);
    } else {
      zArrowGroup.visible = false;
    }
    root.updateMatrixWorld(true);
  }

  function getActiveHandleMeshes() {
    const out = [];
    if (zArrowGroup.visible) out.push(zHitMesh);
    if (obsHandlesGroup.visible) {
      out.push(obsMoveHit);
      cornerHandles.forEach(({ hit }) => out.push(hit));
    }
    return out;
  }

  function showTopHighlightAt(obs, point, zTop, tagText) {
    const isCyl = obs.kind === "cylinder";
    const wx = Number(obs.width_x_mm || DEFAULT_OBS_WX);
    const wy = isCyl ? wx : Number(obs.width_y_mm || DEFAULT_OBS_WY);
    topHighlight.visible = true;
    topHighlight.position.set(obs.x_mm, obs.y_mm, zTop + 1.5);
    topHighlight.rotation.set(0, 0, ((Number(obs.yaw_deg || 0)) * Math.PI) / 180);

    topRectFill.visible = !isCyl;
    topRectBorder.visible = !isCyl;
    topDiscFill.visible = isCyl;
    topDiscBorder.visible = isCyl;
    if (isCyl) {
      topDiscFill.scale.set(wx, wx, 1);
      topDiscBorder.scale.set(wx, wx, 1);
    } else {
      topRectFill.scale.set(wx, wy, 1);
      topRectBorder.scale.set(wx, wy, 1);
    }

    // 점과 라벨은 장애물 로컬 좌표로 변환해 커서 위치를 따라간다.
    const rad = -((Number(obs.yaw_deg || 0)) * Math.PI) / 180;
    const dx = point.x - obs.x_mm;
    const dy = point.y - obs.y_mm;
    const lx = dx * Math.cos(rad) - dy * Math.sin(rad);
    const ly = dx * Math.sin(rad) + dy * Math.cos(rad);
    topSpotDot.position.set(lx, ly, 1.2);
    topTag.position.set(lx, ly, 34);
    updateDynamicTag(topTag, tagText, camera, getViewportH());
  }

  function showFloorReticleAt(x, y, z, tagText, color = GIZMO_COLORS.floorReticle) {
    floorReticle.visible = true;
    floorReticle.position.set(x, y, z);
    floorOuter.material.color.set(color);
    floorInner.material.color.set(color);
    floorCross.material.color.set(color);
    floorTag.userData.color = color;
    floorTag.userData.borderColor = color;
    updateDynamicTag(floorTag, tagText, camera, getViewportH());
  }

  function updateHover(ev) {
    const c = ctx();
    const mode = c.toolMode || "pick_place";
    const tableZ = Number.isFinite(c.tableZ) ? c.tableZ : 0;
    const ws = c.workspaceBox || DEFAULT_WS_BOX;
    const objMeshes = Array.isArray(c.objectMeshes) ? c.objectMeshes : [];
    const obsMeshes = Array.isArray(c.obstacleMeshes) ? c.obstacleMeshes : [];
    const viaMeshes = Array.isArray(c.viaPointMeshes) ? c.viaPointMeshes : [];

    pickHoverGroup.visible = false;
    floorReticle.visible = false;
    topHighlight.visible = false;
    clampGroup.visible = false;
    gridHoverDot.visible = false;
    if (zArrowGroup.visible) {
      zShaftMat.color.set(GIZMO_COLORS.zArrow);
      zShaftMat.emissiveIntensity = 0.32;
    }

    // 1) 기즈모 핸들 호버
    const handles = getActiveHandleMeshes();
    if (handles.length) {
      const hHits = raycaster.intersectObjects(handles, false);
      if (hHits.length) {
        const kind = hHits[0].object.userData.gizmoHandle;
        if (c.isRunning && (kind === "obs_move" || kind === "obs_resize" || (kind === "z_arrow" && zTarget?.type === "obstacle"))) {
          domElement.style.cursor = "not-allowed";
          hoverDirty = true;
          reqRender();
          return;
        }
        if (kind === "z_arrow") {
          zShaftMat.color.set(GIZMO_COLORS.zArrowHover);
          zShaftMat.emissiveIntensity = 0.7;
          domElement.style.cursor = "ns-resize";
        } else if (kind === "obs_move") {
          domElement.style.cursor = "move";
        } else if (kind === "obs_resize") {
          domElement.style.cursor = "nwse-resize";
        }
        hoverDirty = true;
        reqRender();
        return;
      }
    }

    if (mode === "pick_place") {
      const objHit = findHitPickObject(objMeshes);
      if (objHit) {
        const o = objHit.obj;
        const h = Math.max(5, Number(o.height_mm || (o.z_top_mm - tableZ) || 35));
        const wx = Number(o.long_mm || o.size_mm * 1.4 || 42);
        const wy = Number(o.short_mm || o.size_mm * 0.7 || 42);
        pickHoverGroup.visible = true;
        pickHoverGroup.position.set(o.x_mm, o.y_mm, tableZ);
        pickHoverRing.scale.set(Math.max(wx, wy) / 48, Math.max(wx, wy) / 48, 1);
        pickHoverBox.scale.set(wx + 6, wy + 6, h + 4);
        pickHoverBox.position.set(0, 0, h * 0.5);
        pickHoverBox.rotation.set(0, 0, ((Number(o.yaw_deg || 0)) * Math.PI) / 180);
        pickHoverTag.position.set(0, 0, h + 44);
        updateDynamicTag(
          pickHoverTag,
          c.selectedObjectId === o.id ? `${o.class} (선택됨)` : `${o.class} 집기`,
          camera,
          getViewportH(),
        );
        domElement.style.cursor = "pointer";
        hoverDirty = true;
        reqRender();
        return;
      }

      if (c.selectedObjectId) {
        const topHit = detectObstacleTop(obsMeshes);
        if (topHit) {
          const cl = clampXYToWorkspace(topHit.point.x, topHit.point.y, ws);
          showTopHighlightAt(topHit.obs, new THREE.Vector3(cl.x, cl.y, topHit.zTop), topHit.zTop, "장애물 위에 놓기");
          showClampIndicator(cl, topHit.zTop);
          domElement.style.cursor = "crosshair";
          hoverDirty = true;
          reqRender();
          return;
        }
        const fHit = intersectTable(tableZ);
        if (fHit) {
          const cl = clampXYToWorkspace(fHit.x, fHit.y, ws);
          showFloorReticleAt(cl.x, cl.y, tableZ, "바닥에 놓기", GIZMO_COLORS.floorReticle);
          showClampIndicator(cl, tableZ);
          domElement.style.cursor = "crosshair";
          hoverDirty = true;
          reqRender();
          return;
        }
      }
      domElement.style.cursor = "grab";
    } else if (mode === "direct_move") {
      const topHit = detectObstacleTop(obsMeshes);
      if (topHit) {
        const cl = snapXYToWorkspaceGrid(topHit.point.x, topHit.point.y, ws);
        showTopHighlightAt(topHit.obs, new THREE.Vector3(cl.x, cl.y, topHit.zTop), topHit.zTop, `위쪽으로 이동 · X ${cl.x} Y ${cl.y}`);
        showClampIndicator(cl, topHit.zTop);
        domElement.style.cursor = "crosshair";
      } else {
        const gridZ = directGridZ(ws, tableZ);
        const fHit = intersectTable(gridZ);
        if (fHit) {
          const cl = snapXYToWorkspaceGrid(fHit.x, fHit.y, ws);
          showFloorReticleAt(cl.x, cl.y, gridZ, `X ${cl.x} · Y ${cl.y} mm`, GIZMO_COLORS.direct);
          gridHoverDot.position.set(cl.x, cl.y, gridZ);
          gridHoverDot.visible = true;
          showClampIndicator(cl, gridZ);
          domElement.style.cursor = "crosshair";
        }
      }
      hoverDirty = true;
      reqRender();
      return;
    } else if (mode === "via_point") {
      const vHit = findHitVia(viaMeshes);
      if (vHit) {
        domElement.style.cursor = "move";
      } else {
        const fHit = intersectTable(tableZ);
        if (fHit) {
          const cl = clampXYToWorkspace(fHit.x, fHit.y, ws);
          showFloorReticleAt(cl.x, cl.y, tableZ, "경유점 추가", GIZMO_COLORS.via);
          showClampIndicator(cl, tableZ);
          domElement.style.cursor = "crosshair";
        }
      }
      hoverDirty = true;
      reqRender();
      return;
    } else if (mode === "add_box" || mode === "add_cylinder") {
      if (c.isRunning) {
        domElement.style.cursor = "not-allowed";
        hoverDirty = true;
        reqRender();
        return;
      }
      const fHit = intersectTable(tableZ);
      if (fHit) {
        const cl = clampXYToWorkspace(fHit.x, fHit.y, ws);
        showFloorReticleAt(
          cl.x,
          cl.y,
          tableZ,
          mode === "add_cylinder" ? "드래그·클릭: 원기둥" : "드래그·클릭: 상자",
          GIZMO_COLORS.footprint,
        );
        showClampIndicator(cl, tableZ);
        domElement.style.cursor = "crosshair";
      }
      hoverDirty = true;
      reqRender();
      return;
    } else if (mode === "edit") {
      const vHit = findHitVia(viaMeshes);
      const oHit = findHitObstacle(obsMeshes);
      domElement.style.cursor = vHit ? "move" : oHit && oHit.obs.source === "manual" ? "pointer" : "grab";
    }

    if (hoverDirty) {
      hoverDirty = false;
      reqRender();
    }
  }

  function makeNewObstacle(kind, x, y, wx, wy, h, tableZ) {
    const idx = nextManualCounter;
    nextManualCounter += 1;
    const shortId = `obs_manual_${Date.now().toString(36)}_${idx}`;
    return {
      id: shortId,
      source: "manual",
      kind,
      label: kind === "cylinder" ? `원기둥 장애물 ${idx}` : `상자 장애물 ${idx}`,
      x_mm: round1(x),
      y_mm: round1(y),
      z_base_mm: round1(tableZ),
      width_x_mm: round1(wx),
      width_y_mm: round1(kind === "cylinder" ? wx : wy),
      height_mm: Math.round(clamp(h, OBS_HEIGHT_MIN, OBS_HEIGHT_MAX)),
      yaw_deg: 0,
      enabled: true,
    };
  }

  function onPointerMoveDrag(ev) {
    if (!activeDrag || !setPointerFromEvent(ev)) return;
    const c = ctx();
    const ws = c.workspaceBox || DEFAULT_WS_BOX;
    const bounds = getBoxBounds(ws);
    const tableZ = Number.isFinite(c.tableZ) ? c.tableZ : 0;

    if (activeDrag.type === "z_arrow") {
      const hit = intersectVerticalPlaneThrough(activeDrag.anchor);
      if (!hit) return;
      const desiredZ = hit.z + activeDrag.grabOffsetZ;
      if (activeDrag.target.type === "obstacle") {
        const rawH = desiredZ - activeDrag.target.obs.z_base_mm;
        const h = Math.round(clamp(rawH, OBS_HEIGHT_MIN, OBS_HEIGHT_MAX));
        const draft = { ...activeDrag.target.obs, height_mm: h };
        activeDrag.currentObs = draft;
        const zTip = draft.z_base_mm + h;
        showZArrowAt(draft.x_mm, draft.y_mm, zTip, tableZ, `높이 ${h} mm`, true);
        showObstacleHandles(draft);
        if (typeof callbacks.onObstacleDraft === "function") callbacks.onObstacleDraft(draft);
      } else if (activeDrag.target.type === "direct") {
        const z = round1(clamp(desiredZ, bounds.z0, bounds.z1));
        const pos = { x_mm: activeDrag.target.x, y_mm: activeDrag.target.y, z_mm: z };
        activeDrag.currentPos = pos;
        showZArrowAt(pos.x_mm, pos.y_mm, pos.z_mm, tableZ, `Z ${Math.round(pos.z_mm)} mm`, true);
        if (typeof callbacks.onDirectTargetPreview === "function") callbacks.onDirectTargetPreview(pos);
      } else if (activeDrag.target.type === "via") {
        const z = round1(clamp(desiredZ, bounds.z0, bounds.z1));
        const pos = { x_mm: activeDrag.target.x, y_mm: activeDrag.target.y, z_mm: z };
        activeDrag.currentPos = pos;
        showZArrowAt(pos.x_mm, pos.y_mm, pos.z_mm, tableZ, `경유 ${activeDrag.target.viaIndex + 1} · Z ${Math.round(pos.z_mm)} mm`, true);
        if (typeof callbacks.onViaPointPreview === "function") callbacks.onViaPointPreview(activeDrag.target.viaIndex, pos);
      }
      reqRender();
      return;
    }

    if (activeDrag.type === "footprint") {
      const fHit = intersectTable(tableZ);
      if (!fHit) return;
      const distPx = Math.hypot(ev.clientX - activeDrag.startClientX, ev.clientY - activeDrag.startClientY);
      if (distPx > DRAG_START_PX) activeDrag.hasDragged = true;
      const cl = clampXYToWorkspace(fHit.x, fHit.y, ws);
      showClampIndicator(cl, tableZ);

      let cx;
      let cy;
      let wx;
      let wy;
      if (activeDrag.kind === "cylinder") {
        const dist = Math.hypot(cl.x - activeDrag.startX, cl.y - activeDrag.startY);
        const maxR = Math.max(
          MIN_OBS_WIDTH_MM * 0.5,
          Math.min(
            activeDrag.startX - bounds.x0,
            bounds.x1 - activeDrag.startX,
            activeDrag.startY - bounds.y0,
            bounds.y1 - activeDrag.startY,
          ),
        );
        const r = clamp(Math.max(MIN_OBS_WIDTH_MM * 0.5, dist), MIN_OBS_WIDTH_MM * 0.5, maxR);
        cx = activeDrag.startX;
        cy = activeDrag.startY;
        wx = r * 2;
        wy = r * 2;
      } else {
        wx = Math.max(MIN_OBS_WIDTH_MM, Math.abs(cl.x - activeDrag.startX));
        wy = Math.max(MIN_OBS_WIDTH_MM, Math.abs(cl.y - activeDrag.startY));
        cx = (activeDrag.startX + cl.x) * 0.5;
        cy = (activeDrag.startY + cl.y) * 0.5;
      }
      const { obs, clampInfo } = clampObstacleToWorkspace(
        { ...activeDrag.draft, x_mm: cx, y_mm: cy, width_x_mm: wx, width_y_mm: wy, height_mm: DEFAULT_OBS_H, z_base_mm: tableZ },
        ws,
      );
      activeDrag.currentObs = obs;
      if (clampInfo.clamped) showClampIndicator(clampInfo, tableZ);
      showFootprintPreview(obs, tableZ);
      if (typeof callbacks.onObstacleDraft === "function") callbacks.onObstacleDraft(obs);
      reqRender();
      return;
    }

    if (activeDrag.type === "obs_move") {
      const fHit = intersectTable(activeDrag.planeZ);
      if (!fHit) return;
      const rawX = fHit.x + activeDrag.grabOffsetX;
      const rawY = fHit.y + activeDrag.grabOffsetY;
      const { obs, clampInfo } = clampObstacleToWorkspace(
        { ...activeDrag.obs, x_mm: rawX, y_mm: rawY },
        ws,
      );
      activeDrag.currentObs = obs;
      showClampIndicator(clampInfo, obs.z_base_mm);
      showObstacleHandles(obs);
      showZArrowAt(obs.x_mm, obs.y_mm, obs.z_base_mm + obs.height_mm, tableZ, `높이 ${Math.round(obs.height_mm)} mm`, false);
      if (typeof callbacks.onObstacleDraft === "function") callbacks.onObstacleDraft(obs);
      reqRender();
      return;
    }

    if (activeDrag.type === "obs_resize") {
      const fHit = intersectTable(activeDrag.obs.z_base_mm);
      if (!fHit) return;
      const cl = clampXYToWorkspace(fHit.x, fHit.y, ws);
      showClampIndicator(cl, activeDrag.obs.z_base_mm);
      const base = activeDrag.obs;
      let next;
      if (base.kind === "cylinder") {
        const dist = Math.hypot(cl.x - base.x_mm, cl.y - base.y_mm);
        const maxR = Math.max(
          MIN_OBS_WIDTH_MM * 0.5,
          Math.min(base.x_mm - bounds.x0, bounds.x1 - base.x_mm, base.y_mm - bounds.y0, bounds.y1 - base.y_mm),
        );
        const d = clamp(dist * 2, MIN_OBS_WIDTH_MM, maxR * 2);
        next = { ...base, width_x_mm: d, width_y_mm: d };
      } else {
        const rad = ((Number(base.yaw_deg || 0)) * Math.PI) / 180;
        const cos = Math.cos(rad);
        const sin = Math.sin(rad);
        const dx = cl.x - activeDrag.anchorWorld.x;
        const dy = cl.y - activeDrag.anchorWorld.y;
        const ldx = dx * cos + dy * sin;
        const ldy = -dx * sin + dy * cos;
        const sgnX = ldx >= 0 ? 1 : -1;
        const sgnY = ldy >= 0 ? 1 : -1;
        const wx = Math.max(MIN_OBS_WIDTH_MM, Math.abs(ldx));
        const wy = Math.max(MIN_OBS_WIDTH_MM, Math.abs(ldy));
        const lcx = sgnX * wx * 0.5;
        const lcy = sgnY * wy * 0.5;
        const cx = activeDrag.anchorWorld.x + lcx * cos - lcy * sin;
        const cy = activeDrag.anchorWorld.y + lcx * sin + lcy * cos;
        next = { ...base, x_mm: cx, y_mm: cy, width_x_mm: wx, width_y_mm: wy };
      }
      const { obs, clampInfo } = clampObstacleToWorkspace(next, ws);
      activeDrag.currentObs = obs;
      if (clampInfo.clamped) showClampIndicator(clampInfo, obs.z_base_mm);
      showFootprintPreview(obs, obs.z_base_mm);
      showObstacleHandles(obs);
      showZArrowAt(obs.x_mm, obs.y_mm, obs.z_base_mm + obs.height_mm, tableZ, `높이 ${Math.round(obs.height_mm)} mm`, false);
      if (typeof callbacks.onObstacleDraft === "function") callbacks.onObstacleDraft(obs);
      reqRender();
      return;
    }

    if (activeDrag.type === "via_move") {
      const fHit = intersectTable(activeDrag.planeZ);
      if (!fHit) return;
      const cl = clampXYToWorkspace(fHit.x + activeDrag.grabOffsetX, fHit.y + activeDrag.grabOffsetY, ws);
      const pos = { x_mm: round1(cl.x), y_mm: round1(cl.y), z_mm: round1(activeDrag.planeZ) };
      activeDrag.currentPos = pos;
      showClampIndicator(cl, tableZ);
      showZArrowAt(pos.x_mm, pos.y_mm, pos.z_mm, tableZ, `경유 ${activeDrag.viaIndex + 1} · Z ${Math.round(pos.z_mm)} mm`, false);
      if (typeof callbacks.onViaPointPreview === "function") callbacks.onViaPointPreview(activeDrag.viaIndex, pos);
      reqRender();
    }
  }

  function finishDrag(cancelled) {
    if (!activeDrag) return;
    const drag = activeDrag;
    activeDrag = null;
    if (controls) controls.enabled = true;
    footprintGroup.visible = false;
    clampGroup.visible = false;
    if (drag.pointerId !== undefined) {
      try {
        domElement.releasePointerCapture(drag.pointerId);
      } catch {
        // 캡처가 이미 해제되었을 수 있다.
      }
    }
    window.removeEventListener("pointermove", onWindowPointerMove);
    window.removeEventListener("pointerup", onWindowPointerUp);
    window.removeEventListener("pointercancel", onWindowPointerCancel);

    const c = ctx();
    const ws = c.workspaceBox || DEFAULT_WS_BOX;
    const tableZ = Number.isFinite(c.tableZ) ? c.tableZ : 0;

    if (cancelled) {
      if (drag.type === "obs_move" || drag.type === "obs_resize" || (drag.type === "z_arrow" && drag.target.type === "obstacle")) {
        if (typeof callbacks.onObstacleDraft === "function" && drag.origObs) callbacks.onObstacleDraft(drag.origObs);
      } else if (drag.type === "z_arrow" && drag.target.type === "direct" && drag.origPos) {
        if (typeof callbacks.onDirectTargetPreview === "function") callbacks.onDirectTargetPreview(drag.origPos);
      } else if ((drag.type === "via_move" || (drag.type === "z_arrow" && drag.target.type === "via")) && drag.origPos) {
        if (typeof callbacks.onViaPointPreview === "function") callbacks.onViaPointPreview(drag.viaIndex ?? drag.target.viaIndex, drag.origPos);
      }
      sync();
      reqRender();
      return;
    }

    if (drag.type === "footprint") {
      const finalObs = drag.hasDragged && drag.currentObs
        ? drag.currentObs
        : clampObstacleToWorkspace(
          {
            ...drag.draft,
            x_mm: drag.startX,
            y_mm: drag.startY,
            width_x_mm: DEFAULT_OBS_WX,
            width_y_mm: DEFAULT_OBS_WY,
            height_mm: DEFAULT_OBS_H,
            z_base_mm: tableZ,
          },
          ws,
        ).obs;
      if (typeof callbacks.onSelectObstacle === "function") callbacks.onSelectObstacle(finalObs.id);
      if (typeof callbacks.onObstacleCommit === "function") callbacks.onObstacleCommit(finalObs);
    } else if (drag.type === "z_arrow") {
      if (drag.target.type === "obstacle" && drag.currentObs) {
        if (typeof callbacks.onObstacleCommit === "function") callbacks.onObstacleCommit(drag.currentObs);
      } else if (drag.target.type === "direct" && drag.currentPos) {
        if (typeof callbacks.onDirectTarget === "function") callbacks.onDirectTarget(drag.currentPos);
      } else if (drag.target.type === "via" && drag.currentPos) {
        if (typeof callbacks.onViaPointMoved === "function") callbacks.onViaPointMoved(drag.target.viaIndex, drag.currentPos);
      }
    } else if ((drag.type === "obs_move" || drag.type === "obs_resize") && drag.currentObs) {
      if (typeof callbacks.onObstacleCommit === "function") callbacks.onObstacleCommit(drag.currentObs);
    } else if (drag.type === "via_move" && drag.currentPos) {
      if (typeof callbacks.onViaPointMoved === "function") callbacks.onViaPointMoved(drag.viaIndex, drag.currentPos);
    }

    sync();
    reqRender();
  }

  function startDrag(dragState, pointerId) {
    activeDrag = { ...dragState, pointerId };
    if (controls) controls.enabled = false;
    pickHoverGroup.visible = false;
    floorReticle.visible = false;
    gridHoverDot.visible = false;
    topHighlight.visible = false;
    try {
      domElement.setPointerCapture(pointerId);
    } catch {
      // 일부 브라우저/테스트 환경에서는 캡처 실패 가능
    }
    window.addEventListener("pointermove", onWindowPointerMove);
    window.addEventListener("pointerup", onWindowPointerUp);
    window.addEventListener("pointercancel", onWindowPointerCancel);
  }

  function onPointerDown(ev) {
    if (ev.button !== 0) return;
    if (!setPointerFromEvent(ev)) return;

    const c = ctx();
    const mode = c.toolMode || "pick_place";
    const tableZ = Number.isFinite(c.tableZ) ? c.tableZ : 0;
    const ws = c.workspaceBox || DEFAULT_WS_BOX;
    const viaMeshes = Array.isArray(c.viaPointMeshes) ? c.viaPointMeshes : [];

    // 1) 활성 기즈모 핸들 우선 판정
    const handles = getActiveHandleMeshes();
    if (handles.length) {
      root.updateMatrixWorld(true);
      const hHits = raycaster.intersectObjects(handles, false);
      if (hHits.length) {
        const hitObj = hHits[0].object;
        const kind = hitObj.userData.gizmoHandle;
        if (kind === "z_arrow" && zTarget) {
          if (c.isRunning && zTarget.type === "obstacle") {
            return;
          }
          const anchor = new THREE.Vector3(zTarget.x, zTarget.y, zTarget.zTip);
          const vHit = intersectVerticalPlaneThrough(anchor);
          const grabOffsetZ = vHit ? anchor.z - vHit.z : 0;
          ev.stopImmediatePropagation();
          startDrag({
            type: "z_arrow",
            target: { ...zTarget },
            anchor,
            grabOffsetZ,
            origObs: zTarget.obs ? { ...zTarget.obs } : null,
            origPos: zTarget.pos ? { ...zTarget.pos } : null,
            currentObs: zTarget.obs ? { ...zTarget.obs } : null,
            currentPos: zTarget.pos ? { ...zTarget.pos } : null,
          }, ev.pointerId);
          return;
        }
        const selectedObsId = c.selectedObstacleId ?? c.selectedId ?? null;
        const selObs = (c.obstacles || []).find((o) => o.id === selectedObsId);
        if (kind === "obs_move" && selObs && selObs.source === "manual") {
          if (c.isRunning) return;
          const planeZ = Number(selObs.z_base_mm || tableZ);
          const fHit = intersectTable(planeZ);
          if (fHit) {
            ev.stopImmediatePropagation();
            startDrag({
              type: "obs_move",
              obs: { ...selObs },
              origObs: { ...selObs },
              currentObs: { ...selObs },
              planeZ,
              grabOffsetX: selObs.x_mm - fHit.x,
              grabOffsetY: selObs.y_mm - fHit.y,
            }, ev.pointerId);
            return;
          }
        }
        if (kind === "obs_resize" && selObs && selObs.source === "manual") {
          if (c.isRunning) return;
          const ci = Number(hitObj.userData.cornerIndex || 0);
          const wx = Number(selObs.width_x_mm || DEFAULT_OBS_WX);
          const wy = selObs.kind === "cylinder" ? wx : Number(selObs.width_y_mm || DEFAULT_OBS_WY);
          const rad = ((Number(selObs.yaw_deg || 0)) * Math.PI) / 180;
          const cos = Math.cos(rad);
          const sin = Math.sin(rad);
          const corners = [
            [-wx * 0.5, -wy * 0.5],
            [wx * 0.5, -wy * 0.5],
            [wx * 0.5, wy * 0.5],
            [-wx * 0.5, wy * 0.5],
          ];
          const opp = corners[(ci + 2) % 4];
          const anchorWorld = {
            x: selObs.x_mm + opp[0] * cos - opp[1] * sin,
            y: selObs.y_mm + opp[0] * sin + opp[1] * cos,
          };
          ev.stopImmediatePropagation();
          startDrag({
            type: "obs_resize",
            obs: { ...selObs },
            origObs: { ...selObs },
            currentObs: { ...selObs },
            anchorWorld,
          }, ev.pointerId);
          return;
        }
      }
    }

    // 2) 경유점 구 직접 드래그 (via_point / edit)
    if (mode === "via_point" || mode === "edit") {
      const vHit = findHitVia(viaMeshes);
      if (vHit) {
        const vp = (c.viaPoints || [])[vHit.idx];
        if (vp) {
          const fHit = intersectTable(vp.z_mm);
          if (fHit) {
            if (typeof callbacks.onSelectViaIndex === "function") callbacks.onSelectViaIndex(vHit.idx);
            ev.stopImmediatePropagation();
            startDrag({
              type: "via_move",
              viaIndex: vHit.idx,
              planeZ: vp.z_mm,
              grabOffsetX: vp.x_mm - fHit.x,
              grabOffsetY: vp.y_mm - fHit.y,
              origPos: { ...vp },
              currentPos: { ...vp },
            }, ev.pointerId);
            return;
          }
        }
      }
    }

    // 3) add_box / add_cylinder: 바닥에서 드래그로 밑면 그리기
    if ((mode === "add_box" || mode === "add_cylinder") && !c.isRunning) {
      const fHit = intersectTable(tableZ);
      if (fHit) {
        const cl = clampXYToWorkspace(fHit.x, fHit.y, ws);
        const kind = mode === "add_cylinder" ? "cylinder" : "box";
        const draft = makeNewObstacle(kind, cl.x, cl.y, DEFAULT_OBS_WX, DEFAULT_OBS_WY, DEFAULT_OBS_H, tableZ);
        ev.stopImmediatePropagation();
        startDrag({
          type: "footprint",
          kind,
          startX: cl.x,
          startY: cl.y,
          startClientX: ev.clientX,
          startClientY: ev.clientY,
          hasDragged: false,
          draft,
          currentObs: clampObstacleToWorkspace(draft, ws).obs,
        }, ev.pointerId);
        return;
      }
    }

    // 일반 클릭 판정(OrbitControls 방해 없이)
    downInfo = { x: ev.clientX, y: ev.clientY, button: ev.button };
  }

  function handleClick(ev) {
    if (!setPointerFromEvent(ev)) return;
    const c = ctx();
    const mode = c.toolMode || "pick_place";
    const tableZ = Number.isFinite(c.tableZ) ? c.tableZ : 0;
    const ws = c.workspaceBox || DEFAULT_WS_BOX;
    const bounds = getBoxBounds(ws);
    const objMeshes = Array.isArray(c.objectMeshes) ? c.objectMeshes : [];
    const obsMeshes = Array.isArray(c.obstacleMeshes) ? c.obstacleMeshes : [];

    if (mode === "pick_place") {
      const objHit = findHitPickObject(objMeshes);
      if (objHit) {
        if (typeof callbacks.onPickObject === "function") callbacks.onPickObject(objHit.obj);
        reqRender();
        return;
      }
      if (c.selectedObjectId) {
        const topHit = detectObstacleTop(obsMeshes);
        if (topHit) {
          const cl = clampXYToWorkspace(topHit.point.x, topHit.point.y, ws);
          if (typeof callbacks.onPickDestination === "function") {
            callbacks.onPickDestination({
              x_mm: round1(cl.x),
              y_mm: round1(cl.y),
              z_surface_mm: round1(topHit.zTop),
              landing_obstacle_id: topHit.obs.id,
              surface: "obstacle",
              clamped: cl.clamped,
            });
          }
          reqRender();
          return;
        }
        const fHit = intersectTable(tableZ);
        if (fHit) {
          const cl = clampXYToWorkspace(fHit.x, fHit.y, ws);
          if (typeof callbacks.onPickDestination === "function") {
            callbacks.onPickDestination({
              x_mm: round1(cl.x),
              y_mm: round1(cl.y),
              z_surface_mm: round1(tableZ),
              landing_obstacle_id: null,
              surface: "table",
              clamped: cl.clamped,
            });
          }
          reqRender();
        }
      }
      return;
    }

    if (mode === "direct_move") {
      const topHit = detectObstacleTop(obsMeshes);
      if (topHit) {
        const cl = snapXYToWorkspaceGrid(topHit.point.x, topHit.point.y, ws);
        const z = round1(clamp(topHit.zTop + 55, bounds.z0, bounds.z1));
        if (typeof callbacks.onDirectTarget === "function") {
          callbacks.onDirectTarget({ x_mm: round1(cl.x), y_mm: round1(cl.y), z_mm: z });
        }
        reqRender();
        return;
      }
      const fHit = intersectTable(directGridZ(ws, tableZ));
      if (fHit) {
        const cl = snapXYToWorkspaceGrid(fHit.x, fHit.y, ws);
        const z = round1(clamp(Math.max(tableZ + 90, bounds.z0 + 50), bounds.z0, bounds.z1));
        if (typeof callbacks.onDirectTarget === "function") {
          callbacks.onDirectTarget({ x_mm: round1(cl.x), y_mm: round1(cl.y), z_mm: z });
        }
        reqRender();
      }
      return;
    }

    if (mode === "via_point") {
      const topHit = detectObstacleTop(obsMeshes);
      const basePt = topHit ? topHit.point : intersectTable(tableZ);
      if (!basePt) return;
      const surfaceZ = topHit ? topHit.zTop : tableZ;
      const cl = clampXYToWorkspace(basePt.x, basePt.y, ws);
      const z = round1(clamp(Math.max(surfaceZ + 110, bounds.z0 + 70), bounds.z0, bounds.z1));
      if (typeof callbacks.onAddViaPoint === "function") {
        callbacks.onAddViaPoint({ x_mm: round1(cl.x), y_mm: round1(cl.y), z_mm: z });
      }
      reqRender();
      return;
    }

    if (mode === "edit") {
      const oHit = findHitObstacle(obsMeshes);
      if (typeof callbacks.onSelectObstacle === "function") {
        callbacks.onSelectObstacle(oHit ? oHit.obs.id : null);
      }
      reqRender();
    }
  }

  function onPointerMove(ev) {
    if (activeDrag) return;
    if (!setPointerFromEvent(ev)) return;
    updateHover(ev);
  }

  function onPointerUp(ev) {
    if (activeDrag) return;
    if (!downInfo || ev.button !== downInfo.button) return;
    const dist = Math.hypot(ev.clientX - downInfo.x, ev.clientY - downInfo.y);
    downInfo = null;
    if (dist <= CLICK_TOL_PX) handleClick(ev);
  }

  function onPointerLeave() {
    if (activeDrag) return;
    downInfo = null;
    hideHoverVisuals();
  }

  function onWindowPointerMove(ev) {
    onPointerMoveDrag(ev);
  }

  function onWindowPointerUp() {
    finishDrag(false);
  }

  function onWindowPointerCancel() {
    finishDrag(true);
  }

  /**
   * 3D 월드 좌표 → #twin-stage 기준 2D 픽셀 좌표 투영 (카메라 뒤거나 화면 밖이면 숨김/클램프).
   */
  function projectToOverlay(worldPos3, overlayEl, options = {}) {
    if (!overlayEl) return { visible: false, x: 0, y: 0, clamped: false };
    if (!worldPos3) {
      overlayEl.hidden = true;
      return { visible: false, x: 0, y: 0, clamped: false };
    }
    const stageEl = options.stageEl || ctx().stageEl || overlayEl.offsetParent || domElement.parentElement || domElement;
    const rect = stageEl.getBoundingClientRect();
    if (!rect.width || !rect.height) {
      overlayEl.hidden = true;
      return { visible: false, x: 0, y: 0, clamped: false };
    }
    if (Array.isArray(worldPos3)) {
      projVec.set(Number(worldPos3[0]), Number(worldPos3[1]), Number(worldPos3[2]));
    } else if (typeof worldPos3.x_mm === "number") {
      projVec.set(worldPos3.x_mm, worldPos3.y_mm, worldPos3.z_mm);
    } else {
      projVec.set(Number(worldPos3.x), Number(worldPos3.y), Number(worldPos3.z));
    }
    if (!Number.isFinite(projVec.x) || !Number.isFinite(projVec.y) || !Number.isFinite(projVec.z)) {
      overlayEl.hidden = true;
      return { visible: false, x: 0, y: 0, clamped: false };
    }
    camera.updateMatrixWorld();
    projVec.project(camera);
    if (projVec.z < -1 || projVec.z > 1) {
      overlayEl.hidden = true;
      return { visible: false, x: 0, y: 0, clamped: false };
    }
    const rawX = (projVec.x * 0.5 + 0.5) * rect.width;
    const rawY = (-projVec.y * 0.5 + 0.5) * rect.height;

    overlayEl.hidden = false;
    const w = overlayEl.offsetWidth || 168;
    const h = overlayEl.offsetHeight || 56;
    const minX = Math.max(12, w * 0.5 + 10);
    const maxX = Math.max(minX, rect.width - w * 0.5 - 10);
    // app.css의 .twin-path-actions { transform: translate(-50%, -115%); } 기준 안전 여백
    const minY = Math.max(66, Math.ceil(h * 1.15) + 12);
    const maxY = Math.max(minY, rect.height - 84);
    const x = clamp(rawX, minX, maxX);
    const y = clamp(rawY, minY, maxY);
    overlayEl.style.left = `${x.toFixed(1)}px`;
    overlayEl.style.top = `${y.toFixed(1)}px`;
    return {
      visible: true,
      x,
      y,
      rawX,
      rawY,
      clamped: Math.abs(x - rawX) > 0.5 || Math.abs(y - rawY) > 0.5,
    };
  }

  function onDomPointerCancel() {
    finishDrag(true);
  }

  domElement.addEventListener("pointerdown", onPointerDown, { capture: true });
  domElement.addEventListener("pointermove", onPointerMove);
  domElement.addEventListener("pointerup", onPointerUp);
  domElement.addEventListener("pointercancel", onDomPointerCancel);
  domElement.addEventListener("pointerleave", onPointerLeave);

  function dispose() {
    finishDrag(true);
    domElement.removeEventListener("pointerdown", onPointerDown, { capture: true });
    domElement.removeEventListener("pointermove", onPointerMove);
    domElement.removeEventListener("pointerup", onPointerUp);
    domElement.removeEventListener("pointercancel", onDomPointerCancel);
    domElement.removeEventListener("pointerleave", onPointerLeave);
    scene.remove(root);
    disposeTree(root);
  }

  return {
    sync,
    isDragging: () => Boolean(activeDrag),
    projectToOverlay,
    clampXY: (x, y, halfX = 0, halfY = 0) => clampXYToWorkspace(x, y, ctx().workspaceBox || DEFAULT_WS_BOX, halfX, halfY),
    rescaleSprites: () => {
      const vh = getViewportH();
      if (zArrowGroup.visible) scaleSprite(zTag, camera, vh);
      if (clampGroup.visible) scaleSprite(clampTag, camera, vh);
      if (floorReticle.visible) scaleSprite(floorTag, camera, vh);
      if (topHighlight.visible) scaleSprite(topTag, camera, vh);
      if (pickHoverGroup.visible) scaleSprite(pickHoverTag, camera, vh);
      if (footprintGroup.visible) scaleSprite(fpTag, camera, vh);
    },
    dispose,
  };
}
