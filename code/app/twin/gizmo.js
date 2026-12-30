// ADV_ROBOT 디지털 트윈 — 3D 인터랙션 기즈모 컨트롤러.
// - 레이캐스팅(물체, 장애물 윗면 normal.z > 0.7, 작업대 평면) 및 workspaceBox XY/Z 클램핑(+ 경계 이탈 표시)
// - 호버 시각 효과(물체 zBase 강조, 바닥/장애물 위 놓기 레티클, 격자 스냅 링)
// - 바닥 드래그 장애물 생성(add_box / add_cylinder) + 클릭 시 기본 80×80×60 mm
// - 수동 장애물 전용 수직 Z 화살표 기즈모 + 수직 점선 + 높이 태그
// - 경유점/직접 이동 목표점 전용 카메라 정면 4방향 화살표 기즈모 + 시점 평면 3D 드래그
// - 선택된 수동 장애물의 XY 이동 / 모서리 크기 조절 핸들
// - 실시간 커서·드래그 좌표 콜백(onCursorCoords) 및 3D → 2D 플로팅 버튼 앵커 투영(projectToOverlay)
import * as THREE from "three";
import {
  computeObjectZBase,
  isPointReachableInMap,
  resolveActiveZTargetInfo,
  snapAndClampPoint3D,
  snapValueToGrid,
} from "./scene_helpers.js";

export { snapValueToGrid };

const DEFAULT_WS_BOX = [[-500, 500], [-500, 500], [15, 350]];
const DEFAULT_OBS_WX = 80;
const DEFAULT_OBS_WY = 80;
const DEFAULT_OBS_H = 60;
const MIN_OBS_WIDTH_MM = 20;
const OBS_HEIGHT_MIN = 10;
const OBS_HEIGHT_MAX = 350;
const CLICK_TOL_PX = 6;
const DRAG_START_PX = 5;

const GIZMO_COLORS = {
  clamp: "#dc2626",
  pick: "#ea580c",
  floorReticle: "#0f6c80",
  topHighlight: "#eab308",
  snapRing: "#0891b2",
  snapRingTop: "#b45309",
  direct: "#0284c7",
  directHover: "#38bdf8",
  via: "#7c3aed",
  viaHover: "#a78bfa",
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

  const raycaster = new THREE.Raycaster();
  const pointerNdc = new THREE.Vector2();
  const tablePlane = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
  const verticalPlane = new THREE.Plane();
  const viewPlane = new THREE.Plane();
  const hitVec = new THREE.Vector3();
  const normalMat = new THREE.Matrix3();
  const worldNormal = new THREE.Vector3();
  const viewNormal = new THREE.Vector3();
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
  const floorSnapRing = buildRingLine(13, GIZMO_COLORS.snapRing, 4, 2.6);
  floorSnapRing.rotation.z = Math.PI / 4;
  floorSnapRing.visible = false;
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
  floorReticle.add(floorOuter, floorSnapRing, floorInner, floorCross, floorTag);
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
  const topSnapRing = buildRingLine(14, GIZMO_COLORS.snapRingTop, 4, 1.8);
  topSnapRing.rotation.z = Math.PI / 4;
  topSnapRing.visible = false;
  const topTag = createDynamicTag("장애물 위에 놓기", "#92400e", 14, "rgba(254,249,195,0.96)", GIZMO_COLORS.topHighlight);
  topHighlight.add(topRectFill, topRectBorder, topDiscFill, topDiscBorder, topSpotDot, topSnapRing, topTag);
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
  // 장애물 윗면(z=0)과 겹치지 않도록 z=+16..+106 구간으로 분리한다.
  const zHitMesh = new THREE.Mesh(
    new THREE.CylinderGeometry(20, 20, 90, 12).rotateX(Math.PI / 2),
    new THREE.MeshBasicMaterial({ transparent: true, opacity: 0, depthWrite: false, depthTest: false }),
  );
  zHitMesh.position.z = 61;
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

  // ---- 카메라 정면 4방향 이동 화살표 기즈모 (경유점 / 직접 이동 목표 전용) ----
  const move4Group = new THREE.Group();
  move4Group.visible = false;
  const move4Arrows = new THREE.Group();
  const move4Mat = new THREE.MeshBasicMaterial({
    color: GIZMO_COLORS.via,
    transparent: true,
    opacity: 0.96,
    depthTest: false,
  });
  const move4ShaftGeo = new THREE.CylinderGeometry(2.4, 2.4, 22, 12);
  const move4ConeGeo = new THREE.ConeGeometry(6.8, 14, 16);
  [
    { rotZ: -Math.PI / 2, sx: 22, sy: 0, cx: 39, cy: 0 }, // +X
    { rotZ: Math.PI / 2, sx: -22, sy: 0, cx: -39, cy: 0 }, // -X
    { rotZ: 0, sx: 0, sy: 22, cx: 0, cy: 39 },             // +Y
    { rotZ: Math.PI, sx: 0, sy: -22, cx: 0, cy: -39 },     // -Y
  ].forEach(({ rotZ, sx, sy, cx, cy }) => {
    const shaft = new THREE.Mesh(move4ShaftGeo, move4Mat);
    shaft.rotation.z = rotZ;
    shaft.position.set(sx, sy, 0);
    shaft.renderOrder = 24;
    const cone = new THREE.Mesh(move4ConeGeo, move4Mat);
    cone.rotation.z = rotZ;
    cone.position.set(cx, cy, 0);
    cone.renderOrder = 24;
    move4Arrows.add(shaft, cone);
  });
  const move4CenterRing = buildRingLine(10.5, GIZMO_COLORS.via, 28, 0);
  move4CenterRing.renderOrder = 24;
  const move4HitMat = new THREE.MeshBasicMaterial({
    transparent: true,
    opacity: 0,
    depthWrite: false,
    depthTest: false,
  });
  const move4HitCenter = new THREE.Mesh(new THREE.SphereGeometry(20, 12, 8), move4HitMat);
  move4HitCenter.userData.gizmoHandle = "move4";
  const move4HitH = new THREE.Mesh(new THREE.BoxGeometry(96, 20, 14), move4HitMat);
  move4HitH.userData.gizmoHandle = "move4";
  const move4HitV = new THREE.Mesh(new THREE.BoxGeometry(20, 96, 14), move4HitMat);
  move4HitV.userData.gizmoHandle = "move4";
  const move4HitMeshes = [move4HitCenter, move4HitH, move4HitV];
  move4Arrows.add(move4CenterRing, ...move4HitMeshes);

  const move4DropGeo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(0, 0, -10)]);
  const move4DropLine = new THREE.Line(
    move4DropGeo,
    new THREE.LineDashedMaterial({ color: GIZMO_COLORS.via, dashSize: 9, gapSize: 7, depthTest: false, transparent: true, opacity: 0.9 }),
  );
  move4DropLine.renderOrder = 20;
  const move4FloorDot = new THREE.Mesh(
    new THREE.CircleGeometry(6, 16),
    new THREE.MeshBasicMaterial({ color: GIZMO_COLORS.via, side: THREE.DoubleSide, depthTest: false }),
  );
  move4FloorDot.renderOrder = 20;
  const move4Tag = createDynamicTag("경유 1", "#5b21b6", 14, "rgba(255,255,255,0.96)", GIZMO_COLORS.via);
  move4Group.add(move4Arrows, move4DropLine, move4FloorDot, move4Tag);
  root.add(move4Group);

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
  let zTarget = null; // 수동 장애물 전용: { type: "obstacle", obs, x, y, zTip, zBase, labelText }
  let move4Target = null; // { type: "via"|"direct", viaIndex?, pos, x, y, z }
  let activeDrag = null;
  let downInfo = null;
  let hoverDirty = false;
  let cachedViewportH = 560;
  let nextManualCounter = 1;

  function emitCursorCoords(kind, x, y, z, snapped, ev) {
    if (typeof callbacks.onCursorCoords !== "function") return;
    callbacks.onCursorCoords({
      kind,
      x_mm: round1(x),
      y_mm: round1(y),
      z_mm: round1(z),
      snapped: Boolean(snapped),
      clientX: ev?.clientX ?? 0,
      clientY: ev?.clientY ?? 0,
    });
  }

  function clearCursorCoords() {
    if (typeof callbacks.onCursorCoords !== "function") return;
    callbacks.onCursorCoords(null);
  }

  function snapClampWithContext(x, y, z, ws, c) {
    const snapped = Boolean(c.gridSnap);
    const stepMm = Number(c.gridStepMm) || 5;
    const res = snapAndClampPoint3D({ x_mm: x, y_mm: y, z_mm: z }, ws, { snap: snapped, stepMm });
    return {
      x: res.x_mm,
      y: res.y_mm,
      z: res.z_mm,
      clamped: res.clamped,
      clampedX: res.clampedX,
      clampedY: res.clampedY,
      clampedZ: res.clampedZ,
      rawX: res.rawX,
      rawY: res.rawY,
      rawZ: res.rawZ,
      snapped,
      stepMm,
    };
  }

  function snapClampXYWithContext(x, y, ws, c) {
    const snapped = Boolean(c.gridSnap);
    const stepMm = Number(c.gridStepMm) || 5;
    const sx = snapped ? snapValueToGrid(x, stepMm) : x;
    const sy = snapped ? snapValueToGrid(y, stepMm) : y;
    const cl = clampXYToWorkspace(sx, sy, ws);
    return {
      x: round1(cl.x),
      y: round1(cl.y),
      clamped: cl.clampedX || cl.clampedY,
      clampedX: cl.clampedX,
      clampedY: cl.clampedY,
      rawX: x,
      rawY: y,
      edgeX: cl.edgeX,
      edgeY: cl.edgeY,
      snapped,
      stepMm,
    };
  }

  function snapTag(baseText, snapped) {
    return snapped ? `${baseText} · 격자 스냅` : baseText;
  }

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

  function intersectViewPlaneThrough(anchor) {
    camera.getWorldDirection(viewNormal);
    if (viewNormal.lengthSq() < 1e-6) viewNormal.set(0, 0, -1);
    viewNormal.normalize();
    viewPlane.setFromNormalAndCoplanarPoint(viewNormal, anchor);
    const out = raycaster.ray.intersectPlane(viewPlane, hitVec);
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

  function findHitDirect(directTargetMesh) {
    if (!directTargetMesh) return null;
    const hits = raycaster.intersectObject(directTargetMesh, false);
    if (hits.length) return { mesh: directTargetMesh, point: hits[0].point.clone() };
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
    const dz = Number.isFinite(clampInfo.rawZ) ? clampInfo.rawZ - z : 0;
    const len = Math.hypot(dx, dy, dz);
    const visLen = Math.min(70, Math.max(24, len));
    const ux = len > 1e-4 ? dx / len : 0;
    const uy = len > 1e-4 ? dy / len : 0;
    const uz = len > 1e-4 ? dz / len : 0;
    const posAttr = clampRay.geometry.getAttribute("position");
    posAttr.setXYZ(0, clampInfo.x, clampInfo.y, z + 3);
    posAttr.setXYZ(1, clampInfo.x + ux * visLen, clampInfo.y + uy * visLen, z + 3 + uz * visLen);
    posAttr.needsUpdate = true;
    clampTag.position.set(clampInfo.x, clampInfo.y, z + 36);
    scaleSprite(clampTag, camera, getViewportH());
  }

  function hideHoverVisuals() {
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

    const topZ = h + 2;
    obsMoveHit.position.set(0, 0, topZ);
    obsMoveRing.position.set(0, 0, topZ);
    obsMoveCross.position.set(0, 0, topZ);

    const isCyl = obs.kind === "cylinder";
    const r = wx * 0.5;
    const pts = isCyl
      ? [[r, 0], [0, r], [-r, 0], [0, -r]]
      : [[-wx * 0.5, -wy * 0.5], [wx * 0.5, -wy * 0.5], [wx * 0.5, wy * 0.5], [-wx * 0.5, wy * 0.5]];
    cornerHandles.forEach(({ holder }, idx) => {
      holder.position.set(pts[idx][0], pts[idx][1], topZ);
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

  function updateCameraFacing() {
    if (!move4Group.visible) return;
    move4Arrows.quaternion.copy(camera.quaternion);
    const dist = camera.position.distanceTo(move4Group.position);
    const s = clamp(dist / 850, 0.65, 1.85);
    move4Arrows.scale.setScalar(s);
    move4Tag.position.set(0, 0, 48 * s + 18);
    move4Group.updateMatrixWorld(true);
  }

  function showMove4At(target, tableZ, hovered = false) {
    if (!target) {
      move4Group.visible = false;
      return;
    }
    const isDirect = target.type === "direct";
    const baseColor = isDirect ? GIZMO_COLORS.direct : GIZMO_COLORS.via;
    const activeColor = isDirect ? GIZMO_COLORS.directHover : GIZMO_COLORS.viaHover;
    const tagColor = isDirect ? "#0369a1" : "#5b21b6";
    move4Group.visible = true;
    move4Group.position.set(target.x, target.y, target.z);
    move4Mat.color.set(hovered ? activeColor : baseColor);
    move4CenterRing.material.color.set(hovered ? activeColor : baseColor);
    move4DropLine.material.color.set(baseColor);
    move4FloorDot.material.color.set(baseColor);

    const dropLen = tableZ - target.z;
    const posAttr = move4DropLine.geometry.getAttribute("position");
    posAttr.setXYZ(0, 0, 0, 0);
    posAttr.setXYZ(1, 0, 0, dropLen);
    posAttr.needsUpdate = true;
    move4DropLine.computeLineDistances();
    move4DropLine.visible = Math.abs(dropLen) > 4;
    move4FloorDot.position.set(0, 0, dropLen + 1.5);
    move4FloorDot.visible = Math.abs(dropLen) > 4;

    const prefix = isDirect ? "목표" : `경유 ${target.viaIndex + 1}`;
    const labelText = `${prefix} · (${Math.round(target.x)}, ${Math.round(target.y)}, ${Math.round(target.z)})`;
    move4Tag.userData.color = tagColor;
    move4Tag.userData.borderColor = baseColor;
    updateCameraFacing();
    updateDynamicTag(move4Tag, labelText, camera, getViewportH());
  }

  function resolveActiveMove4Target(c) {
    const mode = c.toolMode || "pick_place";
    const viaPoints = Array.isArray(c.viaPoints) ? c.viaPoints : [];
    const activeViaIdx = typeof c.selectedViaIndex === "number" && viaPoints[c.selectedViaIndex]
      ? c.selectedViaIndex
      : viaPoints.length - 1;
    const direct = c.directTarget || null;

    if (mode === "via_point" && activeViaIdx >= 0 && viaPoints[activeViaIdx]) {
      const vp = viaPoints[activeViaIdx];
      return {
        type: "via",
        viaIndex: activeViaIdx,
        pos: vp,
        x: Number(vp.x_mm),
        y: Number(vp.y_mm),
        z: Number(vp.z_mm),
      };
    }
    if (mode === "direct_move" && direct) {
      return {
        type: "direct",
        pos: direct,
        x: Number(direct.x_mm),
        y: Number(direct.y_mm),
        z: Number(direct.z_mm),
      };
    }
    if (mode === "edit" && !resolveActiveZTargetInfo(c)) {
      if (activeViaIdx >= 0 && viaPoints[activeViaIdx]) {
        const vp = viaPoints[activeViaIdx];
        return {
          type: "via",
          viaIndex: activeViaIdx,
          pos: vp,
          x: Number(vp.x_mm),
          y: Number(vp.y_mm),
          z: Number(vp.z_mm),
        };
      }
      if (direct) {
        return {
          type: "direct",
          pos: direct,
          x: Number(direct.x_mm),
          y: Number(direct.y_mm),
          z: Number(direct.z_mm),
        };
      }
    }
    return null;
  }

  function sync() {
    if (activeDrag) return;
    const c = ctx();
    const mode = c.toolMode || "pick_place";
    const tableZ = Number.isFinite(c.tableZ) ? c.tableZ : 0;
    const selectedObsId = c.selectedObstacleId ?? c.selectedId ?? null;
    const obstacles = Array.isArray(c.obstacles) ? c.obstacles : [];
    const selObs = selectedObsId ? obstacles.find((o) => o.id === selectedObsId) : null;

    if (!c.isRunning && selObs && selObs.source === "manual" && (mode === "edit" || mode === "add_box" || mode === "add_cylinder")) {
      showObstacleHandles(selObs);
    } else {
      obsHandlesGroup.visible = false;
    }

    zTarget = resolveActiveZTargetInfo(c);
    if (zTarget) {
      showZArrowAt(zTarget.x, zTarget.y, zTarget.zTip, zTarget.zBase, zTarget.labelText, false);
    } else {
      zArrowGroup.visible = false;
    }

    move4Target = resolveActiveMove4Target(c);
    if (move4Target) {
      showMove4At(move4Target, tableZ, false);
    } else {
      move4Group.visible = false;
    }

    updateCameraFacing();
    root.updateMatrixWorld(true);
  }

  function showTopHighlightAt(obs, point, zTop, tagText, snapped = false) {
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
    topSnapRing.position.set(lx, ly, 1.8);
    topSnapRing.visible = Boolean(snapped);
    topTag.position.set(lx, ly, 34);
    updateDynamicTag(topTag, tagText, camera, getViewportH());
  }

  function showFloorReticleAt(x, y, z, tagText, color = GIZMO_COLORS.floorReticle, snapped = false) {
    floorReticle.visible = true;
    floorReticle.position.set(x, y, z);
    floorOuter.material.color.set(color);
    floorInner.material.color.set(color);
    floorCross.material.color.set(color);
    floorSnapRing.visible = Boolean(snapped);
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
    const directMesh = c.directTargetMesh || null;
    const defaultMove4 = resolveActiveMove4Target(c);

    pickHoverGroup.visible = false;
    floorReticle.visible = false;
    topHighlight.visible = false;
    clampGroup.visible = false;
    if (zArrowGroup.visible) {
      zShaftMat.color.set(GIZMO_COLORS.zArrow);
      zShaftMat.emissiveIntensity = 0.32;
    }

    function restoreDefaultMove4() {
      move4Target = defaultMove4;
      if (move4Target) {
        showMove4At(move4Target, tableZ, false);
      } else {
        move4Group.visible = false;
      }
    }

    // 1) 경유점 / 직접 이동 목표점 / 활성 4방향 화살표 호버 (장애물 핸들보다 우선 판정)
    root.updateMatrixWorld(true);
    if (mode === "via_point" || mode === "edit") {
      const vHit = findHitVia(viaMeshes);
      if (vHit) {
        const vp = (c.viaPoints || [])[vHit.idx];
        if (vp) {
          move4Target = { type: "via", viaIndex: vHit.idx, pos: vp, x: Number(vp.x_mm), y: Number(vp.y_mm), z: Number(vp.z_mm) };
          showMove4At(move4Target, tableZ, true);
          domElement.style.cursor = "move";
          emitCursorCoords("via", vp.x_mm, vp.y_mm, vp.z_mm, false, ev);
          hoverDirty = true;
          reqRender();
          return;
        }
      }
    }
    if (mode === "direct_move" || mode === "edit") {
      const dHit = findHitDirect(directMesh);
      if (dHit && c.directTarget) {
        const dt = c.directTarget;
        move4Target = { type: "direct", pos: dt, x: Number(dt.x_mm), y: Number(dt.y_mm), z: Number(dt.z_mm) };
        showMove4At(move4Target, tableZ, true);
        domElement.style.cursor = "move";
        emitCursorCoords("direct", dt.x_mm, dt.y_mm, dt.z_mm, false, ev);
        hoverDirty = true;
        reqRender();
        return;
      }
    }
    if (move4Group.visible && defaultMove4 && (mode === "via_point" || mode === "direct_move" || mode === "edit")) {
      const mHits = raycaster.intersectObjects(move4HitMeshes, false);
      if (mHits.length) {
        move4Target = defaultMove4;
        showMove4At(move4Target, tableZ, true);
        domElement.style.cursor = "move";
        emitCursorCoords(
          move4Target.type === "direct" ? "direct" : "via",
          move4Target.x,
          move4Target.y,
          move4Target.z,
          false,
          ev,
        );
        hoverDirty = true;
        reqRender();
        return;
      }
    }

    // 2) 수동 장애물 핸들 호버
    const obsHandles = [];
    if (zArrowGroup.visible) obsHandles.push(zHitMesh);
    if (obsHandlesGroup.visible) {
      obsHandles.push(obsMoveHit);
      cornerHandles.forEach(({ hit }) => obsHandles.push(hit));
    }
    if (obsHandles.length) {
      const hHits = raycaster.intersectObjects(obsHandles, false);
      if (hHits.length) {
        const kind = hHits[0].object.userData.gizmoHandle;
        restoreDefaultMove4();
        if (c.isRunning) {
          domElement.style.cursor = "not-allowed";
          clearCursorCoords();
          hoverDirty = true;
          reqRender();
          return;
        }
        if (kind === "z_arrow" && zTarget) {
          zShaftMat.color.set(GIZMO_COLORS.zArrowHover);
          zShaftMat.emissiveIntensity = 0.7;
          domElement.style.cursor = "ns-resize";
          emitCursorCoords("obstacle", zTarget.x, zTarget.y, zTarget.zTip, false, ev);
        } else if (kind === "obs_move" || kind === "obs_resize") {
          domElement.style.cursor = kind === "obs_move" ? "move" : "nwse-resize";
          const selId = c.selectedObstacleId ?? c.selectedId ?? null;
          const selObs = (c.obstacles || []).find((o) => o && o.id === selId);
          if (selObs) {
            emitCursorCoords(
              "obstacle",
              selObs.x_mm,
              selObs.y_mm,
              Number(selObs.z_base_mm ?? tableZ) + Number(selObs.height_mm ?? 60),
              false,
              ev,
            );
          }
        }
        hoverDirty = true;
        reqRender();
        return;
      }
    }

    restoreDefaultMove4();

    if (mode === "pick_place") {
      const objHit = findHitPickObject(objMeshes);
      if (objHit) {
        const o = objHit.obj;
        const zBase = computeObjectZBase(o, tableZ);
        const rawTop = o.z_top_mm === null || o.z_top_mm === undefined || o.z_top_mm === "" ? NaN : Number(o.z_top_mm);
        const h = Math.max(5, Number(o.height_mm || (Number.isFinite(rawTop) ? rawTop - zBase : 35) || 35));
        const wx = Number(o.long_mm || o.size_mm * 1.4 || 42);
        const wy = Number(o.short_mm || o.size_mm * 0.7 || 42);
        const zTopDisplay = Number.isFinite(rawTop) ? rawTop : zBase + h;
        pickHoverGroup.visible = true;
        pickHoverGroup.position.set(o.x_mm, o.y_mm, zBase);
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
        emitCursorCoords("object", o.x_mm, o.y_mm, zTopDisplay, false, ev);
        hoverDirty = true;
        reqRender();
        return;
      }

      if (c.selectedObjectId) {
        const topHit = detectObstacleTop(obsMeshes);
        if (topHit) {
          const cl = snapClampXYWithContext(topHit.point.x, topHit.point.y, ws, c);
          showTopHighlightAt(
            topHit.obs,
            new THREE.Vector3(cl.x, cl.y, topHit.zTop),
            topHit.zTop,
            snapTag("장애물 위에 놓기", cl.snapped),
            cl.snapped,
          );
          showClampIndicator(cl, topHit.zTop);
          domElement.style.cursor = "crosshair";
          emitCursorCoords("obstacle_top", cl.x, cl.y, topHit.zTop, cl.snapped, ev);
          hoverDirty = true;
          reqRender();
          return;
        }
        const fHit = intersectTable(tableZ);
        if (fHit) {
          const cl = snapClampXYWithContext(fHit.x, fHit.y, ws, c);
          const reachable = c.ikReachVisible === false || isPointReachableInMap(cl.x, cl.y, c.ikReachMap);
          showFloorReticleAt(
            cl.x,
            cl.y,
            tableZ,
            reachable ? snapTag("바닥에 놓기", cl.snapped) : "도달 불가 구역",
            reachable ? GIZMO_COLORS.floorReticle : GIZMO_COLORS.clamp,
            cl.snapped,
          );
          showClampIndicator(cl, tableZ);
          domElement.style.cursor = reachable ? "crosshair" : "not-allowed";
          emitCursorCoords("floor", cl.x, cl.y, tableZ, cl.snapped, ev);
          hoverDirty = true;
          reqRender();
          return;
        }
      }
      domElement.style.cursor = "grab";
      clearCursorCoords();
    } else if (mode === "direct_move") {
      const topHit = detectObstacleTop(obsMeshes);
      if (topHit) {
        const cl = snapClampXYWithContext(topHit.point.x, topHit.point.y, ws, c);
        showTopHighlightAt(
          topHit.obs,
          new THREE.Vector3(cl.x, cl.y, topHit.zTop),
          topHit.zTop,
          snapTag("위쪽으로 이동", cl.snapped),
          cl.snapped,
        );
        showClampIndicator(cl, topHit.zTop);
        domElement.style.cursor = "crosshair";
        emitCursorCoords("obstacle_top", cl.x, cl.y, topHit.zTop, cl.snapped, ev);
      } else {
        const fHit = intersectTable(tableZ);
        if (fHit) {
          const cl = snapClampXYWithContext(fHit.x, fHit.y, ws, c);
          const reachable = c.ikReachVisible === false || isPointReachableInMap(cl.x, cl.y, c.ikReachMap);
          showFloorReticleAt(
            cl.x,
            cl.y,
            tableZ,
            reachable ? snapTag("여기로 이동", cl.snapped) : "도달 불가 구역",
            reachable ? GIZMO_COLORS.direct : GIZMO_COLORS.clamp,
            cl.snapped,
          );
          showClampIndicator(cl, tableZ);
          domElement.style.cursor = reachable ? "crosshair" : "not-allowed";
          emitCursorCoords("floor", cl.x, cl.y, tableZ, cl.snapped, ev);
        } else {
          clearCursorCoords();
        }
      }
      hoverDirty = true;
      reqRender();
      return;
    } else if (mode === "via_point") {
      const topHit = detectObstacleTop(obsMeshes);
      if (topHit) {
        const cl = snapClampXYWithContext(topHit.point.x, topHit.point.y, ws, c);
        showTopHighlightAt(
          topHit.obs,
          new THREE.Vector3(cl.x, cl.y, topHit.zTop),
          topHit.zTop,
          snapTag("장애물 위 경유점", cl.snapped),
          cl.snapped,
        );
        showClampIndicator(cl, topHit.zTop);
        domElement.style.cursor = "crosshair";
        emitCursorCoords("obstacle_top", cl.x, cl.y, topHit.zTop, cl.snapped, ev);
      } else {
        const fHit = intersectTable(tableZ);
        if (fHit) {
          const cl = snapClampXYWithContext(fHit.x, fHit.y, ws, c);
          showFloorReticleAt(cl.x, cl.y, tableZ, snapTag("경유점 추가", cl.snapped), GIZMO_COLORS.via, cl.snapped);
          showClampIndicator(cl, tableZ);
          domElement.style.cursor = "crosshair";
          emitCursorCoords("floor", cl.x, cl.y, tableZ, cl.snapped, ev);
        } else {
          clearCursorCoords();
        }
      }
      hoverDirty = true;
      reqRender();
      return;
    } else if (mode === "add_box" || mode === "add_cylinder") {
      if (c.isRunning) {
        domElement.style.cursor = "not-allowed";
        clearCursorCoords();
        hoverDirty = true;
        reqRender();
        return;
      }
      const fHit = intersectTable(tableZ);
      if (fHit) {
        const cl = snapClampXYWithContext(fHit.x, fHit.y, ws, c);
        showFloorReticleAt(
          cl.x,
          cl.y,
          tableZ,
          snapTag(mode === "add_cylinder" ? "드래그·클릭: 원기둥" : "드래그·클릭: 상자", cl.snapped),
          GIZMO_COLORS.footprint,
          cl.snapped,
        );
        showClampIndicator(cl, tableZ);
        domElement.style.cursor = "crosshair";
        emitCursorCoords("floor", cl.x, cl.y, tableZ, cl.snapped, ev);
      } else {
        clearCursorCoords();
      }
      hoverDirty = true;
      reqRender();
      return;
    } else if (mode === "edit") {
      const oHit = findHitObstacle(obsMeshes);
      if (oHit) {
        const obs = oHit.obs;
        domElement.style.cursor = obs.source === "manual" ? "move" : "pointer";
        emitCursorCoords("obstacle", obs.x_mm, obs.y_mm, Number(obs.z_base_mm ?? tableZ) + Number(obs.height_mm ?? 60), false, ev);
      } else {
        domElement.style.cursor = "grab";
        clearCursorCoords();
      }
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
        emitCursorCoords("obstacle", draft.x_mm, draft.y_mm, zTip, false, ev);
        if (typeof callbacks.onObstacleDraft === "function") callbacks.onObstacleDraft(draft);
      }
      reqRender();
      return;
    }

    if (activeDrag.type === "move4") {
      viewPlane.setFromNormalAndCoplanarPoint(activeDrag.viewNormal, activeDrag.anchor);
      const hit = raycaster.ray.intersectPlane(viewPlane, hitVec);
      if (!hit) return;
      const rawX = hit.x + activeDrag.grabOffset.x;
      const rawY = hit.y + activeDrag.grabOffset.y;
      const rawZ = hit.z + activeDrag.grabOffset.z;
      const res = snapClampWithContext(rawX, rawY, rawZ, ws, c);
      const pos = { x_mm: res.x, y_mm: res.y, z_mm: res.z };
      activeDrag.currentPos = pos;
      activeDrag.lastSnapped = Boolean(res.snapped);
      showMove4At({ ...activeDrag.target, x: pos.x_mm, y: pos.y_mm, z: pos.z_mm }, tableZ, true);
      showClampIndicator(res, pos.z_mm);
      if (activeDrag.target.type === "via") {
        emitCursorCoords("via", pos.x_mm, pos.y_mm, pos.z_mm, res.snapped, ev);
        if (typeof callbacks.onViaPointPreview === "function") callbacks.onViaPointPreview(activeDrag.target.viaIndex, pos);
      } else {
        emitCursorCoords("direct", pos.x_mm, pos.y_mm, pos.z_mm, res.snapped, ev);
        if (typeof callbacks.onDirectTargetPreview === "function") callbacks.onDirectTargetPreview(pos);
      }
      reqRender();
      return;
    }

    if (activeDrag.type === "footprint") {
      const fHit = intersectTable(tableZ);
      if (!fHit) return;
      const distPx = Math.hypot(ev.clientX - activeDrag.startClientX, ev.clientY - activeDrag.startClientY);
      if (distPx > DRAG_START_PX) activeDrag.hasDragged = true;
      const cl = snapClampXYWithContext(fHit.x, fHit.y, ws, c);
      showClampIndicator(cl, tableZ);

      let cx;
      let cy;
      let wx;
      let wy;
      if (activeDrag.kind === "cylinder") {
        const rawDist = Math.hypot(cl.x - activeDrag.startX, cl.y - activeDrag.startY);
        const dist = cl.snapped ? snapValueToGrid(rawDist, cl.stepMm) : rawDist;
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
      emitCursorCoords("obstacle", obs.x_mm, obs.y_mm, tableZ + obs.height_mm, cl.snapped, ev);
      if (typeof callbacks.onObstacleDraft === "function") callbacks.onObstacleDraft(obs);
      reqRender();
      return;
    }

    if (activeDrag.type === "obs_move") {
      if (activeDrag.pendingBodyDrag && !activeDrag.hasDragged) {
        const distPx = Math.hypot(ev.clientX - activeDrag.startClientX, ev.clientY - activeDrag.startClientY);
        if (distPx <= DRAG_START_PX) return;
        activeDrag.hasDragged = true;
      }
      const fHit = intersectTable(activeDrag.planeZ);
      if (!fHit) return;
      const snapped = Boolean(c.gridSnap);
      const stepMm = Number(c.gridStepMm) || 5;
      const rawX = fHit.x + activeDrag.grabOffsetX;
      const rawY = fHit.y + activeDrag.grabOffsetY;
      const moveX = snapped ? snapValueToGrid(rawX, stepMm) : rawX;
      const moveY = snapped ? snapValueToGrid(rawY, stepMm) : rawY;
      const { obs, clampInfo } = clampObstacleToWorkspace(
        { ...activeDrag.obs, x_mm: moveX, y_mm: moveY },
        ws,
      );
      activeDrag.currentObs = obs;
      activeDrag.hasDragged = true;
      showClampIndicator(clampInfo, obs.z_base_mm);
      showObstacleHandles(obs);
      showZArrowAt(obs.x_mm, obs.y_mm, obs.z_base_mm + obs.height_mm, tableZ, `높이 ${Math.round(obs.height_mm)} mm`, false);
      emitCursorCoords("obstacle", obs.x_mm, obs.y_mm, obs.z_base_mm + obs.height_mm, snapped, ev);
      if (typeof callbacks.onObstacleDraft === "function") callbacks.onObstacleDraft(obs);
      reqRender();
      return;
    }

    if (activeDrag.type === "obs_resize") {
      const fHit = intersectTable(activeDrag.obs.z_base_mm);
      if (!fHit) return;
      const cl = snapClampXYWithContext(fHit.x, fHit.y, ws, c);
      showClampIndicator(cl, activeDrag.obs.z_base_mm);
      const base = activeDrag.obs;
      let next;
      if (base.kind === "cylinder") {
        const rawDist = Math.hypot(cl.x - base.x_mm, cl.y - base.y_mm);
        const dist = cl.snapped ? snapValueToGrid(rawDist, cl.stepMm) : rawDist;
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
      emitCursorCoords("obstacle", obs.x_mm, obs.y_mm, obs.z_base_mm + obs.height_mm, cl.snapped, ev);
      if (typeof callbacks.onObstacleDraft === "function") callbacks.onObstacleDraft(obs);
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
    window.removeEventListener("keydown", onWindowKeyDown);

    const c = ctx();
    const ws = c.workspaceBox || DEFAULT_WS_BOX;
    const tableZ = Number.isFinite(c.tableZ) ? c.tableZ : 0;

    if (cancelled) {
      if (drag.type === "obs_move" || drag.type === "obs_resize" || (drag.type === "z_arrow" && drag.target.type === "obstacle")) {
        if (typeof callbacks.onObstacleDraft === "function" && drag.origObs) callbacks.onObstacleDraft(drag.origObs);
      } else if (drag.type === "move4" && drag.origPos) {
        if (drag.target.type === "direct" && typeof callbacks.onDirectTargetPreview === "function") {
          callbacks.onDirectTargetPreview(drag.origPos);
        } else if (drag.target.type === "via" && typeof callbacks.onViaPointPreview === "function") {
          callbacks.onViaPointPreview(drag.target.viaIndex, drag.origPos);
        }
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
      }
    } else if (drag.type === "move4" && drag.currentPos) {
      const moved = !drag.origPos
        || Math.abs(drag.currentPos.x_mm - drag.origPos.x_mm) > 0.01
        || Math.abs(drag.currentPos.y_mm - drag.origPos.y_mm) > 0.01
        || Math.abs(drag.currentPos.z_mm - drag.origPos.z_mm) > 0.01;
      if (moved) {
        const committed = { ...drag.currentPos, snapped: Boolean(drag.lastSnapped) };
        if (drag.target.type === "direct" && typeof callbacks.onDirectTarget === "function") {
          callbacks.onDirectTarget(committed);
        } else if (drag.target.type === "via" && typeof callbacks.onViaPointMoved === "function") {
          callbacks.onViaPointMoved(drag.target.viaIndex, committed);
        }
      }
    } else if ((drag.type === "obs_move" || drag.type === "obs_resize") && drag.currentObs) {
      if (!drag.pendingBodyDrag || drag.hasDragged) {
        if (typeof callbacks.onObstacleCommit === "function") callbacks.onObstacleCommit(drag.currentObs);
      }
    }

    sync();
    reqRender();
  }

  function startDrag(dragState, pointerId) {
    activeDrag = { ...dragState, pointerId };
    if (controls) controls.enabled = false;
    pickHoverGroup.visible = false;
    floorReticle.visible = false;
    topHighlight.visible = false;
    try {
      domElement.setPointerCapture(pointerId);
    } catch {
      // 일부 브라우저/테스트 환경에서는 캡처 실패 가능
    }
    window.addEventListener("pointermove", onWindowPointerMove);
    window.addEventListener("pointerup", onWindowPointerUp);
    window.addEventListener("pointercancel", onWindowPointerCancel);
    window.addEventListener("keydown", onWindowKeyDown);
  }

  function startMove4Drag(target, ev, c) {
    const anchor = new THREE.Vector3(target.x, target.y, target.z);
    const vHit = intersectViewPlaneThrough(anchor);
    const grabOffset = vHit ? anchor.clone().sub(vHit) : new THREE.Vector3();
    const origPos = { x_mm: target.x, y_mm: target.y, z_mm: target.z };
    move4Target = target;
    showMove4At(target, Number.isFinite(c?.tableZ) ? c.tableZ : 0, true);
    ev.stopImmediatePropagation();
    startDrag({
      type: "move4",
      target: { ...target },
      anchor,
      viewNormal: viewNormal.clone(),
      grabOffset,
      origPos,
      currentPos: { ...origPos },
      lastSnapped: false,
    }, ev.pointerId);
    if ((c?.toolMode || "pick_place") === "edit" && (c?.selectedObstacleId ?? c?.selectedId)) {
      zArrowGroup.visible = false;
      obsHandlesGroup.visible = false;
      if (typeof callbacks.onSelectObstacle === "function") callbacks.onSelectObstacle(null);
    }
  }

  function onPointerDown(ev) {
    if (activeDrag) return;
    if (ev.button !== 0) return;
    if (!setPointerFromEvent(ev)) return;

    const c = ctx();
    const mode = c.toolMode || "pick_place";
    const tableZ = Number.isFinite(c.tableZ) ? c.tableZ : 0;
    const ws = c.workspaceBox || DEFAULT_WS_BOX;
    const viaMeshes = Array.isArray(c.viaPointMeshes) ? c.viaPointMeshes : [];
    const directMesh = c.directTargetMesh || null;

    root.updateMatrixWorld(true);

    // 1) 경유점 구 직접 클릭·드래그 (via_point / edit) — 장애물 핸들보다 우선 판정
    if (mode === "via_point" || mode === "edit") {
      const vHit = findHitVia(viaMeshes);
      if (vHit) {
        const vp = (c.viaPoints || [])[vHit.idx];
        if (vp) {
          if (typeof callbacks.onSelectViaIndex === "function") callbacks.onSelectViaIndex(vHit.idx);
          startMove4Drag({
            type: "via",
            viaIndex: vHit.idx,
            pos: vp,
            x: Number(vp.x_mm),
            y: Number(vp.y_mm),
            z: Number(vp.z_mm),
          }, ev, c);
          return;
        }
      }
    }

    // 2) 직접 이동 목표점 구 직접 클릭·드래그 (direct_move / edit) — 장애물 핸들보다 우선 판정
    if (mode === "direct_move" || mode === "edit") {
      const dHit = findHitDirect(directMesh);
      if (dHit && c.directTarget) {
        const dt = c.directTarget;
        startMove4Drag({
          type: "direct",
          pos: dt,
          x: Number(dt.x_mm),
          y: Number(dt.y_mm),
          z: Number(dt.z_mm),
        }, ev, c);
        return;
      }
    }

    // 3) 활성 4방향 화살표 핸들 드래그 (시점 평면 3D 드래그)
    if (move4Group.visible && move4Target && (mode === "via_point" || mode === "direct_move" || mode === "edit")) {
      const mHits = raycaster.intersectObjects(move4HitMeshes, false);
      if (mHits.length) {
        startMove4Drag(move4Target, ev, c);
        return;
      }
    }

    // 4) 수동 장애물 전용 핸들(Z 화살표, 이동, 크기 조절)
    const obsHandles = [];
    if (zArrowGroup.visible) obsHandles.push(zHitMesh);
    if (obsHandlesGroup.visible) {
      obsHandles.push(obsMoveHit);
      cornerHandles.forEach(({ hit }) => obsHandles.push(hit));
    }
    if (obsHandles.length) {
      const hHits = raycaster.intersectObjects(obsHandles, false);
      if (hHits.length) {
        const hitObj = hHits[0].object;
        const kind = hitObj.userData.gizmoHandle;
        if (kind === "z_arrow" && zTarget && zTarget.type === "obstacle") {
          if (c.isRunning) return;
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
            currentObs: zTarget.obs ? { ...zTarget.obs } : null,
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

    // 5) edit 모드: 수동 장애물 본체 직접 클릭·드래그로 즉시 선택 + XY 이동
    if (mode === "edit" && !c.isRunning) {
      const obsMeshes = Array.isArray(c.obstacleMeshes) ? c.obstacleMeshes : [];
      const oHit = findHitObstacle(obsMeshes);
      if (oHit && oHit.obs && oHit.obs.source === "manual") {
        const obs = oHit.obs;
        if (typeof callbacks.onSelectObstacle === "function") callbacks.onSelectObstacle(obs.id);
        const planeZ = Number(obs.z_base_mm || tableZ);
        const fHit = intersectTable(planeZ);
        if (fHit) {
          ev.stopImmediatePropagation();
          showObstacleHandles(obs);
          showZArrowAt(obs.x_mm, obs.y_mm, planeZ + Number(obs.height_mm || DEFAULT_OBS_H), tableZ, `높이 ${Math.round(Number(obs.height_mm || DEFAULT_OBS_H))} mm`, false);
          startDrag({
            type: "obs_move",
            obs: { ...obs },
            origObs: { ...obs },
            currentObs: { ...obs },
            planeZ,
            grabOffsetX: obs.x_mm - fHit.x,
            grabOffsetY: obs.y_mm - fHit.y,
            pendingBodyDrag: true,
            hasDragged: false,
            startClientX: ev.clientX,
            startClientY: ev.clientY,
          }, ev.pointerId);
          reqRender();
          return;
        }
      }
    }

    // 6) add_box / add_cylinder: 바닥에서 드래그로 밑면 그리기
    if ((mode === "add_box" || mode === "add_cylinder") && !c.isRunning) {
      const fHit = intersectTable(tableZ);
      if (fHit) {
        const cl = snapClampXYWithContext(fHit.x, fHit.y, ws, c);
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
          const cl = snapClampXYWithContext(topHit.point.x, topHit.point.y, ws, c);
          if (typeof callbacks.onPickDestination === "function") {
            callbacks.onPickDestination({
              x_mm: round1(cl.x),
              y_mm: round1(cl.y),
              z_surface_mm: round1(topHit.zTop),
              landing_obstacle_id: topHit.obs.id,
              surface: "obstacle",
              clamped: cl.clamped,
              snapped: Boolean(cl.snapped),
            });
          }
          reqRender();
          return;
        }
        const fHit = intersectTable(tableZ);
        if (fHit) {
          const cl = snapClampXYWithContext(fHit.x, fHit.y, ws, c);
          if (typeof callbacks.onPickDestination === "function") {
            callbacks.onPickDestination({
              x_mm: round1(cl.x),
              y_mm: round1(cl.y),
              z_surface_mm: round1(tableZ),
              landing_obstacle_id: null,
              surface: "table",
              clamped: cl.clamped,
              snapped: Boolean(cl.snapped),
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
        const rawZ = clamp(topHit.zTop + 55, bounds.z0, bounds.z1);
        const res = snapClampWithContext(topHit.point.x, topHit.point.y, rawZ, ws, c);
        if (typeof callbacks.onDirectTarget === "function") {
          callbacks.onDirectTarget({ x_mm: res.x, y_mm: res.y, z_mm: res.z, snapped: Boolean(res.snapped) });
        }
        reqRender();
        return;
      }
      const fHit = intersectTable(tableZ);
      if (fHit) {
        const rawZ = clamp(Math.max(tableZ + 90, bounds.z0 + 50), bounds.z0, bounds.z1);
        const res = snapClampWithContext(fHit.x, fHit.y, rawZ, ws, c);
        if (typeof callbacks.onDirectTarget === "function") {
          callbacks.onDirectTarget({ x_mm: res.x, y_mm: res.y, z_mm: res.z, snapped: Boolean(res.snapped) });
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
      const rawZ = clamp(Math.max(surfaceZ + 110, bounds.z0 + 70), bounds.z0, bounds.z1);
      const res = snapClampWithContext(basePt.x, basePt.y, rawZ, ws, c);
      if (typeof callbacks.onAddViaPoint === "function") {
        callbacks.onAddViaPoint({ x_mm: res.x, y_mm: res.y, z_mm: res.z, snapped: Boolean(res.snapped) });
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
    clearCursorCoords();
  }

  function onWindowPointerMove(ev) {
    onPointerMoveDrag(ev);
  }

  function isEventInsideDom(ev) {
    if (!ev || !Number.isFinite(ev.clientX) || !Number.isFinite(ev.clientY)) return false;
    const rect = domElement.getBoundingClientRect();
    return rect.width > 0 && rect.height > 0
      && ev.clientX >= rect.left && ev.clientX <= rect.right
      && ev.clientY >= rect.top && ev.clientY <= rect.bottom;
  }

  function onWindowPointerUp(ev) {
    finishDrag(false);
    if (!isEventInsideDom(ev)) clearCursorCoords();
  }

  function onWindowPointerCancel(ev) {
    finishDrag(true);
    if (!isEventInsideDom(ev)) clearCursorCoords();
  }

  function onWindowKeyDown(ev) {
    if (ev.key === "Escape" && activeDrag) {
      ev.preventDefault();
      finishDrag(true);
    }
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
    updateCameraFacing,
    isDragging: () => Boolean(activeDrag),
    projectToOverlay,
    clampXY: (x, y, halfX = 0, halfY = 0) => clampXYToWorkspace(x, y, ctx().workspaceBox || DEFAULT_WS_BOX, halfX, halfY),
    rescaleSprites: () => {
      const vh = getViewportH();
      if (zArrowGroup.visible) scaleSprite(zTag, camera, vh);
      if (move4Group.visible) {
        updateCameraFacing();
        scaleSprite(move4Tag, camera, vh);
      }
      if (clampGroup.visible) scaleSprite(clampTag, camera, vh);
      if (floorReticle.visible) scaleSprite(floorTag, camera, vh);
      if (topHighlight.visible) scaleSprite(topTag, camera, vh);
      if (pickHoverGroup.visible) scaleSprite(pickHoverTag, camera, vh);
      if (footprintGroup.visible) scaleSprite(fpTag, camera, vh);
    },
    dispose,
  };
}
