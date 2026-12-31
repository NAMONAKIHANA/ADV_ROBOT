// ADV_ROBOT 시연 앱 — 디지털 트윈 3D 씬 컨트롤러.
// - /api/twin이 준 베이스 좌표(mm)로 작업 범위·HCR-3A·그리퍼·카메라·사진·물체·장애물·경로를 그린다.
// - twin/gizmo.js와 결합해 3D 기즈모(바닥+수직 Z 화살표), 장애물 충돌 펄스, 우회 경로 튜브, 플로팅 확인 버튼 앵커를 제공한다.
// - Task 7(twin/operator_ui.js)이 window.twinScene / export twinScene 인터페이스를 사용한다.
import * as THREE from "three";
import { OrbitControls } from "./vendor/OrbitControls.js";
import { createGizmoController } from "./twin/gizmo.js";
import { initOperatorUI } from "./twin/operator_ui.js";
import {
  classifyDraftPlanAlert,
  computeHeldCenterZ,
  computeIkOverlayCellRect,
  computeIkOverlayMetrics,
  cameraRangeEnds,
  computeObjectZBase,
  computeSegmentArrowSpecs,
  createJogAnimController,
  resolveGripperJawHalfGapMm,
  selectSequentialPathBadges,
  stepJointsLerp,
} from "./twin/scene_helpers.js";

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);  // 로봇 베이스처럼 Z가 위

const COLORS = {
  target: "#c2410c",
  selected: "#ea580c",
  other: "#4f7185",
  robot: "#3c4a55",
  tool: "#0f6c80",
  camera: "#6b3fa0",
  cameraBody: "#1f2023",
  path: "#0f6c80",
  safePath: "#16a34a",
  blockedPath: "#dc2626",
  ws: "#65666c",
  jaw: "#26262b",
  body: "#2b2c30",
  guide: "#1a73d9",
  bad: "#b3261e",
  obsAuto: "#64748b",
  obsAutoEdge: "#334155",
  obsManual: "#4f46e5",
  obsManualSel: "#d97706",
  obsEdge: "#1e1b4b",
  direct: "#0284c7",
  via: "#7c3aed",
  queueBg: "#29292b",
};

const SPEEDS = [0.5, 1, 2, 4];
const JAW_FRAMES = 24;
const BASE_PLAY_FPS = 50;

const stageEl = document.getElementById("twin-stage") || document.getElementById("twin-view")?.parentElement;
const view = document.getElementById("twin-view");
const legend = document.getElementById("twin-legend");
const box = document.getElementById("twin-notice");
const photoBox = document.getElementById("twin-photo");
const pathActionsEl = document.getElementById("twin-path-actions");
const playBtn = document.getElementById("twin-play");
const scrubInput = document.getElementById("twin-scrub");
const speedBtn = document.getElementById("twin-speed");
const statusPill = document.getElementById("twin-status-pill");
const operatorViewEl = document.getElementById("view-operator");
const coordHudEl = document.getElementById("twin-coord-hud");
const coordHudKindEl = coordHudEl?.querySelector(".coord-hud-kind") || null;
const coordHudXyzEl = coordHudEl?.querySelector(".coord-hud-xyz") || null;

const reducedMotionQuery = typeof window.matchMedia === "function"
  ? window.matchMedia("(prefers-reduced-motion: reduce)")
  : { matches: false };

const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.setClearColor("#f5f5f6", 0);
if (view) view.append(renderer.domElement);

const scene = new THREE.Scene();
const sun = new THREE.DirectionalLight("#ffffff", 1.35);
sun.position.set(350, -650, 1500);
scene.add(new THREE.HemisphereLight("#ffffff", "#d4d6da", 2.1), sun);

const eye = new THREE.PerspectiveCamera(40, 1, 10, 20000);
const controls = new OrbitControls(eye, renderer.domElement);
controls.enableDamping = false;
controls.enableZoom = true;  // 전체 화면 작업자 스테이지는 페이지 스크롤과 경쟁하지 않으므로 즉시 확대/축소 허용

// ---- 장면 레이어 그룹 ----
const worldGroup = new THREE.Group();
const ikReachGroup = new THREE.Group();
const precisionGridGroup = new THREE.Group();
precisionGridGroup.visible = false;
const robotLinksGroup = new THREE.Group();  // model.links 캐시 전용 (리빌드 시 dispose 금지)
const robotAttachGroup = new THREE.Group(); // 그리퍼, 툴 끝, 손목 카메라
const objectsGroup = new THREE.Group();
const obstaclesGroup = new THREE.Group();
const markersGroup = new THREE.Group();
const draftPathGroup = new THREE.Group();
const legacyPathGroup = new THREE.Group();
const nearOnlyGroup = new THREE.Group();
const savedPlacesGroup = new THREE.Group();
scene.add(
  worldGroup,
  ikReachGroup,
  precisionGridGroup,
  robotLinksGroup,
  robotAttachGroup,
  objectsGroup,
  obstaclesGroup,
  markersGroup,
  draftPathGroup,
  legacyPathGroup,
  nearOnlyGroup,
  savedPlacesGroup,
);

// ---- 상태 ----
let data = null;
let model = null;  // { dh, links: Mesh[7] }
let floorZ = 0;
let hasAimed = false;
let photoMesh = null;
let cut = null;
let seen = [];
let tool = null;
const ROBOT_ORANGE = "#ee5f0f";
const ROBOT_GRAY = "#45413c";
const ROBOT_LINK_COLORS = [ROBOT_GRAY, ROBOT_GRAY, ROBOT_GRAY, ROBOT_ORANGE, ROBOT_ORANGE, ROBOT_ORANGE, "#aeb4ba"];
const ROBOT_CAP_RING = { link: 2, x_mm: [0, 201], z_mm: 210.8, inner_mm: 22, outer_mm: 28 };
const CAMERA_BODY_MM = { width: 145, thickness: 51, height: 85 };
let gripper = null;
let wristCam = null;
let heldById = new Map();  // object.id -> { mesh, text, badge, at, yaw, up, height, homeInv }
let objectMeshes = [];
let obstacleMeshes = [];
const stepModels = new Map();
let obstacleVisuals = new Map();  // obs.id -> { mesh, edge, warnBox }
let viaPointMeshes = [];
let directTargetMesh = null;

let toolMode = "pick_place";
let selectedObjectId = null;
let selectedObstacleId = null;
let selectedViaIndex = -1;
let queuedObjectIds = [];
let directTarget = null;
let viaPoints = [];
let draftPlan = null;
let showFloatingActions = false;
let detourAnchor = null;
let collidingIds = new Set();
let collisionSphere = null;
let collisionRing = null;

let playbackFrames = [];
let playIndex = 0;
let playAccum = 0;
let playing = false;
let speedIdx = 1;  // 1x
let rafId = null;
let lastRafMs = 0;
let drawn = 0;
let callbacks = {};
let loading = Promise.resolve();
let currentJawR = null;
let liveHeldId = null;
let liveDisplayJoints = null;
let liveTargetJoints = null;
let liveInterpActive = false;
let liveLabelText = null;
let liveHeldCarryDz = 17;
const PRECISION_GRID_MM = 5;
const PRECISION_GRID_MAJOR_MM = 50;
let precisionGridEnabled = false;
let ikReachVisible = true;
let cameraRangeVisible = true;
let cameraRangeGroup = null;
let isRunning = false;
const jogAnimCtrl = createJogAnimController();

const COORD_KIND_LABELS = {
  object: "물체",
  floor: "바닥",
  obstacle_top: "장애물 위",
  obstacle: "장애물",
  via: "경유점",
  direct: "이동 목표",
};

const tipFrame = new THREE.Matrix4();
const scratchMat = new THREE.Matrix4();

function v3(p) {
  return new THREE.Vector3(p[0], p[1], p[2]);
}

function mat(color, extra = {}) {
  return new THREE.MeshStandardMaterial({ color, roughness: 0.65, ...extra });
}

function line(points, color, dashed = false, opts = {}) {
  const geometry = new THREE.BufferGeometry().setFromPoints(points);
  const material = dashed
    ? new THREE.LineDashedMaterial({ color, dashSize: opts.dashSize ?? 16, gapSize: opts.gapSize ?? 10, depthTest: opts.depthTest ?? true, transparent: Boolean(opts.opacity !== undefined), opacity: opts.opacity ?? 1 })
    : new THREE.LineBasicMaterial({ color, depthTest: opts.depthTest ?? true, transparent: Boolean(opts.opacity !== undefined), opacity: opts.opacity ?? 1 });
  const l = new THREE.Line(geometry, material);
  if (dashed) l.computeLineDistances();
  if (opts.renderOrder) l.renderOrder = opts.renderOrder;
  return l;
}

function viewportHeight() {
  return Math.max(360, view?.clientHeight || 560);
}

function rescaleSprite(s) {
  const px = s.userData?.labelPx;
  const aspect = s.userData?.labelAspect;
  if (!px || !aspect) return;
  const height = (px * 2 * Math.tan((eye.fov * Math.PI) / 360)) / viewportHeight();
  s.scale.set(height * aspect, height, 1);
}

function rescaleAllSprites() {
  scene.traverse((obj) => {
    if (obj.isSprite && obj.userData?.labelPx && obj.userData?.labelAspect) {
      rescaleSprite(obj);
    }
  });
  gizmo.rescaleSprites();
}

function label(text, at, color = "#16222b", px = 16, opts = {}) {
  const c = document.createElement("canvas");
  const g = c.getContext("2d");
  const font = `${opts.weight || "600"} 42px "Segoe UI", "Malgun Gothic", sans-serif`;
  g.font = font;
  const padX = opts.padX ?? 22;
  c.width = Math.max(opts.minW ?? 48, Math.ceil(g.measureText(text).width) + padX * 2);
  c.height = 64;
  g.font = font;
  if (opts.circle) {
    c.width = 68;
    c.height = 68;
    g.font = '700 38px "Segoe UI", "Malgun Gothic", sans-serif';
    g.beginPath();
    g.arc(34, 34, 30, 0, Math.PI * 2);
    g.fillStyle = opts.bg || COLORS.queueBg;
    g.fill();
    g.lineWidth = 5;
    g.strokeStyle = "#ffffff";
    g.stroke();
  } else {
    g.fillStyle = opts.bg || "rgba(255,255,255,0.9)";
    g.fillRect(0, 0, c.width, c.height);
    if (opts.borderColor) {
      g.lineWidth = 4;
      g.strokeStyle = opts.borderColor;
      g.strokeRect(2, 2, c.width - 4, c.height - 4);
    }
  }
  g.fillStyle = opts.circle ? "#ffffff" : color;
  g.textAlign = "center";
  g.textBaseline = "middle";
  g.fillText(text, c.width / 2, c.height / 2 + 2);
  const texture = new THREE.CanvasTexture(c);
  texture.colorSpace = THREE.SRGBColorSpace;
  const s = new THREE.Sprite(new THREE.SpriteMaterial({
    map: texture,
    depthTest: false,
    transparent: true,
    sizeAttenuation: false,
  }));
  s.userData.labelPx = px;
  s.userData.labelAspect = c.width / c.height;
  rescaleSprite(s);
  s.position.copy(at);
  s.renderOrder = opts.renderOrder ?? 12;
  return s;
}

function disposeGroup(group) {
  const seenGeos = new Set();
  const seenMats = new Set();
  const seenTex = new Set();
  while (group.children.length > 0) {
    const child = group.children[0];
    group.remove(child);
    child.traverse((node) => {
      if (node.geometry && !seenGeos.has(node.geometry)) {
        seenGeos.add(node.geometry);
        node.geometry.dispose();
      }
      if (node.material) {
        const mats = Array.isArray(node.material) ? node.material : [node.material];
        mats.forEach((m) => {
          if (!m || seenMats.has(m)) return;
          seenMats.add(m);
          ["map", "alphaMap", "bumpMap", "normalMap", "emissiveMap", "roughnessMap", "metalnessMap"].forEach((k) => {
            if (m[k] && typeof m[k].dispose === "function" && !seenTex.has(m[k])) {
              seenTex.add(m[k]);
              m[k].dispose();
            }
          });
          m.dispose();
        });
      }
    });
  }
}

function isStageVisible() {
  if (document.hidden) return false;
  if (operatorViewEl && operatorViewEl.hidden) return false;
  return Boolean(view && view.clientWidth > 0 && view.clientHeight > 0);
}

function updateFloatingOverlay() {
  if (!pathActionsEl) return;
  if (!showFloatingActions || !detourAnchor || !isStageVisible()) {
    pathActionsEl.hidden = true;
    return;
  }
  gizmo.projectToOverlay(detourAnchor, pathActionsEl, { stageEl });
}

function updateCoordHud(info) {
  if (!coordHudEl) return;
  if (!info || !isStageVisible() || !stageEl) {
    coordHudEl.hidden = true;
    return;
  }
  const kindText = COORD_KIND_LABELS[info.kind] || String(info.kind || "");
  const snapSuffix = info.snapped ? " · 스냅" : "";
  const xyzText = `X ${Number(info.x_mm).toFixed(1)} · Y ${Number(info.y_mm).toFixed(1)} · Z ${Number(info.z_mm).toFixed(1)} mm${snapSuffix}`;
  if (coordHudKindEl) coordHudKindEl.textContent = kindText;
  if (coordHudXyzEl) coordHudXyzEl.textContent = xyzText;
  if (!coordHudKindEl && !coordHudXyzEl) {
    coordHudEl.textContent = `${kindText} ${xyzText}`.trim();
  }
  coordHudEl.hidden = false;
  const rect = stageEl.getBoundingClientRect();
  const relX = Number(info.clientX) - rect.left;
  const relY = Number(info.clientY) - rect.top;
  const hudW = coordHudEl.offsetWidth || 210;
  const hudH = coordHudEl.offsetHeight || 28;
  let left = relX + 16;
  let top = relY + 18;
  if (left + hudW > rect.width - 8) left = relX - hudW - 14;
  if (top + hudH > rect.height - 8) top = relY - hudH - 14;
  left = Math.max(8, Math.min(Math.max(8, rect.width - hudW - 8), left));
  top = Math.max(8, Math.min(Math.max(8, rect.height - hudH - 8), top));
  coordHudEl.style.left = `${left.toFixed(1)}px`;
  coordHudEl.style.top = `${top.toFixed(1)}px`;
}

function render() {
  if (!isStageVisible()) return;
  gizmo.updateCameraFacing();
  renderer.render(scene, eye);
  updateFloatingOverlay();
}

function resize() {
  if (!view) return;
  const w = view.clientWidth;
  const h = view.clientHeight;
  if (!w || !h) return;
  renderer.setSize(w, h);
  eye.aspect = w / h;
  eye.updateProjectionMatrix();
  rescaleAllSprites();
  render();
}

function setStatusPill(kind, text) {
  if (!statusPill) return;
  statusPill.className = kind ? `twin-status-pill ${kind}` : "twin-status-pill";
  statusPill.textContent = text;
}

function showNotice(kind, text) {
  if (!box) return;
  box.className = `notice twin-toast ${kind}`;
  box.textContent = text;
  box.hidden = !text;
}

function tableZOf(d) {
  if (Number.isFinite(d.table_z_mm)) return Number(d.table_z_mm);
  const t = d.base_target && d.base_target.table_z_mm;
  return Number.isFinite(t) ? t : d.box[2][0] - 30;
}

function shapeOf(long, short, h, round) {
  if (!round) return new THREE.BoxGeometry(long, short, h);
  const r = (long + short) / 4;
  return new THREE.CylinderGeometry(r, r, h, 32).rotateX(Math.PI / 2);
}

function tubeSegment(p0, p1, radius, material) {
  const delta = new THREE.Vector3().subVectors(p1, p0);
  const len = delta.length();
  if (len < 0.1) return null;
  const cyl = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, len, 10), material);
  cyl.position.copy(p0).addScaledVector(delta, 0.5);
  cyl.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), delta.normalize());
  return cyl;
}

function photoUrl(name, frame) {
  return `/api/image/${name}?t=${Date.now()}&frame=${encodeURIComponent(frame || "")}`;
}

function linkFrames(dh, q) {
  const frames = [new THREE.Matrix4()];
  dh.forEach(([a, alpha, d], i) => {
    const t = (q[i] * Math.PI) / 180;
    const cq = Math.cos(t);
    const sq = Math.sin(t);
    const ca = Math.cos(alpha);
    const sa = Math.sin(alpha);
    const step = new THREE.Matrix4().set(
      cq, -sq * ca, sq * sa, a * cq,
      sq, cq * ca, -cq * sa, a * sq,
      0, sa, ca, d,
      0, 0, 0, 1,
    );
    frames.push(frames[frames.length - 1].clone().multiply(step));
  });
  return frames;
}

const TABLE_THICKNESS_MM = 40;

function buildTable(d, z0) {
  const x = d.table?.x_mm || [d.box[0][0], d.box[0][1]];
  const y = d.table?.y_mm || [d.box[1][0], d.box[1][1]];
  const w = x[1] - x[0];
  const h = y[1] - y[0];
  const cx = (x[0] + x[1]) / 2;
  const cy = (y[0] + y[1]) / 2;
  const slab = new THREE.Mesh(new THREE.BoxGeometry(w, h, TABLE_THICKNESS_MM), mat("#eeeff1", { roughness: 0.95 }));
  slab.position.set(cx, cy, z0 - TABLE_THICKNESS_MM / 2 - 0.8);
  const edge = new THREE.LineSegments(new THREE.EdgesGeometry(slab.geometry), new THREE.LineBasicMaterial({ color: "#85868c" }));
  edge.position.copy(slab.position);
  const points = [];
  for (let gx = Math.ceil(x[0] / 100) * 100; gx <= x[1]; gx += 100) points.push(new THREE.Vector3(gx, y[0], z0), new THREE.Vector3(gx, y[1], z0));
  for (let gy = Math.ceil(y[0] / 100) * 100; gy <= y[1]; gy += 100) points.push(new THREE.Vector3(x[0], gy, z0), new THREE.Vector3(x[1], gy, z0));
  const grid = new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(points), new THREE.LineBasicMaterial({ color: "#cdced3" }));
  worldGroup.add(slab, edge, grid);
  if (d.table) worldGroup.add(label(`작업대 ${Math.round(w)} × ${Math.round(h)} mm`, new THREE.Vector3(x[1] - 110, y[0], z0 + 14), COLORS.ws, 13));
}

function buildWorkspace(d, z0) {
  const [x, y, z] = d.box;
  const corners = [[x[0], y[0]], [x[1], y[0]], [x[1], y[1]], [x[0], y[1]], [x[0], y[0]]];
  worldGroup.add(line(corners.map(([a, b]) => new THREE.Vector3(a, b, z[0])), COLORS.ws, true));
  worldGroup.add(line(corners.map(([a, b]) => new THREE.Vector3(a, b, z[1])), COLORS.ws, true));
  corners.slice(0, 4).forEach(([a, b]) => {
    worldGroup.add(line([new THREE.Vector3(a, b, z[0]), new THREE.Vector3(a, b, z[1])], COLORS.ws, true));
  });
  worldGroup.add(label("작업 범위", new THREE.Vector3(x[1], y[1], z[1] + 28), COLORS.ws, 13));
  buildTable(d, z0);
  worldGroup.add(new THREE.AxesHelper(180), label("로봇 베이스 (0, 0, 0)", new THREE.Vector3(0, -110, 75), COLORS.robot, 13));
}

function buildPrecisionGrid(d, z0) {
  disposeGroup(precisionGridGroup);
  precisionGridGroup.visible = precisionGridEnabled;
  if (!d || !Array.isArray(d.box) || d.box.length < 3 || !Array.isArray(d.box[0]) || !Array.isArray(d.box[1])) return;
  const x0 = Math.min(Number(d.box[0][0]), Number(d.box[0][1]));
  const x1 = Math.max(Number(d.box[0][0]), Number(d.box[0][1]));
  const y0 = Math.min(Number(d.box[1][0]), Number(d.box[1][1]));
  const y1 = Math.max(Number(d.box[1][0]), Number(d.box[1][1]));
  if (![x0, x1, y0, y1, z0].every(Number.isFinite)) return;

  const gz = z0 + 0.9;
  const minorPos = [];
  const majorPos = [];

  const ixStart = Math.ceil(x0 / PRECISION_GRID_MM);
  const ixEnd = Math.floor(x1 / PRECISION_GRID_MM);
  for (let ix = ixStart; ix <= ixEnd; ix += 1) {
    const gx = ix * PRECISION_GRID_MM;
    const dst = gx % PRECISION_GRID_MAJOR_MM === 0 ? majorPos : minorPos;
    dst.push(gx, y0, gz, gx, y1, gz);
  }

  const iyStart = Math.ceil(y0 / PRECISION_GRID_MM);
  const iyEnd = Math.floor(y1 / PRECISION_GRID_MM);
  for (let iy = iyStart; iy <= iyEnd; iy += 1) {
    const gy = iy * PRECISION_GRID_MM;
    const dst = gy % PRECISION_GRID_MAJOR_MM === 0 ? majorPos : minorPos;
    dst.push(x0, gy, gz, x1, gy, gz);
  }

  if (minorPos.length > 0) {
    const minorGeo = new THREE.BufferGeometry();
    minorGeo.setAttribute("position", new THREE.Float32BufferAttribute(minorPos, 3));
    const minorLines = new THREE.LineSegments(
      minorGeo,
      new THREE.LineBasicMaterial({ color: "#94a3b8", transparent: true, opacity: 0.45 }),
    );
    minorLines.renderOrder = 2;
    precisionGridGroup.add(minorLines);
  }

  if (majorPos.length > 0) {
    const majorGeo = new THREE.BufferGeometry();
    majorGeo.setAttribute("position", new THREE.Float32BufferAttribute(majorPos, 3));
    const majorLines = new THREE.LineSegments(
      majorGeo,
      new THREE.LineBasicMaterial({ color: "#475569", transparent: true, opacity: 0.78 }),
    );
    majorLines.renderOrder = 3;
    precisionGridGroup.add(majorLines);
  }

  const border = line(
    [
      new THREE.Vector3(x0, y0, gz + 0.1),
      new THREE.Vector3(x1, y0, gz + 0.1),
      new THREE.Vector3(x1, y1, gz + 0.1),
      new THREE.Vector3(x0, y1, gz + 0.1),
      new THREE.Vector3(x0, y0, gz + 0.1),
    ],
    "#0f6c80",
    false,
    { opacity: 0.9, renderOrder: 4 },
  );
  precisionGridGroup.add(border);

  const tickOpts = { bg: "rgba(255,255,255,0.88)", padX: 10, minW: 36, renderOrder: 10 };
  const mxStart = Math.ceil(x0 / 50);
  const mxEnd = Math.floor(x1 / 50);
  for (let mx = mxStart; mx <= mxEnd; mx += 1) {
    const gx = mx * 50;
    precisionGridGroup.add(label(String(gx), new THREE.Vector3(gx, y0 - 26, gz + 2), "#334155", 10, tickOpts));
  }
  const myStart = Math.ceil(y0 / 50);
  const myEnd = Math.floor(y1 / 50);
  for (let my = myStart; my <= myEnd; my += 1) {
    const gy = my * 50;
    precisionGridGroup.add(label(String(gy), new THREE.Vector3(x0 - 30, gy, gz + 2), "#334155", 10, tickOpts));
  }
  precisionGridGroup.add(
    label("X", new THREE.Vector3(x1 + 26, y0 - 26, gz + 2), "#0f6c80", 11, tickOpts),
    label("Y", new THREE.Vector3(x0 - 30, y1 + 24, gz + 2), "#0f6c80", 11, tickOpts),
  );
}

function buildIkReachOverlay(d, z0) {
  disposeGroup(ikReachGroup);
  ikReachGroup.visible = ikReachVisible;
  const rmap = d?.ik_reach_map;
  const metrics = computeIkOverlayMetrics(rmap, 16);
  if (!metrics) return;
  const { cols, rows, xMin, xMax, yMin, yMax, spanX, spanY, width: w, height: h } = metrics;
  const canvas = document.createElement("canvas");
  canvas.width = w;
  canvas.height = h;
  const ctx = canvas.getContext("2d");

  // Diagonal red hatch pattern for unreachable cells
  const hatch = document.createElement("canvas");
  hatch.width = 16;
  hatch.height = 16;
  const hctx = hatch.getContext("2d");
  hctx.fillStyle = "rgba(220, 38, 38, 0.14)";
  hctx.fillRect(0, 0, 16, 16);
  hctx.strokeStyle = "rgba(220, 38, 38, 0.34)";
  hctx.lineWidth = 2.2;
  hctx.beginPath();
  hctx.moveTo(-4, 16);
  hctx.lineTo(16, -4);
  hctx.moveTo(4, 24);
  hctx.lineTo(24, 4);
  hctx.stroke();
  const pattern = ctx.createPattern(hatch, "repeat");

  const isUnreach = (c, r) => {
    if (c < 0 || c >= cols || r < 0 || r >= rows) return false;
    return Number(rmap.reachable[r * cols + c]) === 0;
  };

  // Each cell (c, r) maps to its exact clipped world span so overlay aligns 1:1 with isPointReachableInMap
  ctx.fillStyle = pattern;
  for (let r = 0; r < rows; r += 1) {
    for (let c = 0; c < cols; c += 1) {
      if (!isUnreach(c, r)) continue;
      const rect = computeIkOverlayCellRect(c, r, rmap, metrics);
      if (rect && rect.w > 0 && rect.h > 0) {
        ctx.fillRect(rect.x, rect.y, rect.w, rect.h);
      }
    }
  }

  // Crisp boundary stroke along edges separating unreachable (0) from reachable (1) cells
  ctx.strokeStyle = "rgba(220, 38, 38, 0.72)";
  ctx.lineWidth = 2.5;
  ctx.beginPath();
  for (let r = 0; r < rows; r += 1) {
    for (let c = 0; c < cols; c += 1) {
      if (!isUnreach(c, r)) continue;
      const rect = computeIkOverlayCellRect(c, r, rmap, metrics);
      if (!rect || rect.w <= 0 || rect.h <= 0) continue;
      const { x: cx, y: cy, w: cw, h: ch } = rect;
      if (c > 0 && !isUnreach(c - 1, r)) { ctx.moveTo(cx, cy); ctx.lineTo(cx, cy + ch); }
      if (c < cols - 1 && !isUnreach(c + 1, r)) { ctx.moveTo(cx + cw, cy); ctx.lineTo(cx + cw, cy + ch); }
      if (r < rows - 1 && !isUnreach(c, r + 1)) { ctx.moveTo(cx, cy); ctx.lineTo(cx + cw, cy); }
      if (r > 0 && !isUnreach(c, r - 1)) { ctx.moveTo(cx, cy + ch); ctx.lineTo(cx + cw, cy + ch); }
    }
  }
  ctx.stroke();

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.minFilter = THREE.LinearFilter;
  tex.magFilter = THREE.LinearFilter;
  const plane = new THREE.Mesh(
    new THREE.PlaneGeometry(spanX, spanY),
    new THREE.MeshBasicMaterial({
      map: tex,
      transparent: true,
      depthWrite: false,
      side: THREE.DoubleSide,
    }),
  );
  plane.position.set((xMin + xMax) * 0.5, (yMin + yMax) * 0.5, z0 + 0.5);
  plane.renderOrder = 1;
  ikReachGroup.add(plane);
}

async function loadModel() {
  if (model) return model;
  let reply;
  try {
    reply = await (await fetch("/api/twin/robot")).json();
  } catch {
    return null;
  }
  if (!reply || !reply.ok) return null;
  const links = reply.links.map((l, i) => {
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute(l.v, 3));
    g.setIndex(l.f);
    g.computeVertexNormals();
    const m = new THREE.Mesh(g, mat(ROBOT_LINK_COLORS[i], { metalness: 0.05, roughness: 0.5 }));
    m.matrixAutoUpdate = false;
    return m;
  });
  ROBOT_CAP_RING.x_mm.forEach((x) => {
    const ring = new THREE.Mesh(new THREE.RingGeometry(ROBOT_CAP_RING.inner_mm, ROBOT_CAP_RING.outer_mm, 40), mat(ROBOT_ORANGE));
    ring.position.set(x, 0, ROBOT_CAP_RING.z_mm);
    links[ROBOT_CAP_RING.link].add(ring);
  });
  robotLinksGroup.add(...links);
  model = { dh: reply.dh, links };
  return model;
}

function addGripper(g) {
  const group = new THREE.Group();
  const r = g.open_mm / 2;
  const len = g.jaw_length_mm;
  const bodyLen = Math.min(g.body_length_mm ?? Infinity, g.length_mm - len);
  const holderLen = Math.max(4, g.length_mm - len - bodyLen);
  const overhang = g.arm_overhang_mm ?? 0;
  const arms = [];
  group.matrixAutoUpdate = false;
  if (g.length_mm > len) {
    const bodyR = (g.body_diameter_mm ?? g.closed_mm + 2 * g.thick_mm) / 2;
    const baseR = (g.base_diameter_mm ?? 2 * bodyR) / 2;
    const baseLen = Math.min(g.base_length_mm ?? 0, bodyLen);
    [[baseR, baseLen, 0], [bodyR, bodyLen - baseLen, baseLen]].forEach(([radius, height, start]) => {
      if (height <= 0) return;
      const part = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, height, 24), mat(COLORS.body));
      part.rotation.x = Math.PI / 2;
      part.position.z = -g.length_mm + start + height / 2;
      group.add(part);
    });
  }
  for (let n = 0; n < 3; n += 1) {
    const arm = new THREE.Group();
    arm.rotation.z = (-(g.jaw_offset_deg + n * 120) * Math.PI) / 180;
    const jaw = new THREE.Mesh(new THREE.BoxGeometry(g.thick_mm, g.width_mm, len), mat(COLORS.jaw));
    jaw.position.set(r + g.thick_mm / 2, 0, -len / 2);
    const footLen = g.thick_mm + 2 * overhang;
    const foot = new THREE.Mesh(new THREE.BoxGeometry(footLen, g.width_mm * 1.5, holderLen), mat(COLORS.body));
    foot.position.set(r + g.thick_mm / 2, 0, -len - holderLen / 2);
    const link = new THREE.Mesh(new THREE.BoxGeometry(1, g.width_mm, g.width_mm), mat(COLORS.body));
    const linkBase = new THREE.Vector2(g.closed_mm / 2 + g.thick_mm, -len - holderLen - g.width_mm);
    const linkEndZ = -len - holderLen / 2;
    const guide = line([new THREE.Vector3(), new THREE.Vector3(r, 0, 0)], COLORS.guide);
    arm.add(jaw, foot, link, guide);
    arms.push({ jaw, foot, link, linkBase, linkEndZ, guide });
    group.add(arm);
  }
  [g.open_mm, g.closed_mm].forEach((d) => {
    const ring = [];
    for (let k = 0; k <= 48; k += 1) {
      ring.push(new THREE.Vector3((d / 2) * Math.cos((k * Math.PI) / 24), (d / 2) * Math.sin((k * Math.PI) / 24), 0));
    }
    group.add(line(ring, COLORS.guide));
  });
  group.add(label("그리퍼", new THREE.Vector3(0, 0, -g.length_mm / 2), COLORS.jaw, 12));
  robotAttachGroup.add(group);
  gripper = { group, tip: new THREE.Matrix4().set(...g.tip.flat()), arms, shape: g };
  setJaws(r);
}

function setJaws(r) {
  if (!gripper) return;
  const g = gripper.shape;
  const open = g.open_mm / 2;
  const clampedR = Math.max(g.closed_mm / 2, Math.min(open, r));
  currentJawR = clampedR;
  gripper.arms.forEach(({ jaw, foot, link, linkBase, linkEndZ, guide }) => {
    jaw.position.x = clampedR + g.thick_mm / 2;
    foot.position.x = clampedR + g.thick_mm / 2;
    const dx = foot.position.x - linkBase.x;
    const dz = linkEndZ - linkBase.y;
    link.scale.x = Math.hypot(dx, dz);
    link.position.set(linkBase.x + dx / 2, 0, linkBase.y + dz / 2);
    link.rotation.y = -Math.atan2(dz, dx);
    guide.scale.x = clampedR / open;
  });
}

function buildRobotAttachments(d) {
  disposeGroup(robotAttachGroup);
  gripper = null;
  wristCam = null;
  tool = new THREE.Mesh(new THREE.SphereGeometry(9, 18, 14), mat(COLORS.tool));
  robotAttachGroup.add(tool);
  const canShowLinks = Boolean(model && (d.current_joints || d.home_joints));
  robotLinksGroup.visible = canShowLinks;
  if (canShowLinks && d.gripper) addGripper(d.gripper);
}

function alignWristCamera(matrix, lens, right, flange) {
  const inverse = flange.clone().invert();
  const at = lens.clone().applyMatrix4(inverse);
  const side = right.clone().transformDirection(inverse);
  if (Math.abs(at.x) < Math.abs(at.y)) at.x = 0;
  else at.y = 0;
  const width = Math.abs(side.x) >= Math.abs(side.y)
    ? new THREE.Vector3(Math.sign(side.x), 0, 0)
    : new THREE.Vector3(0, Math.sign(side.y), 0);
  const axis = new THREE.Vector3(0, 0, 1);
  at.z -= CAMERA_BODY_MM.height / 2;
  matrix.makeBasis(width, new THREE.Vector3().crossVectors(axis, width), axis).setPosition(at).premultiply(flange);
}

function buildCamera(d, z0, buildStamp) {
  wristCam = null;
  cameraRangeGroup = null;
  seen = [];
  photoMesh = null;
  cut = null;
  const cam = d.camera;
  if (!cam) return;
  const p = v3(cam.position);
  const look = v3(cam.look).normalize();
  const down = v3(cam.up).negate().normalize();
  const right = new THREE.Vector3().crossVectors(down, look).normalize();
  const tv = Math.tan((cam.fov_deg * Math.PI) / 360);
  const th = tv * cam.aspect;
  const ray = (a, b) => look.clone().addScaledVector(right, a * th).addScaledVector(down, b * tv);
  const corners = [[-1, -1], [1, -1], [1, 1], [-1, 1]];
  const onTable = corners.every(([a, b]) => ray(a, b).z < -0.05);
  const hit = (a, b) => {
    const r = ray(a, b);
    return p.clone().addScaledVector(r, onTable ? (z0 - p.z) / r.z : 400);
  };
  const c = seen = corners.map(([a, b]) => hit(a, b));
  cameraRangeGroup = new THREE.Group();
  cameraRangeGroup.visible = cameraRangeVisible;
  const range = {
    sides: c.map((q) => line([p, q], COLORS.camera, false, { opacity: 0.45 })),
    rim: line([...c, c[0]], COLORS.camera),
    text: label("촬영 범위", c[3].clone().add(new THREE.Vector3(0, 0, 12)), COLORS.camera, 12),
    floorZ: z0,
  };
  cameraRangeGroup.add(...range.sides, range.rim, range.text);
  worldGroup.add(cameraRangeGroup);
  if (onTable && d.photo) addPhoto(d.photo, hit, d.photo_fill, d.frame_id, buildStamp);
  const body = new THREE.Mesh(new THREE.BoxGeometry(CAMERA_BODY_MM.width, CAMERA_BODY_MM.thickness, CAMERA_BODY_MM.height), mat(COLORS.cameraBody, { roughness: 0.55 }));
  body.matrixAutoUpdate = false;
  body.matrix.makeBasis(right, down, look).setPosition(p.clone().addScaledVector(look, -CAMERA_BODY_MM.height / 2));
  const text = label(cam.on_wrist ? "카메라 (손목)" : "카메라 (고정)", p.clone().add(new THREE.Vector3(0, 0, CAMERA_BODY_MM.height + 28)), COLORS.camera, 13);
  if (cam.on_wrist && model && d.home_joints) {
    robotAttachGroup.add(body, text);
    const frames = linkFrames(model.dh, d.home_joints);
    alignWristCamera(body.matrix, p, right, frames[5].clone().copyPosition(frames[6]));
    const inverse = frames[5].clone().invert();
    wristCam = {
      body,
      text,
      local: inverse.clone().multiply(body.matrix),
      range: {
        ...range,
        lens: p.clone().applyMatrix4(inverse),
        rays: corners.map(([a, b]) => ray(a, b).applyMatrix3(new THREE.Matrix3().setFromMatrix4(inverse))),
      },
    };
  } else {
    worldGroup.add(body, text);
  }
}

function addPhoto(name, hit, fill, frame, buildStamp) {
  const n = 8;
  const positions = [];
  const uvs = [];
  const index = [];
  for (let j = 0; j <= n; j += 1) {
    for (let i = 0; i <= n; i += 1) {
      const q = hit(-1 + (2 * i) / n, -1 + (2 * j) / n);
      positions.push(q.x, q.y, q.z + 0.6);
      uvs.push(i / n, 1 - j / n);
    }
  }
  for (let j = 0; j < n; j += 1) {
    for (let i = 0; i < n; i += 1) {
      const a = j * (n + 1) + i;
      const b = a + n + 1;
      index.push(a, b, a + 1, a + 1, b, b + 1);
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
  g.setAttribute("uv", new THREE.Float32BufferAttribute(uvs, 2));
  g.setIndex(index);
  const map = new THREE.TextureLoader().load(photoUrl(name, frame), (tex) => {
    if (buildStamp !== drawn) {
      tex.dispose();
      return;
    }
    render();
  });
  map.colorSpace = THREE.SRGBColorSpace;
  photoMesh = new THREE.Mesh(
    g,
    new THREE.MeshBasicMaterial({ map, side: THREE.DoubleSide, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 }),
  );
  worldGroup.add(photoMesh);
  if (!fill) return;
  const alphaMap = new THREE.TextureLoader().load(photoUrl("mask", frame), (tex) => {
    if (buildStamp !== drawn) {
      tex.dispose();
      return;
    }
    render();
  });
  const makeOverlay = (look, lift) => new THREE.Mesh(
    g.clone(),
    new THREE.MeshBasicMaterial({ ...look, alphaMap, alphaTest: 0.5, side: THREE.DoubleSide, polygonOffset: true, polygonOffsetFactor: lift, polygonOffsetUnits: lift }),
  );
  cut = { hole: makeOverlay({ color: fill }, -4), patch: makeOverlay({ map }, -6), alphaMap };
  cut.patch.matrixAutoUpdate = false;
  worldGroup.add(cut.hole, cut.patch);
}

function placeTool(pose, what) {
  if (!tool) return;
  tool.visible = Boolean(pose);
  if (!pose) return;
  tool.position.set(pose[0], pose[1], pose[2]);
  if (tool.userData.text && tool.userData.what === what) {
    tool.userData.text.position.set(pose[0], pose[1], pose[2] + 68);
    return;
  }
  if (tool.userData.text) {
    robotAttachGroup.remove(tool.userData.text);
    tool.userData.text.material.map?.dispose();
    tool.userData.text.material.dispose();
  }
  tool.userData.text = label(`${gripper ? "손가락 끝" : "툴 끝"} · ${what}`, new THREE.Vector3(pose[0], pose[1], pose[2] + 68), COLORS.tool, 13);
  robotAttachGroup.add(tool.userData.text);
  tool.userData.what = what;
}

function moveCameraRange(range, frame) {
  const turn = new THREE.Matrix3().setFromMatrix4(frame);
  const lens = range.lens.clone().applyMatrix4(frame).toArray();
  const rays = range.rays.map((r) => r.clone().applyMatrix3(turn).toArray());
  const { points, onFloor } = cameraRangeEnds(lens, rays, range.floorZ);
  const write = (l, list) => {
    list.forEach((point, i) => l.geometry.attributes.position.setXYZ(i, ...point));
    l.geometry.attributes.position.needsUpdate = true;
    l.geometry.computeBoundingSphere();
  };
  range.sides.forEach((l, i) => write(l, [lens, points[i]]));
  write(range.rim, [...points, points[0]]);
  range.text.visible = onFloor;
  range.text.position.set(points[3][0], points[3][1], points[3][2] + 12);
}

function setJoints(q, what) {
  if (!model || !Array.isArray(q) || q.length < 6) return;
  liveDisplayJoints = q.slice(0, 6).map(Number);
  const frames = linkFrames(model.dh, q);
  model.links.forEach((m, i) => {
    m.matrix.copy(frames[i]);
    m.matrixWorldNeedsUpdate = true;
  });
  const end = frames[6].clone();
  if (gripper) {
    gripper.group.matrix.copy(end.multiply(gripper.tip));
    gripper.group.matrixWorldNeedsUpdate = true;
  }
  if (wristCam) {
    wristCam.body.matrix.multiplyMatrices(frames[5], wristCam.local);
    wristCam.body.matrixWorldNeedsUpdate = true;
    wristCam.text.position.setFromMatrixPosition(wristCam.body.matrix).z += 74;
    moveCameraRange(wristCam.range, frames[5]);
  }
  tipFrame.copy(end);
  const p = new THREE.Vector3().setFromMatrixPosition(end);
  placeTool([p.x, p.y, p.z], what);
}

function placePatch(boxNow, homeInv) {
  if (!cut) return;
  if (boxNow && homeInv) cut.patch.matrix.multiplyMatrices(boxNow, homeInv);
  else cut.patch.matrix.identity();
  cut.patch.matrixWorldNeedsUpdate = true;
}

function resetObjectsToHome() {
  heldById.forEach((entry) => {
    entry.mesh.position.copy(entry.at);
    entry.mesh.quaternion.setFromEuler(new THREE.Euler(0, 0, entry.yaw));
    entry.text.position.copy(entry.at).z += entry.up;
    if (entry.badge) entry.badge.position.copy(entry.at).z += entry.up + 28;
  });
  if (cut) placePatch(null, null);
}

function buildObjects() {
  disposeGroup(objectsGroup);
  objectMeshes = [];
  heldById = new Map();
  if (!data || !Array.isArray(data.objects)) return;

  const orderMap = new Map();
  queuedObjectIds.forEach((id, idx) => {
    const key = String(id);
    if (!orderMap.has(key)) orderMap.set(key, []);
    orderMap.get(key).push(idx + 1);
  });

  data.objects.forEach((o) => {
    const oid = String(o.id ?? `obj_${o.no ?? Math.random()}`);
    const objNorm = { ...o, id: oid };
    const h = Math.max(5, Number(o.height_mm || (o.z_top_mm - floorZ) || 35));
    const zBase = computeObjectZBase(Number(o.height_mm) > 0 ? objNorm : { ...objNorm, height_mm: h }, floorZ);
    const longMm = Number(o.long_mm ?? (o.size_mm || 40) * 1.4);
    const shortMm = Number(o.short_mm ?? (o.size_mm || 40) * 0.7);
    const isSelected = selectedObjectId === oid;
    const isTarget = Boolean(o.target) || isSelected;
    const color = isSelected ? COLORS.selected : isTarget ? COLORS.target : COLORS.other;
    const geom = shapeOf(longMm, shortMm, h, Boolean(o.round));
    const meshMat = mat(color, {
      transparent: !isTarget,
      opacity: isTarget ? 1 : 0.88,
      emissive: isSelected ? "#c2410c" : "#000000",
      emissiveIntensity: isSelected ? 0.28 : 0,
    });
    const m = new THREE.Mesh(geom, meshMat);
    m.position.set(o.x_mm, o.y_mm, zBase + h * 0.5);
    m.rotation.z = ((Number(o.yaw_deg || 0)) * Math.PI) / 180;
    m.userData.pickObject = objNorm;
    m.updateMatrix();
    objectsGroup.add(m);
    objectMeshes.push(m);

    if (isSelected) {
      const outline = new THREE.LineSegments(
        new THREE.EdgesGeometry(geom),
        new THREE.LineBasicMaterial({ color: "#fbbf24", depthTest: false }),
      );
      outline.renderOrder = 9;
      m.add(outline);
    }

    const scoreTxt = typeof o.score === "number" && o.score < 0.999 ? ` ${o.score.toFixed(2)}` : "";
    const labelText = isSelected ? `선택 · ${o.class}` : o.target ? `목표 · ${o.class}${scoreTxt}` : o.class;
    const text = label(labelText, new THREE.Vector3(o.x_mm, o.y_mm, zBase + h + 24), color, isTarget ? 15 : 13);
    objectsGroup.add(text);

    let badge = null;
    const seqs = orderMap.get(oid);
    if (seqs && seqs.length > 0) {
      badge = label(seqs.length === 1 ? String(seqs[0]) : seqs.join(","), new THREE.Vector3(o.x_mm, o.y_mm, zBase + h + 58), "#ffffff", 20, {
        circle: true,
        bg: isSelected ? COLORS.selected : COLORS.queueBg,
        renderOrder: 18,
      });
      objectsGroup.add(badge);
    }

    heldById.set(oid, {
      obj: objNorm,
      mesh: m,
      text,
      badge,
      at: m.position.clone(),
      yaw: m.rotation.z,
      up: h * 0.5 + 24,
      height: h,
      homeMat: m.matrix.clone(),
      homeInv: m.matrix.clone().invert(),
      isLegacyTarget: Boolean(o.target),
    });
  });
}

function requestStepModel(id) {
  if (stepModels.has(id)) return;
  stepModels.set(id, null);
  fetch(`/api/twin/step_model?id=${encodeURIComponent(id)}`)
    .then((r) => r.json())
    .then((reply) => {
      if (!reply.ok) throw new Error(reply.reason);
      const geom = new THREE.BufferGeometry();
      geom.setAttribute("position", new THREE.Float32BufferAttribute(reply.v, 3));
      geom.setIndex(reply.f);
      geom.computeVertexNormals();
      stepModels.set(id, { geom, edges: new THREE.EdgesGeometry(geom, 30) });
      buildObstacles();
      render();
    })
    .catch((error) => {
      stepModels.delete(id);
      showNotice("fail", error.message || "STEP 물체의 모양을 불러오지 못했습니다.");
    });
}

function buildObstacles() {
  disposeGroup(obstaclesGroup);
  obstacleMeshes = [];
  obstacleVisuals = new Map();
  if (!data || !Array.isArray(data.obstacles)) return;

  data.obstacles.forEach((obs) => {
    const isAuto = obs.source !== "manual";
    const isCyl = obs.kind === "cylinder";
    const isEnabled = obs.enabled !== false;
    const isSelected = selectedObstacleId === obs.id;
    const isColliding = collidingIds.has(obs.id);
    const wx = Math.max(5, Number(obs.width_x_mm || 80));
    const wy = isCyl ? wx : Math.max(5, Number(obs.width_y_mm || 80));
    const h = Math.max(10, Number(obs.height_mm || 60));
    const zb = Number(obs.z_base_mm ?? floorZ);
    const yawRad = ((Number(obs.yaw_deg || 0)) * Math.PI) / 180;

    if (obs.model) requestStepModel(obs.model);
    const stepModel = obs.model ? stepModels.get(obs.model) : null;
    const geom = stepModel
      ? stepModel.geom.clone().translate(0, 0, -h * 0.5)
      : isCyl
      ? new THREE.CylinderGeometry(wx * 0.5, wx * 0.5, h, 32).rotateX(Math.PI / 2)
      : new THREE.BoxGeometry(wx, wy, h);

    const baseColor = isColliding
      ? COLORS.blockedPath
      : isSelected
        ? COLORS.obsManualSel
        : isAuto
          ? COLORS.obsAuto
          : COLORS.obsManual;
    const opacity = !isEnabled ? 0.14 : isAuto ? (isColliding ? 0.72 : 0.44) : 0.88;
    const meshMat = mat(baseColor, {
      transparent: opacity < 0.99,
      opacity,
      roughness: isAuto ? 0.75 : 0.48,
      emissive: isColliding ? "#dc2626" : isSelected ? "#b45309" : "#000000",
      emissiveIntensity: isColliding ? 0.45 : isSelected ? 0.2 : 0,
      depthWrite: isEnabled && !isAuto,
    });
    const m = new THREE.Mesh(geom, meshMat);
    m.position.set(Number(obs.x_mm), Number(obs.y_mm), zb + h * 0.5);
    m.rotation.z = yawRad;
    m.userData.obstacle = obs;
    m.updateMatrixWorld();
    obstaclesGroup.add(m);
    if (isEnabled && stepModel) {
      const grab = new THREE.Mesh(
        new THREE.BoxGeometry(Number(obs.width_x_mm), Number(obs.width_y_mm), h),
        new THREE.MeshBasicMaterial({ visible: false }),
      );
      grab.userData.obstacle = obs;
      m.add(grab);
      obstacleMeshes.push(grab);
    } else if (isEnabled) {
      obstacleMeshes.push(m);
    }

    const edgeColor = isColliding ? COLORS.blockedPath : isAuto ? COLORS.obsAutoEdge : COLORS.obsEdge;
    const edge = new THREE.LineSegments(
      stepModel ? stepModel.edges.clone().translate(0, 0, -h * 0.5) : new THREE.EdgesGeometry(geom),
      new THREE.LineBasicMaterial({ color: edgeColor, transparent: !isEnabled, opacity: isEnabled ? 0.95 : 0.35 }),
    );
    edge.position.copy(m.position);
    edge.rotation.z = yawRad;
    obstaclesGroup.add(edge);

    let warnBox = null;
    if (isColliding) {
      const warnGeom = isCyl
        ? new THREE.CylinderGeometry(wx * 0.5 + 5, wx * 0.5 + 5, h + 6, 32).rotateX(Math.PI / 2)
        : new THREE.BoxGeometry(wx + 10, wy + 10, h + 6);
      warnBox = new THREE.LineSegments(
        new THREE.EdgesGeometry(warnGeom),
        new THREE.LineBasicMaterial({ color: "#ef4444", transparent: true, opacity: 0.95, depthTest: false }),
      );
      warnBox.position.copy(m.position);
      warnBox.rotation.z = yawRad;
      warnBox.renderOrder = 14;
      obstaclesGroup.add(warnBox);
    }

    if (isEnabled) {
      const tagColor = isColliding ? "#991b1b" : isAuto ? "#334155" : "#312e81";
      const tagBg = isColliding ? "rgba(254,226,226,0.95)" : "rgba(255,255,255,0.86)";
      obstaclesGroup.add(
        label(obs.label || obs.id, new THREE.Vector3(Number(obs.x_mm), Number(obs.y_mm), zb + h + 20), tagColor, 12, { bg: tagBg }),
      );
    }

    obstacleVisuals.set(obs.id, { mesh: m, edge, warnBox, baseOpacity: opacity });
  });
}

function buildMarkers() {
  disposeGroup(markersGroup);
  viaPointMeshes = [];
  directTargetMesh = null;

  if (directTarget) {
    const dtPos = new THREE.Vector3(directTarget.x_mm, directTarget.y_mm, directTarget.z_mm);
    const sphere = new THREE.Mesh(
      new THREE.SphereGeometry(12, 20, 14),
      mat(COLORS.direct, { emissive: "#0369a1", emissiveIntensity: 0.35 }),
    );
    sphere.position.copy(dtPos);
    sphere.userData.directTarget = true;
    directTargetMesh = sphere;
    markersGroup.add(sphere);
    const dropLen = dtPos.z - floorZ;
    if (Math.abs(dropLen) > 2) {
      markersGroup.add(line([dtPos, new THREE.Vector3(dtPos.x, dtPos.y, floorZ)], COLORS.direct, true, { dashSize: 10, gapSize: 7 }));
    }
    const ring = [];
    for (let i = 0; i <= 32; i += 1) {
      const a = (i / 32) * Math.PI * 2;
      ring.push(new THREE.Vector3(dtPos.x + Math.cos(a) * 18, dtPos.y + Math.sin(a) * 18, floorZ + 1.5));
    }
    markersGroup.add(line(ring, COLORS.direct));
    markersGroup.add(label("이동 목표", new THREE.Vector3(dtPos.x, dtPos.y, dtPos.z + 28), "#0369a1", 13));
  }

  if (viaPoints.length > 0) {
    if (viaPoints.length > 1) {
      markersGroup.add(line(viaPoints.map((p) => new THREE.Vector3(p.x_mm, p.y_mm, p.z_mm)), COLORS.via, true, { dashSize: 12, gapSize: 8 }));
    }
    viaPoints.forEach((vp, idx) => {
      const pos = new THREE.Vector3(vp.x_mm, vp.y_mm, vp.z_mm);
      const isSel = idx === selectedViaIndex || (selectedViaIndex < 0 && idx === viaPoints.length - 1);
      const s = new THREE.Mesh(
        new THREE.SphereGeometry(isSel ? 13 : 10, 18, 12),
        mat(isSel ? "#6d28d9" : COLORS.via, { emissive: isSel ? "#5b21b6" : "#000000", emissiveIntensity: isSel ? 0.45 : 0 }),
      );
      s.position.copy(pos);
      s.userData.viaIndex = idx;
      markersGroup.add(s);
      viaPointMeshes.push(s);
      if (Math.abs(pos.z - floorZ) > 2) {
        markersGroup.add(line([pos, new THREE.Vector3(pos.x, pos.y, floorZ)], COLORS.via, true, { dashSize: 9, gapSize: 6, opacity: 0.7 }));
      }
      markersGroup.add(label(`경유 ${idx + 1}`, new THREE.Vector3(pos.x, pos.y, pos.z + 26), "#5b21b6", 12));
    });
  }
}

function buildSavedPlaces(list, selectedId = null) {
  disposeGroup(savedPlacesGroup);
  (list || []).forEach((p) => {
    const color = p.id === selectedId ? COLORS.target : COLORS.direct;
    const z = (p.on_obstacle ? p.z_surface_mm : floorZ) + 2;
    const ring = [];
    for (let i = 0; i <= 40; i += 1) {
      const a = (i / 40) * Math.PI * 2;
      ring.push(new THREE.Vector3(p.x_mm + Math.cos(a) * 24, p.y_mm + Math.sin(a) * 24, z));
    }
    savedPlacesGroup.add(
      line(ring, color),
      line([new THREE.Vector3(p.x_mm - 8, p.y_mm, z), new THREE.Vector3(p.x_mm + 8, p.y_mm, z)], color),
      line([new THREE.Vector3(p.x_mm, p.y_mm - 8, z), new THREE.Vector3(p.x_mm, p.y_mm + 8, z)], color),
      label(p.name, new THREE.Vector3(p.x_mm, p.y_mm, z + 22), "#0369a1", 13),
    );
  });
}

function setSavedPlaces(list, selectedId = null) {
  buildSavedPlaces(list, selectedId);
  render();
}

function addLegacyGrasp(d) {
  disposeGroup(nearOnlyGroup);
  if (d.grasp && d.gripper) {
    const g = d.gripper;
    [d.grasp.pick, d.grasp.place].forEach((spot, i) => {
      const b = spot.box;
      const h = Math.max(5, b.height_mm || b.z_top_mm - floorZ);
      const turn = (b.yaw_deg * Math.PI) / 180;
      const shape = shapeOf(b.long_mm, b.short_mm, h, b.round);
      const at = new THREE.Vector3(b.x_mm, b.y_mm, b.z_top_mm - h / 2);
      const edges = new THREE.LineSegments(new THREE.EdgesGeometry(shape), new THREE.LineBasicMaterial({ color: COLORS.jaw }));
      edges.position.copy(at);
      edges.rotation.z = turn;
      worldGroup.add(edges);
      if (i) {
        const ghost = new THREE.Mesh(shape, mat(COLORS.target, { transparent: true, opacity: 0.32, depthWrite: false }));
        ghost.position.copy(at);
        ghost.rotation.z = turn;
        worldGroup.add(ghost);
      }
      spot.jaws.forEach((jaw) => {
        const color = jaw.state === "ok" ? COLORS.guide : COLORS.bad;
        const a = (jaw.deg * Math.PI) / 180;
        const open = g.open_mm / 2;
        const out = (r, z) => new THREE.Vector3(spot.x_mm + r * Math.cos(a), spot.y_mm + r * Math.sin(a), z);
        const pad = (r, opacity) => {
          const m = new THREE.Mesh(new THREE.BoxGeometry(g.thick_mm, g.width_mm, g.jaw_length_mm), mat(color, { transparent: true, opacity, depthWrite: false }));
          m.position.copy(out(r + g.thick_mm / 2, spot.z_mm + g.jaw_length_mm / 2));
          m.rotation.z = a;
          worldGroup.add(m);
        };
        pad(open, 0.25);
        pad(jaw.touch_mm, 0.8);
        worldGroup.add(line([out(open, spot.z_mm), out(jaw.touch_mm, spot.z_mm)], color));
        nearOnlyGroup.add(label(`턱 ${jaw.no}`, out(open + g.thick_mm + 20, spot.z_mm + g.jaw_length_mm), color, 16));
      });
    });
  }
}

function buildLegacyPath(d) {
  disposeGroup(legacyPathGroup);
  if (draftPlan || !Array.isArray(d.path) || !d.path.length) return;
  legacyPathGroup.add(line(d.path.map((p) => new THREE.Vector3(p.x_mm, p.y_mm, p.z_mm)), COLORS.path));
  d.path.forEach((p, i) => {
    const s = new THREE.Mesh(new THREE.SphereGeometry(9, 16, 12), mat(COLORS.path));
    s.position.set(p.x_mm, p.y_mm, p.z_mm);
    legacyPathGroup.add(s, label(String(i + 1), new THREE.Vector3(p.x_mm + 22, p.y_mm, p.z_mm + 16), COLORS.path, 13));
  });
}

function computeDetourAnchor(plan) {
  if (!plan) return null;
  if (Array.isArray(plan.detour_midpoint) && plan.detour_midpoint.length >= 3) {
    return new THREE.Vector3(plan.detour_midpoint[0], plan.detour_midpoint[1], plan.detour_midpoint[2] + 55);
  }
  const detourWps = (plan.safe_path || []).filter((w) => w.is_detour);
  if (detourWps.length) {
    const mid = detourWps[Math.floor(detourWps.length / 2)];
    return new THREE.Vector3(mid.x_mm, mid.y_mm, mid.z_mm + 55);
  }
  const safe = plan.safe_path || [];
  if (safe.length) {
    const mid = safe[Math.floor(safe.length / 2)];
    return new THREE.Vector3(mid.x_mm, mid.y_mm, mid.z_mm + 55);
  }
  return null;
}

function buildDraftPath() {
  disposeGroup(draftPathGroup);
  collisionSphere = null;
  collisionRing = null;
  detourAnchor = null;
  if (!draftPlan) return;

  const alertKind = classifyDraftPlanAlert(draftPlan);
  const hasCollision = alertKind === "collision" || alertKind === "detour";
  const isDetour = alertKind === "detour";
  const isReachLimit = alertKind === "reach_limit";

  // 1) 충돌하는 직선 경로 (점선 빨강 #dc2626)
  if (hasCollision && Array.isArray(draftPlan.direct_path) && draftPlan.direct_path.length >= 2) {
    const pts = draftPlan.direct_path.map((w) => new THREE.Vector3(w.x_mm, w.y_mm, w.z_mm));
    draftPathGroup.add(line(pts, COLORS.blockedPath, true, { dashSize: 16, gapSize: 10, depthTest: false, renderOrder: 14 }));
  }

  // 2) 충돌 지점(빨간 펄스) 또는 도달 한계 지점(정적 호박/보라 마커)
  if (Array.isArray(draftPlan.collision_point) && draftPlan.collision_point.length >= 3) {
    const cp = v3(draftPlan.collision_point);
    if (hasCollision) {
      collisionSphere = new THREE.Mesh(
        new THREE.SphereGeometry(13, 20, 14),
        new THREE.MeshBasicMaterial({ color: COLORS.blockedPath, transparent: true, opacity: 0.92, depthTest: false }),
      );
      collisionSphere.position.copy(cp);
      collisionSphere.renderOrder = 16;
      const ringPts = [];
      for (let i = 0; i <= 32; i += 1) {
        const a = (i / 32) * Math.PI * 2;
        ringPts.push(new THREE.Vector3(Math.cos(a) * 24, Math.sin(a) * 24, 0));
      }
      collisionRing = new THREE.Line(
        new THREE.BufferGeometry().setFromPoints(ringPts),
        new THREE.LineBasicMaterial({ color: "#ef4444", transparent: true, opacity: 0.9, depthTest: false }),
      );
      collisionRing.position.copy(cp);
      collisionRing.renderOrder = 16;
      draftPathGroup.add(collisionSphere, collisionRing, label("충돌 위험", cp.clone().add(new THREE.Vector3(0, 0, 32)), "#991b1b", 13, {
        bg: "rgba(254,226,226,0.96)",
        borderColor: COLORS.blockedPath,
        renderOrder: 17,
      }));
    } else if (isReachLimit) {
      const limitSphere = new THREE.Mesh(
        new THREE.SphereGeometry(12, 20, 14),
        new THREE.MeshBasicMaterial({ color: "#d97706", transparent: true, opacity: 0.92, depthTest: false }),
      );
      limitSphere.position.copy(cp);
      limitSphere.renderOrder = 16;
      const limitRingPts = [];
      for (let i = 0; i <= 32; i += 1) {
        const a = (i / 32) * Math.PI * 2;
        limitRingPts.push(new THREE.Vector3(Math.cos(a) * 24, Math.sin(a) * 24, 0));
      }
      const limitRing = new THREE.Line(
        new THREE.BufferGeometry().setFromPoints(limitRingPts),
        new THREE.LineBasicMaterial({ color: "#7c3aed", transparent: true, opacity: 0.92, depthTest: false }),
      );
      limitRing.position.copy(cp);
      limitRing.renderOrder = 16;
      draftPathGroup.add(limitSphere, limitRing, label("도달 한계", cp.clone().add(new THREE.Vector3(0, 0, 32)), "#9a3412", 13, {
        bg: "rgba(255,247,237,0.96)",
        borderColor: "#d97706",
        renderOrder: 17,
      }));
    }
  }

  // 3) 안전/우회 경로 (초록 튜브 + 방향 콘/화이트 칼라 + 순번 원형 배지)
  const safeWps = Array.isArray(draftPlan.safe_path) ? draftPlan.safe_path : [];
  if (safeWps.length >= 1) {
    const tubeMat = new THREE.MeshStandardMaterial({
      color: COLORS.safePath,
      emissive: "#15803d",
      emissiveIntensity: 0.25,
      roughness: 0.4,
    });
    const sphereMat = mat(COLORS.safePath, { emissive: "#14532d", emissiveIntensity: 0.25 });
    const detourMat = mat("#22c55e", { emissive: "#15803d", emissiveIntensity: 0.35 });
    const radius = isDetour ? 4.8 : 3.5;

    let arrowConeGeo = null;
    let arrowCollarGeo = null;
    let arrowConeMat = null;
    let arrowCollarMat = null;
    const upAxis = new THREE.Vector3(0, 1, 0);

    for (let i = 0; i < safeWps.length - 1; i += 1) {
      const a = new THREE.Vector3(safeWps[i].x_mm, safeWps[i].y_mm, safeWps[i].z_mm);
      const b = new THREE.Vector3(safeWps[i + 1].x_mm, safeWps[i + 1].y_mm, safeWps[i + 1].z_mm);
      const seg = tubeSegment(a, b, radius, tubeMat);
      if (seg) draftPathGroup.add(seg);

      const arrowSpecs = computeSegmentArrowSpecs(safeWps[i], safeWps[i + 1], 80, 12);
      if (arrowSpecs.length > 0 && !arrowConeGeo) {
        arrowConeGeo = new THREE.ConeGeometry(8.5, 22, 16);
        arrowCollarGeo = new THREE.TorusGeometry(7.2, 1.4, 8, 20).rotateX(Math.PI / 2);
        arrowConeMat = new THREE.MeshStandardMaterial({
          color: "#84cc16",
          emissive: "#22c55e",
          emissiveIntensity: 0.45,
          roughness: 0.32,
        });
        arrowCollarMat = new THREE.MeshBasicMaterial({ color: "#ffffff" });
      }
      arrowSpecs.forEach((spec) => {
        const arrowGroup = new THREE.Group();
        const cone = new THREE.Mesh(arrowConeGeo, arrowConeMat);
        const collar = new THREE.Mesh(arrowCollarGeo, arrowCollarMat);
        collar.position.y = -9.5;
        arrowGroup.add(cone, collar);
        arrowGroup.position.set(spec.pos[0], spec.pos[1], spec.pos[2]);
        const dirVec = new THREE.Vector3(spec.dir[0], spec.dir[1], spec.dir[2]).normalize();
        arrowGroup.quaternion.setFromUnitVectors(upAxis, dirVec);
        draftPathGroup.add(arrowGroup);
      });
    }

    safeWps.forEach((wp) => {
      const p = new THREE.Vector3(wp.x_mm, wp.y_mm, wp.z_mm);
      const s = new THREE.Mesh(
        new THREE.SphereGeometry(wp.is_detour ? 10 : wp.gripper_action ? 9.5 : 7, 16, 12),
        wp.is_detour ? detourMat : sphereMat,
      );
      s.position.copy(p);
      draftPathGroup.add(s);
    });

    const badges = selectSequentialPathBadges(safeWps);
    badges.forEach((b) => {
      const pos = new THREE.Vector3(
        b.x_mm + b.badgeOffset[0],
        b.y_mm + b.badgeOffset[1],
        b.z_mm + b.badgeOffset[2],
      );
      draftPathGroup.add(
        label(String(b.seq), pos, "#ffffff", 16, {
          circle: true,
          bg: b.isGripper ? "#15803d" : "#16a34a",
          renderOrder: 17,
        }),
      );
    });
  }

  detourAnchor = computeDetourAnchor(draftPlan);
}

/**
 * path_joints 각 프레임을 순방향 기구학으로 안전 경유점에 정렬해
 * 되감기/스크럽 시에도 그리퍼 개폐·물체 파지 상태가 정확하게 재현되는 프레임 배열을 만든다.
 */
function buildPlaybackFramesForDraft(plan) {
  if (!model || !plan || !Array.isArray(plan.path_joints) || !plan.path_joints.length) return [];
  const safeWps = Array.isArray(plan.safe_path) ? plan.safe_path : [];
  const joints = plan.path_joints;
  const g = gripper?.shape;
  const openR = g ? g.open_mm / 2 : 0;
  const tipInv = g ? new THREE.Matrix4().set(...g.tip.flat()) : new THREE.Matrix4();

  // 경유점마다 가장 가까운 관절 프레임 인덱스를 단조 증가로 탐색
  const wpToFrame = new Array(safeWps.length).fill(0);
  const tipPos = new THREE.Vector3();
  const fPositions = joints.map((q) => {
    const end = linkFrames(model.dh, q)[6].clone().multiply(tipInv);
    return tipPos.setFromMatrixPosition(end).clone();
  });
  let cursor = 0;
  safeWps.forEach((wp, wi) => {
    const target = new THREE.Vector3(wp.x_mm, wp.y_mm, wp.z_mm);
    let bestIdx = cursor;
    let bestD = Infinity;
    for (let k = cursor; k < fPositions.length; k += 1) {
      const d = fPositions[k].distanceToSquared(target);
      if (d < bestD) {
        bestD = d;
        bestIdx = k;
        if (d < 4) break;
      }
    }
    wpToFrame[wi] = bestIdx;
    cursor = bestIdx;
  });

  // 경유점 이벤트(집기 닫기 / 놓기 열기)를 프레임 인덱스에 매핑
  const eventsByFrame = new Map();
  safeWps.forEach((wp, wi) => {
    if (!wp.gripper_action) return;
    const fi = wpToFrame[wi];
    if (!eventsByFrame.has(fi)) eventsByFrame.set(fi, []);
    eventsByFrame.get(fi).push(wp);
  });

  const frames = [];
  let jawR = openR;
  let heldId = null;
  let heldRel = null;
  const droppedStates = new Map();  // object_id -> Matrix4

  const objPoseAt = (oid) => {
    const entry = heldById.get(String(oid));
    if (!entry) return null;
    if (droppedStates.has(String(oid))) return droppedStates.get(String(oid)).clone();
    return entry.homeMat.clone();
  };

  let curWpIdx = 0;
  for (let i = 0; i < joints.length; i += 1) {
    while (curWpIdx + 1 < safeWps.length && wpToFrame[curWpIdx + 1] <= i) curWpIdx += 1;
    const wpName = safeWps[curWpIdx]?.name || `프레임 ${i + 1}`;
    const q = joints[i];
    const endMat = linkFrames(model.dh, q)[6].clone().multiply(tipInv);

    if (eventsByFrame.has(i)) {
      for (const evWp of eventsByFrame.get(i)) {
        const oid = evWp.object_id ? String(evWp.object_id) : null;
        if (evWp.gripper_action === "close") {
          const entry = oid ? heldById.get(oid) : null;
          const targetR = g ? Math.min(openR, Math.max(g.closed_mm / 2, entry?.obj?.short_mm ? entry.obj.short_mm / 2 : g.closed_mm / 2)) : 0;
          for (let k = 1; k <= JAW_FRAMES; k += 1) {
            frames.push({
              q,
              name: `${evWp.name || wpName} · 닫기`,
              jawR: jawR + ((targetR - jawR) * k) / JAW_FRAMES,
              heldId: null,
              heldMat: null,
              dropped: new Map(droppedStates),
            });
          }
          jawR = targetR;
          if (entry) {
            const boxMat = objPoseAt(oid);
            if (boxMat) {
              heldId = oid;
              heldRel = endMat.clone().invert().multiply(boxMat);
            }
          }
        } else if (evWp.gripper_action === "open") {
          if (heldId && heldRel) {
            droppedStates.set(heldId, new THREE.Matrix4().multiplyMatrices(endMat, heldRel));
          }
          heldId = null;
          heldRel = null;
          for (let k = 1; k <= JAW_FRAMES; k += 1) {
            frames.push({
              q,
              name: `${evWp.name || wpName} · 열기`,
              jawR: jawR + ((openR - jawR) * k) / JAW_FRAMES,
              heldId: null,
              heldMat: null,
              dropped: new Map(droppedStates),
            });
          }
          jawR = openR;
        }
      }
    }

    frames.push({
      q,
      name: wpName,
      jawR,
      heldId,
      heldMat: heldId && heldRel ? new THREE.Matrix4().multiplyMatrices(endMat, heldRel) : null,
      dropped: new Map(droppedStates),
    });
  }
  return frames;
}

function buildLegacyPlayFrames() {
  if (!model || !data?.home_joints || !Array.isArray(data?.path_joints) || !data.path_joints.length) return [];
  const g = gripper?.shape;
  const open = g ? g.open_mm / 2 : 0;
  const legacyTargetEntry = Array.from(heldById.values()).find((e) => e.isLegacyTarget);
  const targetOid = legacyTargetEntry?.obj?.id || null;
  const shut = g ? Math.min(open, Math.max(g.closed_mm / 2, legacyTargetEntry?.obj?.short_mm ? legacyTargetEntry.obj.short_mm / 2 : 0)) : 0;
  const tipInv = g ? new THREE.Matrix4().set(...g.tip.flat()) : new THREE.Matrix4();

  const stops = [data.home_joints, ...data.path_joints, data.home_joints];
  const names = ["촬영 대기 자세", ...data.path.slice(0, data.path_joints.length).map((p, i) => `${i + 1} ${p.name}`), "촬영 대기 자세"];
  const frames = [];
  let r = open;
  let hold = false;
  let rel = null;
  const dropped = new Map();

  for (let s = 1; s < stops.length; s += 1) {
    const a = stops[s - 1];
    const b = stops[s];
    const count = Math.max(10, Math.ceil(Math.max(...a.map((v, i) => Math.abs(b[i] - v))) / 2.0));
    for (let k = 1; k <= count; k += 1) {
      const q = a.map((v, i) => v + ((b[i] - v) * k) / count);
      const endMat = linkFrames(model.dh, q)[6].clone().multiply(tipInv);
      frames.push({
        q,
        name: names[s],
        jawR: r,
        heldId: hold ? targetOid : null,
        heldMat: hold && rel ? new THREE.Matrix4().multiplyMatrices(endMat, rel) : null,
        dropped: new Map(dropped),
      });
    }
    const at = s <= data.path_joints.length ? s : 0;
    const to = !g ? r : at === data.grip_at ? shut : at === data.release_at ? open : r;
    const endMat = linkFrames(model.dh, b)[6].clone().multiply(tipInv);
    if (at === data.release_at && hold && rel && targetOid) {
      dropped.set(targetOid, new THREE.Matrix4().multiplyMatrices(endMat, rel));
      hold = false;
      rel = null;
    }
    if (to !== r) {
      const lbl = `${names[s]} · 그리퍼 ${to < r ? "닫기" : "열기"}`;
      for (let k = 1; k <= JAW_FRAMES; k += 1) {
        frames.push({
          q: b,
          name: lbl,
          jawR: r + ((to - r) * k) / JAW_FRAMES,
          heldId: hold ? targetOid : null,
          heldMat: hold && rel ? new THREE.Matrix4().multiplyMatrices(endMat, rel) : null,
          dropped: new Map(dropped),
        });
      }
    }
    if (at === data.grip_at && legacyTargetEntry) {
      hold = true;
      rel = endMat.clone().invert().multiply(legacyTargetEntry.homeMat);
    }
    r = to;
  }
  return frames;
}

function applyPlaybackFrame(frame) {
  if (!frame) return;
  resetObjectsToHome();
  setJoints(frame.q, frame.name);
  if (gripper) setJaws(frame.jawR);
  if (frame.dropped) {
    frame.dropped.forEach((mat4, oid) => {
      const entry = heldById.get(String(oid));
      if (!entry) return;
      mat4.decompose(entry.mesh.position, entry.mesh.quaternion, entry.mesh.scale);
      entry.text.position.copy(entry.mesh.position).z += entry.up;
      if (entry.badge) entry.badge.position.copy(entry.mesh.position).z += entry.up + 28;
      if (entry.isLegacyTarget && cut) placePatch(mat4, entry.homeInv);
    });
  }
  if (frame.heldId && frame.heldMat) {
    const entry = heldById.get(String(frame.heldId));
    if (entry) {
      frame.heldMat.decompose(entry.mesh.position, entry.mesh.quaternion, entry.mesh.scale);
      entry.text.position.copy(entry.mesh.position).z += entry.up;
      if (entry.badge) entry.badge.position.copy(entry.mesh.position).z += entry.up + 28;
      if (entry.isLegacyTarget && cut) placePatch(frame.heldMat, entry.homeInv);
    }
  }
}

function refreshPlaybackControls() {
  const hasFrames = playbackFrames.length > 0;
  if (playBtn) {
    playBtn.disabled = !hasFrames;
    playBtn.textContent = playing ? "일시정지" : "재생";
  }
  if (scrubInput) {
    scrubInput.disabled = !hasFrames;
    const frac = hasFrames && playbackFrames.length > 1 ? playIndex / (playbackFrames.length - 1) : 0;
    scrubInput.value = String(Math.round(Math.max(0, Math.min(1, frac)) * 1000));
  }
}

function rebuildPlaybackFrames() {
  resetObjectsToHome();
  playbackFrames = draftPlan ? buildPlaybackFramesForDraft(draftPlan) : buildLegacyPlayFrames();
  playIndex = 0;
  playAccum = 0;
  refreshPlaybackControls();
}

// ---- 통합 애니메이션 루프 (재생·조그·관절 보간·충돌 펄스 중일 때만 실행) ----
function needsAnimLoop() {
  if (!isStageVisible()) return false;
  if (playing) return true;
  if (jogAnimCtrl.isActive()) return true;
  if (liveInterpActive && liveTargetJoints && !reducedMotionQuery.matches) return true;
  if ((collidingIds.size > 0 || collisionSphere) && !reducedMotionQuery.matches) return true;
  return false;
}

function stopAnimLoop() {
  if (rafId !== null) {
    cancelAnimationFrame(rafId);
    rafId = null;
  }
}

function ensureAnimLoop() {
  if (!needsAnimLoop()) {
    stopAnimLoop();
    return;
  }
  if (rafId !== null) return;
  lastRafMs = performance.now();
  rafId = requestAnimationFrame(tickAnim);
}

function tickAnim(nowMs) {
  rafId = null;
  if (!isStageVisible()) return;
  const dt = Math.min(0.1, Math.max(0, (nowMs - lastRafMs) / 1000));
  lastRafMs = nowMs;

  if (playing && playbackFrames.length > 0) {
    const speed = SPEEDS[speedIdx] || 1;
    playAccum += dt * BASE_PLAY_FPS * speed;
    const advance = Math.floor(playAccum);
    if (advance >= 1) {
      playAccum -= advance;
      playIndex += advance;
      if (playIndex >= playbackFrames.length - 1) {
        playIndex = playbackFrames.length - 1;
        applyPlaybackFrame(playbackFrames[playIndex]);
        playing = false;
        refreshPlaybackControls();
        if (typeof callbacks.onPlaybackState === "function") {
          callbacks.onPlaybackState({ playing: false, fraction: 1, label: playbackFrames[playIndex].name, speed });
        }
      } else {
        applyPlaybackFrame(playbackFrames[playIndex]);
        refreshPlaybackControls();
        if (typeof callbacks.onPlaybackState === "function") {
          callbacks.onPlaybackState({
            playing: true,
            fraction: playIndex / (playbackFrames.length - 1),
            label: playbackFrames[playIndex].name,
            speed,
          });
        }
      }
    }
  }

  if (jogAnimCtrl.isActive() && model) {
    const step = jogAnimCtrl.step(nowMs);
    if (step.joints) {
      applyLiveVisualPose(step.joints, step.heldId, "조그 이동", liveHeldCarryDz);
    }
    if (step.done) {
      const donePatch = step.finalPatch;
      if (donePatch) {
        applyScenePatch({
          current_joints: donePatch.current_joints,
          current_pose: donePatch.current_pose,
          current_flange_pose: donePatch.current_flange_pose,
          gripper_open: donePatch.gripper_open,
          held_object_id: donePatch.held_object_id,
          objects: donePatch.objects,
        });
      }
      if (typeof callbacks.onRobotPoseUpdated === "function") {
        callbacks.onRobotPoseUpdated(getCurrentPoseSnapshot());
      }
    }
  }

  if (liveInterpActive && liveTargetJoints && model) {
    const res = stepJointsLerp(liveDisplayJoints, liveTargetJoints, dt, 18);
    applyLiveVisualPose(res.joints, liveHeldId, liveLabelText, liveHeldCarryDz);
    if (res.done) {
      liveInterpActive = false;
    }
  }

  // 충돌 장애물 + 충돌 지점 펄스
  if (!reducedMotionQuery.matches && (collidingIds.size > 0 || collisionSphere)) {
    const pulse = 0.5 + 0.5 * Math.sin(nowMs * 0.008);
    collidingIds.forEach((oid) => {
      const vis = obstacleVisuals.get(oid);
      if (!vis) return;
      if (vis.mesh.material?.emissiveIntensity !== undefined) {
        vis.mesh.material.emissiveIntensity = 0.25 + pulse * 0.6;
      }
      if (vis.warnBox?.material) {
        vis.warnBox.material.opacity = 0.35 + pulse * 0.65;
      }
    });
    if (collisionSphere) {
      const s = 0.88 + pulse * 0.28;
      collisionSphere.scale.set(s, s, s);
    }
    if (collisionRing) {
      const rs = 0.85 + pulse * 0.65;
      collisionRing.scale.set(rs, rs, 1);
      collisionRing.material.opacity = 1 - pulse * 0.72;
    }
  }

  render();
  ensureAnimLoop();
}

function aim(d, z0) {
  legacyPathGroup.visible = true;
  nearOnlyGroup.visible = false;
  const [x, y, z] = d.box;
  const fit = new THREE.Box3();
  const add = (a, b, c) => fit.expandByPoint(new THREE.Vector3(a, b, c));
  add(0, 0, z0);
  add(x[0], y[0], z0);
  add(x[1], y[1], z[1]);
  if (d.table) d.table.x_mm.forEach((a) => d.table.y_mm.forEach((b) => add(a, b, z0)));
  if (d.camera) add(...d.camera.position);
  seen.forEach((q) => fit.expandByPoint(q));
  const qBase = d.current_joints || d.home_joints;
  if (model && qBase) linkFrames(model.dh, qBase).forEach((m) => fit.expandByPoint(new THREE.Vector3().setFromMatrixPosition(m)));
  (d.objects || []).forEach((o) => add(o.x_mm, o.y_mm, o.z_top_mm));
  (d.obstacles || []).forEach((o) => add(o.x_mm, o.y_mm, (o.z_base_mm || 0) + (o.height_mm || 60)));
  const ball = fit.getBoundingSphere(new THREE.Sphere());
  const half = Math.atan(Math.tan((eye.fov * Math.PI) / 360) * Math.min(1, eye.aspect));
  const far = (ball.radius / Math.sin(half)) * 0.9;
  controls.target.copy(ball.center);
  eye.position.copy(ball.center).addScaledVector(new THREE.Vector3(-0.25, -0.88, 0.52).normalize(), far);
  eye.far = Math.max(20000, far * 4);
  eye.updateProjectionMatrix();
  controls.update();
  hasAimed = true;
}

function setViewAll() {
  if (!data) return;
  aim(data, floorZ);
  render();
}

function setViewTop() {
  if (!data) return;
  legacyPathGroup.visible = true;
  nearOnlyGroup.visible = false;
  const z = data.box[2];
  const x = data.table?.x_mm || data.box[0];
  const y = data.table?.y_mm || data.box[1];
  const cx = (x[0] + x[1]) * 0.5;
  const cy = (y[0] + y[1]) * 0.5;
  const span = Math.max(x[1] - x[0], y[1] - y[0], 450);
  const dist = (span * 0.72) / Math.tan((eye.fov * Math.PI) / 360);
  controls.target.set(cx, cy, floorZ + (z[1] - z[0]) * 0.15);
  // OrbitControls + DEFAULT_UP(0,0,1) 짐벌락 회피를 위해 Y에 미세 오프셋을 둔다.
  eye.position.set(cx, cy - 2, floorZ + dist);
  eye.updateProjectionMatrix();
  controls.update();
  render();
}

function aimAt(spot) {
  if (!spot) return;
  legacyPathGroup.visible = false;
  nearOnlyGroup.visible = true;
  controls.target.set(spot.x_mm, spot.y_mm, spot.z_mm);
  eye.position.set(spot.x_mm - 40, spot.y_mm - 110, spot.z_mm + 330);
  controls.update();
  render();
}

const fmtArr = (a) => a.map((n) => Number(n).toFixed(1)).join(", ");
const JAW_STATE = { ok: "", wide: " (물체 위로 내려감)", miss: " (닿지 않음)", near: " (열 때 옆 물체에 닿을 수 있음)" };

function graspText(spot) {
  const jaws = spot.jaws.map((j) => `턱 ${j.no} ${j.deg}° 방향 ${j.touch_mm} mm${JAW_STATE[j.state]}`).join(", ");
  return `가운데 (${fmtArr([spot.x_mm, spot.y_mm])}), 손가락 끝 Z ${fmtArr([spot.z_mm])} mm · 물체 ${fmtArr([spot.box.long_mm])} × ${fmtArr([spot.box.short_mm])} mm · 닿는 곳: ${jaws}`;
}

function writeLegend(d) {
  if (!legend || !d) return;
  const target = (d.objects || []).find((o) => o.target || o.id === selectedObjectId);
  const g = gripper && d.gripper;
  const obsCount = (d.obstacles || []).filter((o) => o.enabled !== false).length;
  const rows = [
    [gripper ? "로봇 손가락 끝" : "로봇 툴 끝", tool?.visible ? `${fmtArr([tool.position.x, tool.position.y, tool.position.z])} mm (${tool.userData.what})` : "자세 정보 없음"],
    ["카메라", d.camera ? `${fmtArr(d.camera.position)} mm · ${d.camera.on_wrist ? "손목 카메라 (Eye-in-Hand)" : "고정 카메라 (Eye-to-Hand)"}` : "T_base_cam.json 없음"],
    ["그리퍼", g ? `길이 ${g.length_mm} mm · 벌림 ${g.open_mm} mm / 닫음 ${g.closed_mm} mm` : "그리지 않음"],
    ["물체 / 장애물", `물체 ${(d.objects || []).length}개${target ? ` (선택: ${target.class})` : ""} · 활성 장애물 ${obsCount}개`],
    ...(d.grasp ? [["집는 자리", graspText(d.grasp.pick)], ["놓는 자리", graspText(d.grasp.place)]] : []),
    ["경로", draftPlan ? `${draftPlan.status} · 경유점 ${(draftPlan.safe_path || []).length}개` : (d.path?.length ? `경유점 ${d.path.length}개` : "아직 만들지 않음")],
  ];
  legend.replaceChildren(...rows.map(([k, v]) => {
    const tr = document.createElement("tr");
    const th = document.createElement("th");
    const td = document.createElement("td");
    th.scope = "row";
    th.textContent = k;
    td.textContent = v;
    tr.append(th, td);
    return tr;
  }));
}

function restoreRobotPose() {
  if (!data) return;
  const q = data.current_joints || data.home_joints;
  if (model && q) {
    setJoints(q, data.current_joints ? "현재 자세" : "촬영 대기 자세");
    if (gripper) {
      const openR = gripper.shape.open_mm / 2;
      const closedR = gripper.shape.closed_mm / 2;
      setJaws(data.gripper_open === false ? closedR : openR);
    }
  } else {
    placeTool(data.current_pose || data.home, "촬영 대기 자세(저장값)");
  }
}

// ---- Gizmo 컨트롤러 연결 ----
const gizmo = createGizmoController({
  scene,
  camera: eye,
  domElement: renderer.domElement,
  controls,
  getContext: () => ({
    workspaceBox: data?.box || null,
    tableZ: floorZ,
    objects: data?.objects || [],
    obstacles: data?.obstacles || [],
    toolMode,
    selectedObjectId,
    selectedObstacleId,
    selectedId: selectedObstacleId,
    selectedViaIndex,
    directTarget,
    viaPoints,
    objectMeshes,
    obstacleMeshes,
    viaPointMeshes,
    directTargetMesh,
    stageEl,
    isRunning,
    gridSnap: precisionGridEnabled,
    gridStepMm: PRECISION_GRID_MM,
    ikReachMap: data?.ik_reach_map || null,
    ikReachVisible,
  }),
  callbacks: {
    onRender: render,
    onCursorCoords: (info) => {
      updateCoordHud(info);
      if (typeof callbacks.onCursorCoords === "function") callbacks.onCursorCoords(info);
    },
    onPickObject: (obj) => {
      selectedObjectId = obj.id;
      buildObjects();
      gizmo.sync();
      if (typeof callbacks.onPickObject === "function") callbacks.onPickObject(obj);
      render();
    },
    onPickDestination: (dest) => {
      if (typeof callbacks.onPickDestination === "function") callbacks.onPickDestination(dest);
    },
    onDirectTarget: (pos) => {
      directTarget = { ...pos };
      buildMarkers();
      gizmo.sync();
      if (typeof callbacks.onDirectTarget === "function") callbacks.onDirectTarget({ ...pos });
      render();
    },
    onDirectTargetPreview: (pos) => {
      directTarget = { ...pos };
      buildMarkers();
    },
    onAddViaPoint: (pos) => {
      viaPoints = [...viaPoints, { ...pos }];
      selectedViaIndex = viaPoints.length - 1;
      buildMarkers();
      gizmo.sync();
      if (typeof callbacks.onAddViaPoint === "function") callbacks.onAddViaPoint({ ...pos });
      render();
    },
    onViaPointMoved: (idx, pos) => {
      if (viaPoints[idx]) {
        viaPoints = viaPoints.map((p, i) => (i === idx ? { ...pos } : p));
        selectedViaIndex = idx;
      }
      buildMarkers();
      gizmo.sync();
      if (typeof callbacks.onViaPointMoved === "function") callbacks.onViaPointMoved(idx, { ...pos });
      render();
    },
    onViaPointPreview: (idx, pos) => {
      if (viaPoints[idx]) {
        viaPoints = viaPoints.map((p, i) => (i === idx ? { ...pos } : p));
        selectedViaIndex = idx;
        buildMarkers();
      }
    },
    onSelectViaIndex: (idx) => {
      selectedViaIndex = idx;
      buildMarkers();
      gizmo.sync();
      render();
    },
    onSelectObstacle: (id) => {
      selectedObstacleId = id;
      buildObstacles();
      gizmo.sync();
      if (typeof callbacks.onSelectObstacle === "function") callbacks.onSelectObstacle(id);
      render();
    },
    onObstacleDraft: (obs) => {
      if (data) {
        const list = Array.isArray(data.obstacles) ? [...data.obstacles] : [];
        const idx = list.findIndex((o) => o.id === obs.id);
        if (idx >= 0) {
          list[idx] = { ...obs };
          data.obstacles = list;
          buildObstacles();
        }
      }
      if (typeof callbacks.onObstacleDraft === "function") callbacks.onObstacleDraft({ ...obs });
    },
    onObstacleCommit: (obs) => {
      if (data) {
        const list = Array.isArray(data.obstacles) ? [...data.obstacles] : [];
        const idx = list.findIndex((o) => o.id === obs.id);
        if (idx >= 0) list[idx] = { ...obs };
        else list.push({ ...obs });
        data.obstacles = list;
        selectedObstacleId = obs.id;
        buildObstacles();
      }
      gizmo.sync();
      if (typeof callbacks.onObstacleCommit === "function") callbacks.onObstacleCommit({ ...obs });
      render();
    },
  },
});

controls.addEventListener("change", render);

// ---- Scene Load / Patch ----
async function load(options = {}) {
  let reply;
  try {
    reply = await (await fetch("/api/twin")).json();
  } catch {
    showNotice("fail", "앱 서버에 연결하지 못했습니다.");
    return null;
  }
  if (!reply || !reply.ok) {
    showNotice("fail", reply?.reason || "디지털 트윈 데이터를 불러오지 못했습니다.");
    return null;
  }
  drawn += 1;
  const stamp = drawn;
  jogAnimCtrl.cancel();
  playing = false;
  liveInterpActive = false;
  liveTargetJoints = null;
  liveDisplayJoints = null;
  liveLabelText = null;
  liveHeldId = null;
  liveHeldCarryDz = 17;
  stopAnimLoop();
  data = reply;
  isRunning = data.run_status?.state === "running";

  if (data.camera_setup) {
    window.dispatchEvent(new CustomEvent("camera-setup-changed", { detail: { camera_setup: data.camera_setup } }));
  }

  disposeGroup(worldGroup);
  floorZ = tableZOf(data);
  await loadModel();
  buildWorkspace(data, floorZ);
  buildIkReachOverlay(data, floorZ);
  buildPrecisionGrid(data, floorZ);
  buildRobotAttachments(data);
  buildCamera(data, floorZ, stamp);
  restoreRobotPose();
  buildObjects();
  buildObstacles();
  buildMarkers();
  addLegacyGrasp(data);
  buildLegacyPath(data);
  buildDraftPath();
  rebuildPlaybackFrames();

  ["pick", "place"].forEach((key) => {
    const btn = document.getElementById(`twin-${key}`);
    if (btn) btn.disabled = !data.grasp;
  });

  if (photoBox) {
    const img = photoBox.querySelector("img");
    photoBox.hidden = true;
    if (img) {
      img.onload = () => { photoBox.hidden = false; };
      img.onerror = () => { photoBox.hidden = true; };
      if (data.photo) img.src = photoUrl(data.photo, data.frame_id);
      else img.removeAttribute("src");
    }
  }

  writeLegend(data);
  if (data.notes && data.notes.length) showNotice("info", data.notes.join(" "));
  else if (box && !draftPlan) box.hidden = true;

  resize();
  if (!hasAimed || options.resetView) aim(data, floorZ);
  gizmo.sync();
  render();
  ensureAnimLoop();
  if (typeof callbacks.onDataLoaded === "function") callbacks.onDataLoaded(data);
  return data;
}

function reload(options = {}) {
  loading = loading.then(() => load(options));
  return loading;
}

function applyScenePatch(patch = {}) {
  if (!data || !patch || typeof patch !== "object") return;
  if (patch.objects !== undefined) data.objects = patch.objects;
  if (patch.obstacles !== undefined) data.obstacles = patch.obstacles;
  if (patch.table_z_mm !== undefined) {
    data.table_z_mm = patch.table_z_mm;
    floorZ = tableZOf(data);
    buildIkReachOverlay(data, floorZ);
    buildPrecisionGrid(data, floorZ);
  }
  if (patch.ik_reach_map !== undefined) {
    data.ik_reach_map = patch.ik_reach_map;
    buildIkReachOverlay(data, floorZ);
  }
  if (patch.current_joints !== undefined) data.current_joints = patch.current_joints;
  if (patch.current_pose !== undefined) data.current_pose = patch.current_pose;
  if (patch.current_flange_pose !== undefined) data.current_flange_pose = patch.current_flange_pose;
  if (patch.held_object_id !== undefined) data.held_object_id = patch.held_object_id;
  if (patch.held_carry_dz_mm !== undefined) data.held_carry_dz_mm = patch.held_carry_dz_mm;
  if (patch.gripper_open !== undefined) data.gripper_open = patch.gripper_open;
  if (patch.arm_in_view_warning !== undefined) data.arm_in_view_warning = patch.arm_in_view_warning;
  if (patch.camera_setup !== undefined) {
    data.camera_setup = patch.camera_setup;
    window.dispatchEvent(new CustomEvent("camera-setup-changed", { detail: { camera_setup: data.camera_setup } }));
  }
  buildObjects();
  buildObstacles();
  buildMarkers();
  if (!playing) {
    if (patch.current_joints !== undefined || patch.held_object_id !== undefined) {
      if (!isRunning) liveInterpActive = false;
      setLiveRobotState(data.current_joints, data.held_object_id, null, data.held_carry_dz_mm);
    } else if (!liveInterpActive) {
      restoreRobotPose();
    }
  }
  writeLegend(data);
  gizmo.sync();
  render();
  ensureAnimLoop();
}

function setToolMode(mode) {
  const valid = ["pick_place", "direct_move", "via_point", "add_box", "add_cylinder", "edit"];
  toolMode = valid.includes(mode) ? mode : "pick_place";
  if (renderer.domElement) {
    renderer.domElement.style.cursor = toolMode === "pick_place" || toolMode === "edit" ? "grab" : "crosshair";
  }
  gizmo.sync();
  render();
}

function setSelectedObjectId(id) {
  selectedObjectId = id === null || id === undefined ? null : String(id);
  buildObjects();
  writeLegend(data);
  gizmo.sync();
  render();
}

function setQueuedObjects(idsInOrder) {
  queuedObjectIds = Array.isArray(idsInOrder) ? idsInOrder.map(String) : [];
  buildObjects();
  render();
}

function setSelectedObstacleId(id) {
  selectedObstacleId = id === null || id === undefined ? null : String(id);
  buildObstacles();
  gizmo.sync();
  render();
}

function setDirectTargetMarker(pos) {
  directTarget = pos ? { x_mm: Number(pos.x_mm), y_mm: Number(pos.y_mm), z_mm: Number(pos.z_mm) } : null;
  buildMarkers();
  gizmo.sync();
  render();
}

function setViaPoints(points) {
  viaPoints = Array.isArray(points) ? points.map((p) => ({ x_mm: Number(p.x_mm), y_mm: Number(p.y_mm), z_mm: Number(p.z_mm) })) : [];
  if (selectedViaIndex >= viaPoints.length) selectedViaIndex = viaPoints.length - 1;
  if (selectedViaIndex < 0 && viaPoints.length > 0) selectedViaIndex = viaPoints.length - 1;
  buildMarkers();
  gizmo.sync();
  render();
}

function highlightCollidingObstacles(ids) {
  collidingIds = new Set(Array.isArray(ids) ? ids.map(String) : []);
  buildObstacles();
  gizmo.sync();
  render();
  ensureAnimLoop();
}

function setDraftPlan(planResult, options = {}) {
  jogAnimCtrl.cancel();
  playing = false;
  liveInterpActive = false;
  draftPlan = planResult || null;
  if (!draftPlan) {
    clearDraftPlan();
    return;
  }
  const alertKind = classifyDraftPlanAlert(draftPlan);
  const hasCollision = alertKind === "collision" || alertKind === "detour";
  collidingIds = hasCollision
    ? new Set((draftPlan.colliding_obstacles || []).map(String))
    : new Set();
  showFloatingActions = options.showFloatingActions !== undefined
    ? Boolean(options.showFloatingActions)
    : draftPlan.status === "detour_proposed";
  buildLegacyPath(data || { path: [] });
  buildObstacles();
  buildDraftPath();
  rebuildPlaybackFrames();

  if (alertKind === "detour" || draftPlan.status === "detour_proposed") {
    setStatusPill("warn", "우회 경로 제안");
  } else if (alertKind === "reach_limit") {
    setStatusPill("warn", "도달 한계");
  } else if (alertKind === "collision" || draftPlan.status === "blocked") {
    setStatusPill("fail", "경로 차단됨");
  } else {
    setStatusPill("ok", "안전 경로 확인");
  }

  writeLegend(data);
  render();
  ensureAnimLoop();
}

function clearDraftPlan() {
  jogAnimCtrl.cancel();
  playing = false;
  liveInterpActive = false;
  stopAnimLoop();
  draftPlan = null;
  showFloatingActions = false;
  detourAnchor = null;
  collidingIds = new Set();
  if (pathActionsEl) pathActionsEl.hidden = true;
  disposeGroup(draftPathGroup);
  collisionSphere = null;
  collisionRing = null;
  resetObjectsToHome();
  if (data) {
    buildObstacles();
    buildLegacyPath(data);
    restoreRobotPose();
    rebuildPlaybackFrames();
    writeLegend(data);
  }
  setStatusPill("", "대기 중");
  render();
}

function applyLiveVisualPose(q, heldObjectId = null, labelText = null, carryDz = 17) {
  if (Array.isArray(q) && q.length >= 6 && model) {
    setJoints(q, labelText || "실행 중");
  }
  if (gripper) {
    const g = gripper.shape;
    const entry = heldObjectId ? heldById.get(String(heldObjectId)) : null;
    setJaws(resolveGripperJawHalfGapMm(g, {
      heldObjectId,
      heldObjectShortMm: entry?.obj?.short_mm,
      gripperOpen: data?.gripper_open,
    }));
  }
  if (heldObjectId && heldById.has(String(heldObjectId))) {
    const entry = heldById.get(String(heldObjectId));
    const tipPos = new THREE.Vector3().setFromMatrixPosition(tipFrame);
    const dz = carryDz !== null && carryDz !== undefined && carryDz !== "" && Number.isFinite(Number(carryDz))
      ? Number(carryDz)
      : 17;
    const centerZ = computeHeldCenterZ(tipPos.z, entry.height, dz);
    entry.mesh.position.set(tipPos.x, tipPos.y, centerZ);
    entry.mesh.quaternion.setFromEuler(new THREE.Euler(0, 0, entry.yaw));
    entry.text.position.set(tipPos.x, tipPos.y, centerZ + entry.up);
    if (entry.badge) entry.badge.position.set(tipPos.x, tipPos.y, centerZ + entry.up + 28);
    if (entry.isLegacyTarget && cut) {
      entry.mesh.updateMatrix();
      placePatch(entry.mesh.matrix, entry.homeInv);
    }
    liveHeldId = String(heldObjectId);
  } else if (!heldObjectId && liveHeldId) {
    liveHeldId = null;
  }
}

function setLiveRobotState(jointsDeg, heldObjectId = null, labelText = null, carryDzMm = null) {
  jogAnimCtrl.cancel();
  if (playing) return;
  const nextHeld = heldObjectId !== null && heldObjectId !== undefined && heldObjectId !== ""
    ? String(heldObjectId)
    : null;
  const nextCarryDz = carryDzMm !== null && carryDzMm !== undefined && carryDzMm !== "" && Number.isFinite(Number(carryDzMm))
    ? Number(carryDzMm)
    : 17;
  liveHeldId = nextHeld;
  liveLabelText = labelText || null;
  liveHeldCarryDz = nextCarryDz;
  if (labelText) setStatusPill("ok", labelText);

  if (Array.isArray(jointsDeg) && jointsDeg.length >= 6 && model) {
    const target = jointsDeg.slice(0, 6).map(Number);
    if (isRunning && liveDisplayJoints && !reducedMotionQuery.matches) {
      const maxDiff = Math.max(...target.map((v, i) => Math.abs(v - liveDisplayJoints[i])));
      if (maxDiff >= 0.05) {
        liveTargetJoints = target;
        liveInterpActive = true;
        ensureAnimLoop();
        return;
      }
    }
    liveTargetJoints = target;
    liveInterpActive = false;
    applyLiveVisualPose(target, nextHeld, labelText, nextCarryDz);
  } else {
    liveInterpActive = false;
    applyLiveVisualPose(null, nextHeld, labelText, nextCarryDz);
  }
  render();
}

function playPlan(speedMultiplier) {
  jogAnimCtrl.cancel();
  if (typeof speedMultiplier === "number" && speedMultiplier > 0) {
    const exactIdx = SPEEDS.indexOf(speedMultiplier);
    if (exactIdx >= 0) speedIdx = exactIdx;
  }
  if (!playbackFrames.length) rebuildPlaybackFrames();
  if (!playbackFrames.length) return;
  if (playIndex >= playbackFrames.length - 1) playIndex = 0;
  liveInterpActive = false;
  playing = true;
  playAccum = 0;
  refreshPlaybackControls();
  if (typeof callbacks.onPlaybackState === "function") {
    callbacks.onPlaybackState({ playing: true, fraction: playIndex / Math.max(1, playbackFrames.length - 1), speed: SPEEDS[speedIdx] });
  }
  ensureAnimLoop();
}

function pausePlan() {
  if (!playing) return;
  playing = false;
  refreshPlaybackControls();
  if (typeof callbacks.onPlaybackState === "function") {
    callbacks.onPlaybackState({ playing: false, fraction: playIndex / Math.max(1, playbackFrames.length - 1), speed: SPEEDS[speedIdx] });
  }
  ensureAnimLoop();
}

function scrubPlan(fraction0to1) {
  jogAnimCtrl.cancel();
  if (!playbackFrames.length) rebuildPlaybackFrames();
  if (!playbackFrames.length) return;
  liveInterpActive = false;
  playing = false;
  const frac = Math.max(0, Math.min(1, Number(fraction0to1) || 0));
  playIndex = Math.round(frac * (playbackFrames.length - 1));
  applyPlaybackFrame(playbackFrames[playIndex]);
  refreshPlaybackControls();
  render();
  ensureAnimLoop();
}

function setCallbacks(cbs = {}) {
  callbacks = { ...callbacks, ...cbs };
}

async function readRobot() {
  let reply;
  try {
    reply = await (await fetch("/api/test/robot", { method: "POST", headers: { "Content-Type": "application/json" }, body: "{}" })).json();
  } catch {
    showNotice("fail", "로봇 상태를 읽지 못했습니다.");
    return;
  }
  if (!reply.ok) {
    showNotice("fail", reply.reason);
    return;
  }
  if (model && data?.real) setJoints(reply.joints_deg, "지금 자세");
  else placeTool(reply.tool_pose, "지금 자세");
  writeLegend(data);
  showNotice("ok", "로봇 자세를 읽었습니다. 로봇은 움직이지 않았습니다.");
  render();
}

function setRunningState(running) {
  isRunning = Boolean(running);
  if (!isRunning && liveInterpActive) {
    liveInterpActive = false;
    if (liveTargetJoints && model) {
      applyLiveVisualPose(liveTargetJoints, liveHeldId, liveLabelText, liveHeldCarryDz);
    }
  }
  gizmo.sync();
  render();
  ensureAnimLoop();
}

function setPrecisionGrid(enabled) {
  precisionGridEnabled = Boolean(enabled);
  precisionGridGroup.visible = precisionGridEnabled;
  if (precisionGridEnabled && data && precisionGridGroup.children.length === 0) {
    buildPrecisionGrid(data, floorZ);
  }
  gizmo.sync();
  render();
}

function isPrecisionGridEnabled() {
  return precisionGridEnabled;
}

function setIkReachVisible(enabled) {
  ikReachVisible = Boolean(enabled);
  ikReachGroup.visible = ikReachVisible;
  if (ikReachVisible && data && ikReachGroup.children.length === 0) {
    buildIkReachOverlay(data, floorZ);
  }
  render();
}

function isIkReachVisible() {
  return ikReachVisible;
}

function setCameraRangeVisible(enabled) {
  cameraRangeVisible = Boolean(enabled);
  if (cameraRangeGroup) cameraRangeGroup.visible = cameraRangeVisible;
  render();
}

function isCameraRangeVisible() {
  return cameraRangeVisible;
}

function getCurrentPoseSnapshot() {
  if (!data) return null;
  return {
    current_joints: Array.isArray(liveDisplayJoints) ? [...liveDisplayJoints] : (data.current_joints || data.home_joints || null),
    current_pose: data.current_pose || null,
    current_flange_pose: data.current_flange_pose || null,
    gripper_open: data.gripper_open !== false,
    tool_offset_mm: Number(data.tool_offset_mm || 0),
  };
}

function animateJogJoints(pathJoints, finalPatch = null) {
  playing = false;
  liveInterpActive = false;
  if (finalPatch && data) {
    if (finalPatch.current_joints !== undefined) data.current_joints = finalPatch.current_joints;
    if (finalPatch.current_pose !== undefined) data.current_pose = finalPatch.current_pose;
    if (finalPatch.current_flange_pose !== undefined) data.current_flange_pose = finalPatch.current_flange_pose;
    if (finalPatch.gripper_open !== undefined) data.gripper_open = finalPatch.gripper_open;
    if (finalPatch.held_object_id !== undefined) data.held_object_id = finalPatch.held_object_id;
  }
  if (!Array.isArray(pathJoints) || pathJoints.length < 2 || !model || reducedMotionQuery.matches) {
    jogAnimCtrl.cancel();
    if (finalPatch) applyScenePatch(finalPatch);
    if (typeof callbacks.onRobotPoseUpdated === "function") {
      callbacks.onRobotPoseUpdated(getCurrentPoseSnapshot());
    }
    return;
  }
  const durationMs = Math.min(460, Math.max(180, pathJoints.length * 16));
  jogAnimCtrl.start({
    path: pathJoints,
    startedMs: performance.now(),
    durationMs,
    heldId: finalPatch?.held_object_id ?? liveHeldId,
    finalPatch,
  });
  ensureAnimLoop();
}

// ---- 기본 UI 이벤트 연결 ----
if (view && typeof ResizeObserver !== "undefined") {
  let viewResizeRaf = 0;
  new ResizeObserver(() => {
    if (viewResizeRaf) return;
    viewResizeRaf = requestAnimationFrame(() => {
      viewResizeRaf = 0;
      resize();
    });
  }).observe(view);
}
window.addEventListener("twin-changed", () => reload());
window.addEventListener("role-changed", (ev) => {
  if (ev?.detail?.role === "operator") {
    requestAnimationFrame(() => {
      resize();
      render();
      ensureAnimLoop();
    });
  } else {
    stopAnimLoop();
    updateCoordHud(null);
    if (pathActionsEl) pathActionsEl.hidden = true;
  }
});
document.addEventListener("visibilitychange", () => {
  if (document.hidden) {
    stopAnimLoop();
    updateCoordHud(null);
  } else {
    ensureAnimLoop();
  }
});

document.getElementById("twin-reload")?.addEventListener("click", () => reload({ resetView: true }));
document.getElementById("twin-all")?.addEventListener("click", setViewAll);
document.getElementById("twin-top")?.addEventListener("click", setViewTop);
document.getElementById("twin-pick")?.addEventListener("click", () => data?.grasp && aimAt(data.grasp.pick));
document.getElementById("twin-place")?.addEventListener("click", () => data?.grasp && aimAt(data.grasp.place));
document.getElementById("twin-robot")?.addEventListener("click", () => data && readRobot());

playBtn?.addEventListener("click", () => {
  if (playing) pausePlan();
  else playPlan();
});
scrubInput?.addEventListener("input", () => {
  scrubPlan(Number(scrubInput.value) / 1000);
});
speedBtn?.addEventListener("click", () => {
  speedIdx = (speedIdx + 1) % SPEEDS.length;
  speedBtn.textContent = `${SPEEDS[speedIdx]}x`;
});

// ---- 외부 공개 컨트롤러 API (Task 7 operator_ui.js에서 사용) ----
export const twinScene = {
  getData: () => data,
  reload,
  applyScenePatch,
  setCallbacks,
  setToolMode,
  setSelectedObjectId,
  setQueuedObjects,
  setSelectedObstacleId,
  setDirectTargetMarker,
  setSavedPlaces,
  setViaPoints,
  getSelectedViaIndex: () => (viaPoints[selectedViaIndex] ? selectedViaIndex : viaPoints.length - 1),
  isDragging: () => gizmo.isDragging(),
  setDraftPlan,
  clearDraftPlan,
  setLiveRobotState,
  setRunningState,
  setPrecisionGrid,
  isPrecisionGridEnabled,
  setIkReachVisible,
  isIkReachVisible,
  setCameraRangeVisible,
  isCameraRangeVisible,
  animateJogJoints,
  getCurrentPoseSnapshot,
  setViewAll,
  setViewTop,
  playPlan,
  pausePlan,
  scrubPlan,
  highlightCollidingObstacles,
  showNotice,
  projectToOverlay: (pos, el, opts) => gizmo.projectToOverlay(pos, el, opts),
};

window.twinScene = twinScene;
initOperatorUI(twinScene);
reload({ resetView: true });
