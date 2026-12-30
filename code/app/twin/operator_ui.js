// ADV_ROBOT 디지털 트윈 — 작업자 HMI 컨트롤러.
// - 3D 모드 도구막대, Pick&Place / 직접 이동 / 경유점 / 장애물 편집, 매크로·2모드 루프,
//   3D 플로팅 확인 버튼(✓ / ▲ / ✕), 실행·일시정지·중단 및 run_status 폴링을 연결한다.
// - 숫자 입력 없이 클릭과 드래그만으로 전체 작업 흐름이 동작한다.

import { classifyDraftPlanAlert } from "./scene_helpers.js";

const POLL_RUNNING_MS = 60;
const POLL_PAUSED_MS = 250;
const CONTINUOUS_REPEAT_COUNT = 9999;
const MAX_SEEDED_VIA_POINTS = 4;

const COORD_KIND_LABELS = {
  object: "물체",
  floor: "바닥",
  obstacle_top: "장애물 위",
  obstacle: "장애물",
  via: "경유점",
  direct: "이동 목표",
};

const GUIDE_TITLES = {
  pick_place: "물체 옮기기",
  direct_move: "직접 이동",
  via_point: "경유점 수정",
  add_box: "상자 장애물 추가",
  add_cylinder: "원기둥 장애물 추가",
  edit: "장애물 선택 · 편집",
};

const VALID_TOOLS = Object.keys(GUIDE_TITLES);

const CONFIRM_APPROVE_TITLE = "새 경로 확정";
const CONFIRM_APPROVE_BODY = "이 새로운 경로를 확정하고 작업을 이어서 하시겠습니까?";
const CONFIRM_CANCEL_TITLE = "작업 취소";
const CONFIRM_CANCEL_BODY = "현재 경로를 취소하고 작업을 정지하시겠습니까?";
const VIA_EDIT_HINT = "경유점의 4방향 화살표를 드래그해 경로를 수정하세요";

function $(selector, root = document) {
  return root ? root.querySelector(selector) : null;
}

function el(tag, props = {}, ...children) {
  const node = document.createElement(tag);
  Object.assign(node, props);
  node.append(...children.filter((c) => c !== null && c !== undefined));
  return node;
}

function deepClone(value) {
  if (value === null || value === undefined || typeof value !== "object") return value;
  if (Array.isArray(value)) return value.map(deepClone);
  const out = {};
  for (const [k, v] of Object.entries(value)) out[k] = deepClone(v);
  return out;
}

function fmt1(v) {
  return typeof v === "number" && Number.isFinite(v) ? v.toFixed(1) : "—";
}

function fmtSec(v) {
  return typeof v === "number" && Number.isFinite(v) ? `${v.toFixed(1)}초` : "—";
}

function apiCall(path, body) {
  if (typeof window.appApi === "function") return window.appApi(path, body);
  const options = body === undefined
    ? {}
    : { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) };
  return fetch(path, options)
    .then((r) => r.json())
    .catch(() => ({ ok: false, reason: "앱 서버에 연결하지 못했습니다." }));
}

function askConfirm(title, text, items = [], okLabel = "예", cancelLabel = "아니오") {
  if (typeof window.appConfirm === "function") {
    return window.appConfirm(title, text, items, okLabel, cancelLabel);
  }
  return Promise.resolve(window.confirm(`${title}\n\n${text}`));
}

function normalizeViaPoint(pt) {
  return {
    x_mm: Math.round(Number(pt.x_mm) * 10) / 10,
    y_mm: Math.round(Number(pt.y_mm) * 10) / 10,
    z_mm: Math.round(Number(pt.z_mm) * 10) / 10,
  };
}

function midpointViaPoint(a, b) {
  return normalizeViaPoint({
    x_mm: (Number(a.x_mm) + Number(b.x_mm)) * 0.5,
    y_mm: (Number(a.y_mm) + Number(b.y_mm)) * 0.5,
    z_mm: (Number(a.z_mm) + Number(b.z_mm)) * 0.5,
  });
}

function downsampleViaPoints(candidates) {
  if (candidates.length <= MAX_SEEDED_VIA_POINTS) return candidates;
  const picked = [];
  for (let i = 0; i < MAX_SEEDED_VIA_POINTS; i += 1) {
    const idx = Math.round((i * (candidates.length - 1)) / (MAX_SEEDED_VIA_POINTS - 1));
    picked.push(candidates[idx]);
  }
  return picked;
}

export function extractEditableViaPoints(plan, stepIndex = null) {
  const safe = Array.isArray(plan?.safe_path) ? plan.safe_path : [];
  if (!safe.length) return [];

  let stepWps = safe.filter((wp) => wp && typeof wp === "object");
  if (typeof stepIndex === "number" && stepWps.some((wp) => typeof wp.step_index === "number")) {
    const filtered = stepWps.filter((wp) => wp.step_index === stepIndex);
    if (filtered.length === 0) return [];
    stepWps = filtered;
  }

  const closeIdx = stepWps.findIndex((wp) => wp.gripper_action === "close");
  const openIdx = closeIdx >= 0
    ? stepWps.findIndex((wp, idx) => idx > closeIdx && wp.gripper_action === "open")
    : -1;

  let candidates = [];
  if (closeIdx >= 0 && openIdx > closeIdx) {
    const carrySlice = stepWps.slice(closeIdx + 1, openIdx);
    if (carrySlice.length < 2) return [];
    const carryDetours = carrySlice.filter((wp) => wp.is_detour);
    if (carryDetours.length > 0) {
      candidates = carryDetours;
    } else if (carrySlice.length > 2) {
      const inner = carrySlice.slice(1, -1).filter((wp) => !wp.gripper_action);
      candidates = inner.length > 0
        ? inner
        : [midpointViaPoint(carrySlice[0], carrySlice[carrySlice.length - 1])];
    } else {
      return [midpointViaPoint(carrySlice[0], carrySlice[carrySlice.length - 1])];
    }
  } else {
    const detours = stepWps.filter((wp) => wp.is_detour);
    if (detours.length > 0) {
      candidates = detours;
    } else if (stepWps.length > 2) {
      candidates = stepWps.slice(1, -1).filter((wp) => !wp.gripper_action);
    } else if (stepWps.length === 2) {
      return [midpointViaPoint(stepWps[0], stepWps[1])];
    }
  }

  if (!candidates.length) return [];
  return downsampleViaPoints(candidates).map(normalizeViaPoint);
}

function describePlaceSurface(place) {
  if (!place) return "미지정";
  if (place.landing_obstacle_id) return `장애물 윗면 (${place.landing_obstacle_id})`;
  return "작업대 바닥";
}

function stepLabel(step, index) {
  if (!step) return `${index + 1}단계`;
  if (step.action === "pick_place") {
    const cls = step.object?.class || "물체";
    const id = step.object_id || step.object?.id || "";
    const dest = step.place?.landing_obstacle_id ? "장애물 위" : "바닥";
    return `${cls}${id ? ` (${id})` : ""} → ${dest}`;
  }
  if (step.action === "direct_move") {
    const gripText = step.gripper_action === "open" ? " · 열기" : step.gripper_action === "close" ? " · 닫기" : "";
    return `직접 이동 (Z ${Math.round(step.target?.z_mm ?? 0)})${gripText}`;
  }
  if (step.action === "home") return "홈 자세 이동";
  return `${step.action || "작업"}`;
}

function applyViaPointsToRequest(req, viaPoints, forceOverride = false, editStepIndex = null) {
  if (!req) return null;
  const copy = deepClone(req);
  const vias = viaPoints.map(normalizeViaPoint);
  if (copy.action === "macro" && Array.isArray(copy.steps) && copy.steps.length > 0) {
    const explicitIdx = typeof editStepIndex === "number"
      ? editStepIndex
      : (typeof copy._editStepIndex === "number" ? copy._editStepIndex : null);
    if (forceOverride || vias.length > 0 || explicitIdx !== null) {
      const targetIdx = explicitIdx !== null && copy.steps[explicitIdx]
        ? explicitIdx
        : 0;
      copy.steps[targetIdx].via_points = vias;
    }
    delete copy._editStepIndex;
    return copy;
  }
  delete copy._editStepIndex;
  copy.via_points = vias;
  return copy;
}

const SAVED_PLACE_Z_TOL_MM = 5;

export function initOperatorUI(twinScene) {
  if (!twinScene) return null;

  // ---- DOM 참조 ----
  const dom = {
    toolBtns: Array.from(document.querySelectorAll("[data-twin-tool]")),
    scanBtn: $("#twin-scan"),
    gridToggleBtn: $("#twin-grid-toggle"),
    homeBtn: $("#twin-home-btn"),
    simResetBtn: $("#twin-sim-reset"),
    actApprove: $("#twin-act-approve"),
    actEdit: $("#twin-act-edit"),
    actReject: $("#twin-act-reject"),
    statusPill: $("#twin-status-pill"),
    movingBanner: $("#moving"),

    guideTitle: $("#op-guide-title"),
    guideText: $("#op-guide-text"),
    coordKind: $("#op-coord-kind"),
    coordSnap: $("#op-coord-snap"),
    coordX: $("#op-coord-x"),
    coordY: $("#op-coord-y"),
    coordZ: $("#op-coord-z"),
    directGripperGroup: $("#op-direct-gripper"),
    gripperBtns: Array.from(document.querySelectorAll("[data-gripper-action]")),
    viaBar: $("#op-via-bar"),
    viaCount: $("#op-via-count"),
    viaClearBtn: $("#op-via-clear"),
    addMacroBtn: $("#op-add-macro"),

    placeCurrent: $("#op-place-current"),
    placeForm: $("#op-place-form"),
    placeName: $("#op-place-name"),
    placeSaveBtn: $("#op-place-save"),
    placeList: $("#op-place-list"),

    collisionCard: $("#op-collision-card"),
    collisionTitle: $("#op-collision-title"),
    collisionBody: $("#op-collision-body"),
    detourSummary: $("#op-detour-summary"),

    loopTabs: Array.from(document.querySelectorAll("[data-loop-mode]")),
    fixedPanel: $("#op-fixed-panel"),
    autoPanel: $("#op-auto-panel"),
    stepList: $("#op-step-list"),
    repeatOneBtn: $("#op-repeat-one"),
    repeatMinusBtn: $("#op-repeat-minus"),
    repeatVal: $("#op-repeat-val"),
    repeatPlusBtn: $("#op-repeat-plus"),
    repeatInfBtn: $("#op-repeat-inf"),
    simRespawn: $("#op-sim-respawn"),
    rescanLoop: $("#op-rescan-loop"),
    simAuto: $("#op-sim-auto"),
    autoSimAuto: $("#op-auto-sim-auto"),
    autoDestLabel: $("#op-auto-dest-label"),
    previewAllBtn: $("#op-preview-all"),
    clearStepsBtn: $("#op-clear-steps"),
    macroSelect: $("#op-macro-select"),
    macroSaveBtn: $("#op-macro-save"),
    macroDeleteBtn: $("#op-macro-delete"),

    obstacleCount: $("#op-obstacle-count"),
    obstacleList: $("#op-obstacle-list"),
    obstaclesClearBtn: $("#op-obstacles-clear"),

    confirmBox: $("#op-confirm-box"),
    runProgress: $("#op-run-progress"),
    estop: $("#op-estop"),
    goBtn: $("#op-go"),
    stopLoopBtn: $("#op-stop-loop"),
  };

  // ---- 작업자 UI 상태 ----
  const ui = {
    real: document.body.classList.contains("real"),
    toolMode: "pick_place",
    editingFromDetour: false,
    editingStepIndex: null,
    detourSeededVia: false,
    autoSelectedForLoop: false,
    gripperAction: "keep",
    selectedObject: null,
    directTarget: null,
    viaPoints: [],
    activeTask: null,         // 현재 미리보기 중인 단일/매크로 요청 원본
    lastExecutedReq: null,    // 실행 중인 루프의 원본 요청
    draftPlan: null,          // 마지막 /api/twin/plan 또는 pending_confirm.plan 결과
    loopMode: "fixed_sequence",
    macroSteps: [],
    repeatCount: 3,
    repeatInfinite: false,
    autoDest: null,           // { x_mm, y_mm, z_surface_mm, landing_obstacle_id }
    macros: [],
    savedPlaces: [],
    chosenPlace: null,
    chosenPlaceId: null,
    obstacles: [],
    selectedObstacleId: null,
    pinnedCoord: null,

    runState: "idle",         // idle | running | paused_for_confirm | done | stopped | error
    runContinuous: false,
    pausedConfirmToken: null,
    pausedNextObject: null,
    pausedPlace: null,
    pausedReason: "",
    overridePlanToken: null,
    lastRenderedPendingToken: null,
    pollTimer: null,
    planSeq: 0,
    requestBusy: false,
    macroActionBusy: false,
  };

  // ---- 상태 도우미 ----
  function isActiveRun() {
    return ui.runState === "running" || ui.runState === "paused_for_confirm";
  }

  function isRealMode() {
    const data = twinScene.getData();
    if (data && typeof data.real === "boolean") return data.real;
    return ui.real || document.body.classList.contains("real");
  }

  function setStatusPill(kind, text) {
    if (!dom.statusPill) return;
    dom.statusPill.className = kind ? `twin-status-pill ${kind}` : "twin-status-pill";
    dom.statusPill.textContent = text;
  }

  function findObjectById(id) {
    const list = twinScene.getData()?.objects || [];
    return list.find((o) => String(o.id) === String(id)) || null;
  }

  function getSimAutoChecked() {
    return Boolean(dom.simAuto?.checked || dom.autoSimAuto?.checked);
  }

  function syncModeVisibility() {
    const real = isRealMode();
    ui.real = real;
    if (dom.simResetBtn) dom.simResetBtn.hidden = real;
    const respawnLabel = dom.simRespawn?.closest("label");
    if (respawnLabel) respawnLabel.hidden = real;
    const simAutoLabel = dom.simAuto?.closest("label");
    if (simAutoLabel) simAutoLabel.hidden = real;
    const autoSimLabel = dom.autoSimAuto?.closest("label");
    if (autoSimLabel) autoSimLabel.hidden = real;
    const rescanLabel = dom.rescanLoop?.closest("label");
    if (rescanLabel) rescanLabel.hidden = !real;
    if (real && dom.rescanLoop && ui.repeatCount > 1 && !dom.rescanLoop.dataset.userTouched) {
      dom.rescanLoop.checked = true;
    }
  }

  function renderCoordBar(info) {
    const gridOn = typeof twinScene.isPrecisionGridEnabled === "function"
      ? Boolean(twinScene.isPrecisionGridEnabled())
      : false;
    if (dom.coordSnap) {
      dom.coordSnap.hidden = !gridOn;
      dom.coordSnap.textContent = info?.snapped ? "5 mm 스냅 적용" : "5 mm 스냅";
    }
    if (!info) {
      if (dom.coordKind) dom.coordKind.textContent = "좌표 대기";
      if (dom.coordX) dom.coordX.textContent = "—";
      if (dom.coordY) dom.coordY.textContent = "—";
      if (dom.coordZ) dom.coordZ.textContent = "—";
      return;
    }
    if (dom.coordKind) {
      dom.coordKind.textContent = COORD_KIND_LABELS[info.kind] || String(info.kind || "좌표");
    }
    if (dom.coordX) dom.coordX.textContent = fmt1(Number(info.x_mm));
    if (dom.coordY) dom.coordY.textContent = fmt1(Number(info.y_mm));
    if (dom.coordZ) dom.coordZ.textContent = fmt1(Number(info.z_mm));
  }

  function setPinnedCoord(info) {
    if (!info) {
      ui.pinnedCoord = null;
      renderCoordBar(null);
      return;
    }
    ui.pinnedCoord = {
      kind: info.kind || "direct",
      x_mm: Number(info.x_mm),
      y_mm: Number(info.y_mm),
      z_mm: Number(info.z_mm),
      snapped: Boolean(info.snapped),
    };
    renderCoordBar(ui.pinnedCoord);
  }

  function syncGridToggleUI(enabled) {
    const on = Boolean(enabled);
    if (dom.gridToggleBtn) {
      dom.gridToggleBtn.classList.toggle("active", on);
      dom.gridToggleBtn.setAttribute("aria-pressed", on ? "true" : "false");
    }
    if (dom.coordSnap) dom.coordSnap.hidden = !on;
  }

  function updateGuideText() {
    if (!dom.guideTitle || !dom.guideText) return;
    const mode = ui.toolMode;
    dom.guideTitle.textContent = GUIDE_TITLES[mode] || GUIDE_TITLES.pick_place;

    if (mode === "pick_place") {
      if (ui.loopMode === "auto_remaining") {
        dom.guideText.textContent = ui.autoDest
          ? "자동 감지 적재 위치가 지정되었습니다. 실행하거나 다른 위치를 클릭해 변경하세요."
          : "자동 감지 적재 위치(작업대 바닥 또는 장애물 윗면)를 3D에서 클릭하세요.";
      } else if (ui.selectedObject) {
        dom.guideText.textContent = "2단계: 놓을 곳을 클릭하거나, 저장한 위치의 「여기에 놓기」를 누르세요.";
      } else {
        dom.guideText.textContent = "1단계: 3D 화면에서 옮길 물체를 클릭한 뒤, 놓을 위치를 클릭하세요.";
      }
    } else if (mode === "direct_move") {
      dom.guideText.textContent = "목표 위치를 클릭한 뒤, 4방향 화살표를 드래그해 위치와 높이를 조절하세요. 「정밀 격자」를 켜면 5 mm 간격으로 맞춰집니다.";
    } else if (mode === "via_point") {
      dom.guideText.textContent = ui.editingFromDetour
        ? VIA_EDIT_HINT
        : "작업대 위를 클릭해 경유점을 추가하고, 경유점의 4방향 화살표를 드래그해 경로를 수정하세요.";
    } else if (mode === "add_box") {
      dom.guideText.textContent = "작업대 위를 클릭하거나 드래그해 상자 장애물을 배치하세요.";
    } else if (mode === "add_cylinder") {
      dom.guideText.textContent = "작업대 위를 클릭하거나 드래그해 원기둥 장애물을 배치하세요.";
    } else if (mode === "edit") {
      dom.guideText.textContent = "배치된 수동 장애물이나 경유점을 클릭해 위치·크기·높이를 조절하세요.";
    }
  }

  function updateViaBar() {
    if (dom.viaCount) dom.viaCount.textContent = `경유점 ${ui.viaPoints.length}개`;
    if (dom.viaBar) dom.viaBar.hidden = ui.toolMode !== "via_point" && ui.viaPoints.length === 0;
  }

  function setToolMode(mode, opts = {}) {
    const next = VALID_TOOLS.includes(mode) ? mode : "pick_place";
    ui.toolMode = next;
    if (!opts.keepDetourHint) ui.editingFromDetour = false;
    dom.toolBtns.forEach((btn) => {
      const active = btn.dataset.twinTool === next;
      btn.classList.toggle("active", active);
      btn.setAttribute("aria-pressed", active ? "true" : "false");
    });
    if (dom.directGripperGroup) dom.directGripperGroup.hidden = next !== "direct_move";
    updateViaBar();
    updateGuideText();
    twinScene.setToolMode(next);
  }

  function setGripperAction(action) {
    ui.gripperAction = ["keep", "open", "close"].includes(action) ? action : "keep";
    dom.gripperBtns.forEach((btn) => {
      const active = btn.dataset.gripperAction === ui.gripperAction;
      btn.classList.toggle("active", active);
      btn.setAttribute("aria-pressed", active ? "true" : "false");
    });
    if (ui.toolMode === "direct_move" && ui.directTarget && ui.activeTask?.action === "direct_move") {
      ui.activeTask = {
        ...ui.activeTask,
        gripper_action: ui.gripperAction === "keep" ? "" : ui.gripperAction,
      };
      planTask(ui.activeTask, { preserveVia: true });
    }
  }

  function clearViaPointsState() {
    ui.viaPoints = [];
    ui.editingFromDetour = false;
    ui.editingStepIndex = null;
    ui.detourSeededVia = false;
    twinScene.setViaPoints([]);
    updateViaBar();
  }

  function ensureAutoSelectedForLoop() {
    if (ui.loopMode !== "auto_remaining") return;
    const objects = twinScene.getData()?.objects || [];
    if (!objects.length) return;
    const stillExists = ui.selectedObject && objects.some((o) => String(o.id) === String(ui.selectedObject.id));
    if (!stillExists) {
      ui.selectedObject = objects[0];
      ui.autoSelectedForLoop = true;
      twinScene.setSelectedObjectId(objects[0].id);
    }
  }

  function setLoopMode(mode) {
    const next = mode === "auto_remaining" ? "auto_remaining" : "fixed_sequence";
    ui.loopMode = next;
    dom.loopTabs.forEach((btn) => {
      const active = btn.dataset.loopMode === next;
      btn.classList.toggle("active", active);
      btn.setAttribute("aria-selected", active ? "true" : "false");
      btn.tabIndex = active ? 0 : -1;
    });
    if (dom.fixedPanel) dom.fixedPanel.hidden = next !== "fixed_sequence";
    if (dom.autoPanel) dom.autoPanel.hidden = next !== "auto_remaining";

    // 자동 감지 탭에서 곧바로 바닥/장애물 윗면을 클릭해 목적지를 정할 수 있게 기본 물체를 내부 선택한다.
    if (next === "auto_remaining") {
      if (ui.detourSeededVia) clearViaPointsState();
      ensureAutoSelectedForLoop();
    } else if (next === "fixed_sequence" && ui.autoSelectedForLoop) {
      ui.selectedObject = null;
      ui.autoSelectedForLoop = false;
      twinScene.setSelectedObjectId(null);
    }
    updateGuideText();
    refreshControls();
  }

  function syncQueuedObjectBadges() {
    const ids = ui.macroSteps
      .filter((s) => s && s.action === "pick_place" && (s.object_id || s.object?.id))
      .map((s) => String(s.object_id || s.object.id));
    twinScene.setQueuedObjects(ids);
  }

  function updateCollisionCard(plan, extraReason = "") {
    if (!dom.collisionCard) return;
    const alertKind = classifyDraftPlanAlert(plan);
    const isReachLimit = alertKind === "reach_limit";
    const isDetour = alertKind === "detour";
    const isCollision = alertKind === "collision";
    const isBlocked = plan?.status === "blocked" || (plan && plan.ok === false);
    const hasWarn = Boolean(plan?.warning) || Boolean(extraReason);

    if (!plan && !extraReason) {
      dom.collisionCard.classList.remove("reach-limit");
      dom.collisionCard.hidden = true;
      return;
    }
    if (!isReachLimit && !isDetour && !isCollision && !isBlocked && !hasWarn) {
      dom.collisionCard.classList.remove("reach-limit");
      dom.collisionCard.hidden = true;
      return;
    }

    dom.collisionCard.classList.toggle("reach-limit", isReachLimit);
    dom.collisionCard.hidden = false;
    if (dom.collisionTitle) {
      if (isReachLimit) dom.collisionTitle.textContent = "도달 불가 · 이동 범위 확인";
      else if (isCollision || isBlocked) dom.collisionTitle.textContent = "경로 차단 · 이동 불가";
      else if (isDetour) dom.collisionTitle.textContent = "충돌 위험 감지 · 우회 경로 제안";
      else dom.collisionTitle.textContent = "확인 필요";
    }
    if (dom.collisionBody) {
      const parts = [];
      if (extraReason) parts.push(extraReason);
      if ((isReachLimit || isBlocked) && plan?.reason) parts.push(plan.reason);
      if (!isReachLimit && Array.isArray(plan?.colliding_obstacles) && plan.colliding_obstacles.length) {
        const names = plan.colliding_obstacles.map((id) => {
          const found = ui.obstacles.find((o) => o.id === id);
          return found?.label || id;
        });
        parts.push(`충돌 장애물: ${names.join(", ")}`);
      }
      if (plan?.warning) parts.push(plan.warning);
      dom.collisionBody.textContent = parts.join(" · ") || (isReachLimit ? "목표 위치가 로봇 이동 범위를 벗어납니다." : "장애물이 경로와 겹칩니다.");
    }
    if (dom.detourSummary) {
      const summaryParts = [];
      if (plan?.detour_summary) summaryParts.push(`우회 경로: ${plan.detour_summary}`);
      if (typeof plan?.estimated_s === "number" && plan.estimated_s > 0) {
        summaryParts.push(`예상 ${fmtSec(plan.estimated_s)}`);
      }
      if (isDetour) summaryParts.push("화면의 초록 ✓(확정), 노란 ▲(경유점 수정), 빨간 ✕(취소)를 누르세요.");
      dom.detourSummary.textContent = summaryParts.join(" · ");
      dom.detourSummary.hidden = summaryParts.length === 0;
    }
  }

  function refreshControls() {
    const canAddStep = Boolean(
      ui.activeTask
      && ["pick_place", "direct_move", "home"].includes(ui.activeTask.action)
      && !isActiveRun()
      && ui.draftPlan?.ok,
    );
    if (dom.addMacroBtn) dom.addMacroBtn.disabled = !canAddStep;

    const estopOk = Boolean(dom.estop?.checked);
    const pausedEditFailed = Boolean(ui.pausedConfirmToken && ui.draftPlan && ui.draftPlan.ok === false);
    const hasRunnableToken = Boolean((ui.pausedConfirmToken && !pausedEditFailed) || (ui.draftPlan?.ok && ui.draftPlan?.token));
    const canGo = hasRunnableToken && estopOk && ui.runState !== "running" && !ui.requestBusy;
    if (dom.goBtn) {
      dom.goBtn.disabled = !canGo;
      dom.goBtn.textContent = ui.pausedConfirmToken
        ? "새 경로 확정 · 작업 이어가기"
        : ui.draftPlan?.status === "detour_proposed"
          ? "우회 경로 확정 · 이동"
          : "경로 확정 · 로봇 이동";
    }
    if (dom.confirmBox) {
      dom.confirmBox.classList.toggle("ready", canGo);
    }
    if (dom.stopLoopBtn) dom.stopLoopBtn.hidden = !isActiveRun();
    if (dom.previewAllBtn) {
      const hasMacroTarget = ui.loopMode === "auto_remaining" ? Boolean(ui.autoDest) : ui.macroSteps.length > 0;
      dom.previewAllBtn.disabled = !hasMacroTarget || ui.runState === "running";
    }
    if (dom.clearStepsBtn) dom.clearStepsBtn.disabled = ui.macroSteps.length === 0 || ui.runState === "running";
    if (dom.macroDeleteBtn) dom.macroDeleteBtn.disabled = !dom.macroSelect?.value;
    if (dom.placeSaveBtn) dom.placeSaveBtn.disabled = !ui.chosenPlace;
    if (dom.scanBtn) dom.scanBtn.disabled = ui.runState === "running" || ui.requestBusy;
    if (dom.homeBtn) dom.homeBtn.disabled = ui.runState === "running" || ui.requestBusy;
    if (dom.simResetBtn) dom.simResetBtn.disabled = isActiveRun() || ui.requestBusy;
  }

  function buildSummaryItems(plan, isResume) {
    const items = [];
    if (isResume && ui.pausedReason) items.push(`대기 사유: ${ui.pausedReason}`);
    if (plan?.status === "detour_proposed") {
      items.push("상태: 장애물 충돌을 피하는 우회 경로");
      if (plan.detour_summary) items.push(`우회 방식: ${plan.detour_summary}`);
    } else {
      items.push("상태: 안전 경로 확인 완료");
    }
    if (Array.isArray(plan?.colliding_obstacles) && plan.colliding_obstacles.length) {
      items.push(`감지 장애물: ${plan.colliding_obstacles.join(", ")}`);
    }
    if (typeof plan?.estimated_s === "number" && plan.estimated_s > 0) {
      items.push(`예상 소요 시간: ${fmtSec(plan.estimated_s)}`);
    }
    if (ui.overridePlanToken) {
      items.push("수정됨: 작업자가 경유점을 조정한 새 경로를 사용합니다.");
    }
    if (isRealMode()) {
      items.push("멈추려면 펜던트 비상정지 버튼을 누르세요.");
    } else {
      items.push("시뮬레이션 모드: 실제 로봇은 움직이지 않습니다.");
    }
    return items;
  }

  function buildCancelItems() {
    if (isActiveRun()) {
      return [
        "진행 중이거나 확인 대기 중인 루프 작업을 정지합니다.",
        "이미 시작된 동작 구간이 끝나면 멈춥니다.",
      ];
    }
    return ["미리보기 중인 임시 경로와 경유점 설정을 취소합니다."];
  }

  function clearDraftState() {
    ui.draftPlan = null;
    ui.activeTask = null;
    ui.overridePlanToken = null;
    if (!ui.selectedObject) setPinnedCoord(null);
    updateCollisionCard(null);
    twinScene.clearDraftPlan();
    refreshControls();
  }

  // ---- 계획 요청 (/api/twin/plan) ----
  async function planTask(req, opts = {}) {
    if (!req) return null;
    if (ui.runState === "running") {
      twinScene.showNotice("warn", "로봇이 이동 중입니다. 멈춘 뒤 경로를 변경하세요.");
      return null;
    }
    const seq = ++ui.planSeq;
    const payload = opts.preserveVia
      ? deepClone(req)
      : applyViaPointsToRequest(req, ui.viaPoints, Boolean(opts.forceViaOverride), ui.editingStepIndex);
    if (!opts.keepActiveTask) ui.activeTask = deepClone(payload);

    setStatusPill("", "경로 계산 중…");
    const res = await apiCall("/api/twin/plan", payload);
    if (seq !== ui.planSeq) return null;

    if (!res) {
      twinScene.showNotice("fail", "경로 계획 응답을 받지 못했습니다.");
      setStatusPill("fail", "계획 실패");
      return null;
    }

    ui.draftPlan = res;
    if (ui.pausedConfirmToken) {
      ui.overridePlanToken = res.ok && res.token ? res.token : null;
    } else {
      ui.overridePlanToken = null;
    }

    const showActions = Boolean(
      ui.pausedConfirmToken
      || res.status === "detour_proposed"
      || res.status === "clear",
    );

    if (res.ok) {
      twinScene.setDraftPlan(res, { showFloatingActions: showActions });
      updateCollisionCard(res, ui.pausedReason);
      if (res.status === "detour_proposed") {
        twinScene.showNotice("warn", `충돌 위험이 감지되어 우회 경로를 제안했습니다. ${res.detour_summary || ""}`);
      } else if (ui.editingFromDetour) {
        twinScene.showNotice("info", VIA_EDIT_HINT);
      } else {
        const est = typeof res.estimated_s === "number" ? ` · 예상 ${fmtSec(res.estimated_s)}` : "";
        twinScene.showNotice("ok", `안전 경로 확인 완료${est}. 초록 ✓ 또는 아래 버튼으로 확정하세요.`);
      }
    } else {
      twinScene.setDraftPlan(res, { showFloatingActions: false });
      updateCollisionCard(res, ui.pausedReason);
      twinScene.showNotice("fail", res.reason || "안전한 경로를 찾지 못했습니다.");
    }

    refreshControls();
    return res;
  }

  function buildPausedEditRequest() {
    if (ui.pausedNextObject && (ui.pausedPlace || ui.autoDest)) {
      return {
        action: "pick_place",
        object_id: String(ui.pausedNextObject.id),
        object: ui.pausedNextObject,
        place: deepClone(ui.pausedPlace || ui.autoDest),
        via_points: ui.viaPoints.map(normalizeViaPoint),
      };
    }
    if (ui.pausedNextObject && ui.lastExecutedReq?.place) {
      return {
        action: "pick_place",
        object_id: String(ui.pausedNextObject.id),
        object: ui.pausedNextObject,
        place: deepClone(ui.lastExecutedReq.place),
        via_points: ui.viaPoints.map(normalizeViaPoint),
      };
    }
    if (ui.lastExecutedReq) {
      const copy = deepClone(ui.lastExecutedReq);
      if (copy.action === "macro") {
        if (typeof ui.editingStepIndex === "number") {
          copy._editStepIndex = ui.editingStepIndex;
        } else {
          const stepResults = ui.draftPlan?.step_results || [];
          const detourStep = stepResults.find((s) => s && (s.status === "detour_proposed" || s.status === "blocked"));
          if (detourStep && typeof detourStep.step_index === "number") {
            copy._editStepIndex = detourStep.step_index;
          }
        }
      }
      return copy;
    }
    return ui.activeTask ? deepClone(ui.activeTask) : null;
  }

  async function replanActiveTask(forceViaOverride = false) {
    if (ui.runState === "running") return;
    if (ui.pausedConfirmToken) {
      const pausedReq = buildPausedEditRequest();
      if (pausedReq) await planTask(pausedReq, { keepActiveTask: true, forceViaOverride });
      return;
    }
    if (ui.activeTask) {
      await planTask(ui.activeTask, { forceViaOverride });
    }
  }

  // ---- 승인 / 경유점 수정 / 취소 (플로팅 ✓ / ▲ / ✕ 및 사이드바 확정) ----
  async function handleApprove() {
    if (ui.runState === "running" || ui.requestBusy) return;
    const isResume = Boolean(ui.pausedConfirmToken);
    if (!isResume && (!ui.draftPlan?.ok || !ui.draftPlan?.token)) {
      twinScene.showNotice("warn", "먼저 실행할 안전 경로를 계획하세요.");
      return;
    }
    if (isRealMode() && !dom.estop?.checked) {
      twinScene.showNotice("warn", "비상정지 버튼 옆에 사람이 있는지 확인하고 아래 안전 확인란을 먼저 체크하세요.");
      dom.estop?.focus();
      return;
    }
    if (isResume && ui.overridePlanToken === null && ui.draftPlan && ui.draftPlan.ok === false) {
      twinScene.showNotice("fail", "수정 중인 경로가 안전하지 않습니다. 경유점을 다시 조절하세요.");
      return;
    }

    const summary = buildSummaryItems(ui.draftPlan, isResume);
    const yes = await askConfirm(CONFIRM_APPROVE_TITLE, CONFIRM_APPROVE_BODY, summary, "예", "아니오");
    if (!yes) return;

    if (dom.estop && !dom.estop.checked && !isRealMode()) {
      dom.estop.checked = true;
    }

    ui.requestBusy = true;
    refreshControls();
    try {
      if (isResume) {
        const body = {
          token: ui.pausedConfirmToken,
          confirm: true,
          estop_ok: true,
          sim_animate: !isRealMode(),
        };
        if (ui.overridePlanToken) body.override_plan_token = ui.overridePlanToken;
        const res = await apiCall("/api/twin/resume", body);
        if (!res?.ok) {
          twinScene.showNotice("fail", res?.reason || "작업을 재개하지 못했습니다.");
          return;
        }
        ui.pausedConfirmToken = null;
        ui.pausedNextObject = null;
        ui.pausedPlace = null;
        ui.pausedReason = "";
        ui.overridePlanToken = null;
        ui.lastRenderedPendingToken = null;
        clearViaPointsState();
        updateCollisionCard(null);
        twinScene.clearDraftPlan();
        ui.runState = "running";
        twinScene.setRunningState(true);
        if (dom.movingBanner) dom.movingBanner.hidden = !isRealMode();
        startPolling();
      } else {
        const req = ui.activeTask || {};
        const isMacro = req.action === "macro";
        const effectiveLoopMode = isMacro ? (req.loop_mode || ui.loopMode) : "single";
        const repeatCount = effectiveLoopMode === "fixed_sequence"
          ? (ui.repeatInfinite ? CONTINUOUS_REPEAT_COUNT : Math.max(1, ui.repeatCount))
          : 1;
        ui.runContinuous = effectiveLoopMode === "fixed_sequence" && ui.repeatInfinite;
        ui.lastExecutedReq = deepClone(req);

        const body = {
          token: ui.draftPlan.token,
          confirm: true,
          estop_ok: true,
          loop_mode: effectiveLoopMode,
          repeat_count: repeatCount,
          sim_respawn: !isRealMode() && Boolean(dom.simRespawn?.checked),
          rescan_each_loop: isRealMode() ? Boolean(dom.rescanLoop?.checked) : false,
          sim_auto_continue: !isRealMode() && getSimAutoChecked(),
          sim_animate: !isRealMode(),
        };
        const res = await apiCall("/api/twin/execute", body);
        if (!res?.ok) {
          twinScene.showNotice("fail", res?.reason || "작업을 시작하지 못했습니다.");
          return;
        }
        clearViaPointsState();
        ui.overridePlanToken = null;
        updateCollisionCard(null);
        twinScene.clearDraftPlan();
        ui.runState = "running";
        twinScene.setRunningState(true);
        if (dom.movingBanner) dom.movingBanner.hidden = !isRealMode();
        setStatusPill("ok", "실행 중");
        startPolling();
      }
    } finally {
      ui.requestBusy = false;
      refreshControls();
    }
  }

  function handleEditDetour() {
    if (!ui.draftPlan && !ui.pausedConfirmToken) return;
    const stepResults = Array.isArray(ui.draftPlan?.step_results) ? ui.draftPlan.step_results : [];
    const problemStep = stepResults.find((s) => s && (s.status === "detour_proposed" || s.status === "blocked"))
      || stepResults.find((s) => s && s.ok === false);
    ui.editingStepIndex = typeof problemStep?.step_index === "number" ? problemStep.step_index : 0;
    const seeded = extractEditableViaPoints(ui.draftPlan, ui.editingStepIndex);
    ui.viaPoints = seeded;
    ui.editingFromDetour = true;
    ui.detourSeededVia = true;
    twinScene.setViaPoints(seeded);
    setToolMode("via_point", { keepDetourHint: true });
    twinScene.showNotice("info", VIA_EDIT_HINT);
    updateViaBar();
    updateGuideText();
  }

  async function handleReject() {
    const items = buildCancelItems();
    const yes = await askConfirm(CONFIRM_CANCEL_TITLE, CONFIRM_CANCEL_BODY, items, "예", "아니오");
    if (!yes) return;

    if (isActiveRun()) {
      const res = await apiCall("/api/twin/stop", {});
      if (!res?.ok) {
        twinScene.showNotice("fail", res?.reason || "정지 요청을 보내지 못했습니다.");
        return;
      }
      twinScene.showNotice("warn", "작업 정지를 요청했습니다.");
      startPolling();
    } else {
      clearViaPointsState();
      clearDraftState();
      setToolMode("pick_place");
      twinScene.showNotice("info", "현재 경로를 취소했습니다.");
    }
    refreshControls();
  }

  // ---- 장애물 CRUD ----
  function revertObstacleScene() {
    twinScene.applyScenePatch({ obstacles: ui.obstacles });
    renderObstacleList();
  }

  async function commitObstacle(obs) {
    if (ui.runState === "running") {
      revertObstacleScene();
      twinScene.showNotice("warn", "로봇이 이동 중에는 장애물을 변경할 수 없습니다.");
      return;
    }
    const res = await apiCall("/api/twin/obstacles", { action: "upsert", obstacle: obs });
    if (!res?.ok) {
      revertObstacleScene();
      twinScene.showNotice("fail", res?.reason || "장애물을 저장하지 못했습니다.");
      return;
    }
    ui.obstacles = Array.isArray(res.obstacles) ? res.obstacles : [];
    ui.selectedObstacleId = obs.id;
    twinScene.applyScenePatch({ obstacles: ui.obstacles });
    renderObstacleList();
    if (ui.activeTask || ui.pausedConfirmToken) {
      await replanActiveTask();
    } else {
      twinScene.showNotice("ok", `장애물 "${obs.label || obs.id}"을(를) 저장했습니다.`);
    }
  }

  async function toggleObstacle(obsId, enabled) {
    if (ui.runState === "running") {
      revertObstacleScene();
      return;
    }
    const res = await apiCall("/api/twin/obstacles", { action: "toggle", id: obsId, enabled });
    if (!res?.ok) {
      revertObstacleScene();
      twinScene.showNotice("fail", res?.reason || "장애물 상태를 바꾸지 못했습니다.");
      return;
    }
    ui.obstacles = Array.isArray(res.obstacles) ? res.obstacles : [];
    twinScene.applyScenePatch({ obstacles: ui.obstacles });
    renderObstacleList();
    if (ui.activeTask || ui.pausedConfirmToken) await replanActiveTask();
  }

  async function deleteObstacle(obsId) {
    if (ui.runState === "running") {
      revertObstacleScene();
      return;
    }
    const res = await apiCall("/api/twin/obstacles", { action: "delete", id: obsId });
    if (!res?.ok) {
      revertObstacleScene();
      twinScene.showNotice("fail", res?.reason || "장애물을 삭제하지 못했습니다.");
      return;
    }
    ui.obstacles = Array.isArray(res.obstacles) ? res.obstacles : [];
    if (ui.selectedObstacleId === obsId) {
      ui.selectedObstacleId = null;
      twinScene.setSelectedObstacleId(null);
    }
    twinScene.applyScenePatch({ obstacles: ui.obstacles });
    renderObstacleList();
    if (ui.activeTask || ui.pausedConfirmToken) await replanActiveTask();
  }

  async function clearManualObstacles() {
    if (ui.runState === "running") {
      revertObstacleScene();
      return;
    }
    const yes = await askConfirm("수동 장애물 삭제", "직접 추가한 수동 장애물을 모두 삭제하시겠습니까?", [], "예", "아니오");
    if (!yes) return;
    const res = await apiCall("/api/twin/obstacles", { action: "clear" });
    if (!res?.ok) {
      revertObstacleScene();
      twinScene.showNotice("fail", res?.reason || "수동 장애물을 비우지 못했습니다.");
      return;
    }
    ui.obstacles = Array.isArray(res.obstacles) ? res.obstacles : [];
    ui.selectedObstacleId = null;
    twinScene.setSelectedObstacleId(null);
    twinScene.applyScenePatch({ obstacles: ui.obstacles });
    renderObstacleList();
    if (ui.activeTask || ui.pausedConfirmToken) await replanActiveTask();
  }

  function setChosenPlace(place, savedId = null) {
    ui.chosenPlace = place ? deepClone(place) : null;
    ui.chosenPlaceId = savedId;
    renderSavedPlaces();
    refreshControls();
  }

  function nextPlaceName() {
    const names = new Set(ui.savedPlaces.map((p) => p.name));
    let n = 1;
    while (names.has(`위치 ${n}`)) n += 1;
    return `위치 ${n}`;
  }

  function renderSavedPlaces() {
    const chosen = ui.chosenPlace;
    if (dom.placeCurrent) {
      dom.placeCurrent.textContent = chosen
        ? `고른 위치: X ${fmt1(chosen.x_mm)}, Y ${fmt1(chosen.y_mm)} mm · ${chosen.landing_obstacle_id ? "장애물 윗면" : "작업대 바닥"}`
        : "물체를 고른 뒤 3D 화면에서 놓을 곳을 클릭하세요.";
    }
    if (dom.placeName) dom.placeName.placeholder = nextPlaceName();
    twinScene.setSavedPlaces(ui.savedPlaces, ui.chosenPlaceId);
    if (!dom.placeList) return;
    if (!ui.savedPlaces.length) {
      dom.placeList.replaceChildren(el("li", { className: "op-step-empty", textContent: "저장한 위치가 없습니다." }));
      return;
    }
    dom.placeList.replaceChildren(...ui.savedPlaces.map((p) => {
      const text = el("span", {
        className: "op-place-label",
        textContent: `${p.name} · X ${fmt1(p.x_mm)}, Y ${fmt1(p.y_mm)}${p.on_obstacle ? " · 장애물 위" : ""}`,
      });
      const useBtn = el("button", {
        type: "button", className: "btn btn-quiet op-btn-xs", textContent: "여기에 놓기", ariaLabel: `${p.name}에 놓기`,
      });
      useBtn.addEventListener("click", () => useSavedPlace(p));
      const delBtn = el("button", {
        type: "button", className: "btn btn-quiet op-btn-xs", textContent: "삭제", ariaLabel: `${p.name} 삭제`,
      });
      delBtn.addEventListener("click", () => deleteSavedPlace(p));
      return el("li", { className: p.id === ui.chosenPlaceId ? "selected" : "" }, text, useBtn, delBtn);
    }));
  }

  async function saveChosenPlace() {
    if (!ui.chosenPlace) {
      twinScene.showNotice("warn", "먼저 물체를 고르고 놓을 곳을 클릭하세요.");
      return;
    }
    const chosen = ui.chosenPlace;
    const name = (dom.placeName?.value || "").trim() || nextPlaceName();
    const old = ui.savedPlaces.find((p) => p.name === name);
    if (old) {
      const yes = await askConfirm("위치 바꾸기", `"${name}" 위치를 지금 고른 위치로 바꾸시겠습니까?`, [], "예", "아니오");
      if (!yes) return;
    }
    const res = await apiCall("/api/twin/places", {
      action: "save",
      place: {
        name,
        x_mm: chosen.x_mm,
        y_mm: chosen.y_mm,
        z_surface_mm: chosen.z_surface_mm,
        on_obstacle: Boolean(chosen.landing_obstacle_id),
      },
    });
    if (!res?.ok) {
      twinScene.showNotice("fail", res?.reason || "위치를 저장하지 못했습니다.");
      return;
    }
    ui.savedPlaces = Array.isArray(res.saved_places) ? res.saved_places : [];
    if (dom.placeName) dom.placeName.value = "";
    if (ui.chosenPlace === chosen) ui.chosenPlaceId = ui.savedPlaces.find((p) => p.name === name)?.id || null;
    renderSavedPlaces();
    twinScene.showNotice("ok", `"${name}" 위치를 저장했습니다.`);
  }

  async function deleteSavedPlace(place) {
    const yes = await askConfirm("위치 삭제", `저장한 "${place.name}" 위치를 삭제하시겠습니까?`, [], "예", "아니오");
    if (!yes) return;
    const res = await apiCall("/api/twin/places", { action: "delete", id: place.id });
    if (!res?.ok) {
      twinScene.showNotice("fail", res?.reason || "위치를 삭제하지 못했습니다.");
      return;
    }
    ui.savedPlaces = Array.isArray(res.saved_places) ? res.saved_places : [];
    if (ui.chosenPlaceId === place.id) ui.chosenPlaceId = null;
    renderSavedPlaces();
  }

  function landingObstacleFor(place) {
    return (ui.obstacles || []).find((o) => {
      if (o.enabled === false) return false;
      const top = Number(o.z_base_mm) + Number(o.height_mm);
      if (Math.abs(top - place.z_surface_mm) > SAVED_PLACE_Z_TOL_MM) return false;
      const rad = (-Number(o.yaw_deg || 0) * Math.PI) / 180;
      const dx = place.x_mm - o.x_mm;
      const dy = place.y_mm - o.y_mm;
      const lx = dx * Math.cos(rad) - dy * Math.sin(rad);
      const ly = dx * Math.sin(rad) + dy * Math.cos(rad);
      if (o.kind === "cylinder") return Math.hypot(lx, ly) <= o.width_x_mm / 2;
      return Math.abs(lx) <= o.width_x_mm / 2 && Math.abs(ly) <= o.width_y_mm / 2;
    }) || null;
  }

  async function useSavedPlace(place) {
    if (ui.runState === "running" || ui.requestBusy) return;
    if (ui.loopMode !== "auto_remaining" && !ui.selectedObject) {
      twinScene.showNotice("warn", "먼저 3D 화면에서 옮길 물체를 클릭하세요.");
      return;
    }
    const landing = place.on_obstacle ? landingObstacleFor(place) : null;
    if (place.on_obstacle && !landing) {
      twinScene.showNotice("warn", `"${place.name}"은(는) 장애물 윗면에 저장한 위치인데, 지금 그 자리에 같은 높이의 장애물이 없습니다. 놓을 곳을 다시 고르세요.`);
      return;
    }
    await chooseDestination({
      x_mm: place.x_mm,
      y_mm: place.y_mm,
      z_surface_mm: landing ? Number(landing.z_base_mm) + Number(landing.height_mm) : twinScene.getData()?.table_z_mm,
      landing_obstacle_id: landing ? landing.id : null,
    }, place.id);
  }

  function renderObstacleList() {
    if (!dom.obstacleList) return;
    const list = ui.obstacles || [];
    const manualCount = list.filter((o) => o.source === "manual").length;
    if (dom.obstacleCount) dom.obstacleCount.textContent = String(list.length);
    if (dom.obstaclesClearBtn) dom.obstaclesClearBtn.disabled = manualCount === 0 || ui.runState === "running";

    if (!list.length) {
      dom.obstacleList.replaceChildren(
        el("li", { className: "op-step-empty", textContent: "감지되거나 추가된 장애물이 없습니다." }),
      );
      return;
    }

    dom.obstacleList.replaceChildren(...list.map((obs) => {
      const isManual = obs.source === "manual";
      const enabled = obs.enabled !== false;
      const chk = el("input", {
        type: "checkbox",
        checked: enabled,
        ariaLabel: `${obs.label || obs.id} 사용 여부`,
      });
      chk.addEventListener("change", () => toggleObstacle(obs.id, chk.checked));

      const nameBtn = el("button", {
        type: "button",
        className: "btn btn-quiet op-btn-xs",
        textContent: obs.label || obs.id,
        title: `${isManual ? "수동" : "자동"} · 높이 ${Math.round(obs.height_mm || 0)} mm`,
      });
      nameBtn.style.flex = "1 1 auto";
      nameBtn.style.textAlign = "left";
      nameBtn.style.overflow = "hidden";
      nameBtn.style.textOverflow = "ellipsis";
      nameBtn.addEventListener("click", () => {
        ui.selectedObstacleId = obs.id;
        twinScene.setSelectedObstacleId(obs.id);
        setToolMode("edit");
      });

      const tag = el("span", {
        className: "hint",
        textContent: `${isManual ? "수동" : "자동"} · H${Math.round(obs.height_mm || 0)}`,
      });
      tag.style.fontSize = "0.75rem";
      tag.style.whiteSpace = "nowrap";

      const rowChildren = [chk, nameBtn, tag];
      if (isManual) {
        const delBtn = el("button", {
          type: "button",
          className: "btn btn-quiet op-btn-xs",
          textContent: "삭제",
          ariaLabel: `${obs.label || obs.id} 삭제`,
        });
        delBtn.addEventListener("click", () => deleteObstacle(obs.id));
        rowChildren.push(delBtn);
      }
      return el("li", {}, ...rowChildren);
    }));
  }

  // ---- 매크로 단계 & 반복 & 프리셋 ----
  function renderRepeatControls() {
    if (dom.repeatVal) {
      dom.repeatVal.textContent = ui.repeatInfinite ? "연속" : `${ui.repeatCount}회`;
    }
    if (dom.repeatOneBtn) dom.repeatOneBtn.classList.toggle("active", !ui.repeatInfinite && ui.repeatCount === 1);
    if (dom.repeatInfBtn) dom.repeatInfBtn.classList.toggle("active", ui.repeatInfinite);
    if (dom.repeatMinusBtn) dom.repeatMinusBtn.disabled = ui.repeatInfinite || ui.repeatCount <= 1;
    if (dom.repeatPlusBtn) dom.repeatPlusBtn.disabled = ui.repeatInfinite || ui.repeatCount >= 99;
  }

  function renderStepList() {
    if (!dom.stepList) return;
    if (!ui.macroSteps.length) {
      dom.stepList.replaceChildren(
        el("li", { className: "op-step-empty", textContent: "등록된 단계가 없습니다. 3D에서 경로를 만든 뒤 추가하세요." }),
      );
      syncQueuedObjectBadges();
      refreshControls();
      return;
    }

    dom.stepList.replaceChildren(...ui.macroSteps.map((step, idx) => {
      const labelSpan = el("span", { textContent: `${idx + 1}. ${stepLabel(step, idx)}` });
      labelSpan.style.flex = "1 1 auto";
      labelSpan.style.minWidth = "0";
      labelSpan.style.overflow = "hidden";
      labelSpan.style.textOverflow = "ellipsis";
      labelSpan.style.whiteSpace = "nowrap";

      const upBtn = el("button", {
        type: "button",
        className: "btn btn-quiet op-btn-xs",
        textContent: "↑",
        disabled: idx === 0,
        ariaLabel: `${idx + 1}단계 위로 이동`,
      });
      upBtn.addEventListener("click", () => {
        const next = [...ui.macroSteps];
        [next[idx - 1], next[idx]] = [next[idx], next[idx - 1]];
        ui.macroSteps = next;
        renderStepList();
      });

      const downBtn = el("button", {
        type: "button",
        className: "btn btn-quiet op-btn-xs",
        textContent: "↓",
        disabled: idx === ui.macroSteps.length - 1,
        ariaLabel: `${idx + 1}단계 아래로 이동`,
      });
      downBtn.addEventListener("click", () => {
        const next = [...ui.macroSteps];
        [next[idx], next[idx + 1]] = [next[idx + 1], next[idx]];
        ui.macroSteps = next;
        renderStepList();
      });

      const delBtn = el("button", {
        type: "button",
        className: "btn btn-quiet op-btn-xs",
        textContent: "삭제",
        ariaLabel: `${idx + 1}단계 삭제`,
      });
      delBtn.addEventListener("click", () => {
        ui.macroSteps = ui.macroSteps.filter((_, i) => i !== idx);
        renderStepList();
      });

      const controls = el("span", {}, upBtn, downBtn, delBtn);
      controls.style.display = "inline-flex";
      controls.style.gap = "0.2rem";
      controls.style.flex = "none";

      return el("li", {}, labelSpan, controls);
    }));

    syncQueuedObjectBadges();
    refreshControls();
  }

  function renderMacroSelect() {
    if (!dom.macroSelect) return;
    const prev = dom.macroSelect.value;
    dom.macroSelect.replaceChildren(
      el("option", { value: "", textContent: "프리셋 선택…" }),
      ...ui.macros.map((m) => el("option", { value: String(m.id || ""), textContent: m.name || m.id || "이름 없음" })),
    );
    if (prev && ui.macros.some((m) => String(m.id) === prev)) {
      dom.macroSelect.value = prev;
    }
    refreshControls();
  }

  function addCurrentTaskToMacro() {
    if (!ui.activeTask || !["pick_place", "direct_move", "home"].includes(ui.activeTask.action)) return;
    const step = deepClone(ui.activeTask);
    if (!Array.isArray(step.via_points)) step.via_points = [];
    ui.macroSteps = [...ui.macroSteps, step];
    setLoopMode("fixed_sequence");
    renderStepList();
    twinScene.showNotice("ok", `매크로 ${ui.macroSteps.length}단계를 추가했습니다. 다음 물체를 선택하거나 「전체 미리보기」를 누르세요.`);
  }

  async function previewWholeMacro() {
    if (ui.loopMode === "auto_remaining") {
      if (!ui.autoDest) {
        twinScene.showNotice("warn", "3D 화면에서 적재 위치를 먼저 클릭하세요.");
        return;
      }
      const req = {
        action: "macro",
        loop_mode: "auto_remaining",
        place: deepClone(ui.autoDest),
        via_points: ui.viaPoints.map(normalizeViaPoint),
      };
      await planTask(req, { preserveVia: true });
      if (ui.draftPlan?.ok) twinScene.playPlan();
      return;
    }
    if (!ui.macroSteps.length) {
      twinScene.showNotice("warn", "먼저 매크로 단계를 1개 이상 추가하세요.");
      return;
    }
    const req = {
      action: "macro",
      loop_mode: "fixed_sequence",
      steps: deepClone(ui.macroSteps),
      repeat_count: ui.repeatInfinite ? CONTINUOUS_REPEAT_COUNT : Math.max(1, ui.repeatCount),
    };
    const res = await planTask(req, { preserveVia: true });
    if (res?.ok) twinScene.playPlan();
  }

  async function saveMacroPreset() {
    if (ui.macroActionBusy) return;
    if (ui.loopMode === "fixed_sequence" && !ui.macroSteps.length) {
      twinScene.showNotice("warn", "저장할 매크로 단계가 비어 있습니다.");
      return;
    }
    if (ui.loopMode === "auto_remaining" && !ui.autoDest) {
      twinScene.showNotice("warn", "저장할 자동 감지 적재 위치를 먼저 지정하세요.");
      return;
    }
    const defaultName = ui.loopMode === "auto_remaining"
      ? `자동 적재 ${ui.macros.length + 1}`
      : `순서 작업 ${ui.macros.length + 1}`;
    const name = window.prompt("저장할 매크로 이름을 입력하세요.", defaultName);
    if (name === null) return;
    const trimmed = name.trim();
    if (!trimmed) return;

    const macro = {
      name: trimmed,
      loop_mode: ui.loopMode,
      steps: ui.loopMode === "fixed_sequence" ? deepClone(ui.macroSteps) : [],
      place: ui.loopMode === "auto_remaining" ? deepClone(ui.autoDest) : null,
      repeat_count: ui.repeatCount,
      repeat_infinite: ui.repeatInfinite,
    };

    ui.macroActionBusy = true;
    try {
      const res = await apiCall("/api/twin/macros", { action: "save", macro });
      if (!res?.ok) {
        twinScene.showNotice("fail", res?.reason || "매크로를 저장하지 못했습니다.");
        return;
      }
      ui.macros = Array.isArray(res.macros) ? res.macros : [];
      renderMacroSelect();
      const saved = ui.macros.find((m) => m.name === trimmed);
      if (saved && dom.macroSelect) dom.macroSelect.value = String(saved.id);
      twinScene.showNotice("ok", `매크로 "${trimmed}"을(를) 저장했습니다.`);
    } finally {
      ui.macroActionBusy = false;
      refreshControls();
    }
  }

  function loadSelectedMacroPreset() {
    const id = dom.macroSelect?.value;
    if (!id) {
      refreshControls();
      return;
    }
    const preset = ui.macros.find((m) => String(m.id) === id);
    if (!preset) return;
    ui.repeatInfinite = Boolean(preset.repeat_infinite);
    ui.repeatCount = Math.max(1, Number(preset.repeat_count) || 1);
    renderRepeatControls();
    if (preset.loop_mode === "auto_remaining") {
      ui.autoDest = preset.place ? deepClone(preset.place) : null;
      if (dom.autoDestLabel) {
        dom.autoDestLabel.textContent = ui.autoDest
          ? `${describePlaceSurface(ui.autoDest)} (${fmt1(ui.autoDest.x_mm)}, ${fmt1(ui.autoDest.y_mm)} mm)`
          : "놓을 위치를 3D에서 클릭하세요";
      }
      setLoopMode("auto_remaining");
    } else {
      ui.macroSteps = Array.isArray(preset.steps) ? deepClone(preset.steps) : [];
      setLoopMode("fixed_sequence");
      renderStepList();
    }
    twinScene.showNotice("info", `매크로 "${preset.name || id}"을(를) 불러왔습니다.`);
    refreshControls();
  }

  async function deleteMacroPreset() {
    const id = dom.macroSelect?.value;
    if (!id) return;
    const preset = ui.macros.find((m) => String(m.id) === id);
    const yes = await askConfirm("매크로 삭제", `"${preset?.name || id}" 프리셋을 삭제하시겠습니까?`, [], "예", "아니오");
    if (!yes) return;
    const res = await apiCall("/api/twin/macros", { action: "delete", id });
    if (!res?.ok) {
      twinScene.showNotice("fail", res?.reason || "매크로를 삭제하지 못했습니다.");
      return;
    }
    ui.macros = Array.isArray(res.macros) ? res.macros : [];
    renderMacroSelect();
    twinScene.showNotice("info", "프리셋을 삭제했습니다.");
  }

  // ---- run_status 폴링 & 상태 동기화 ----
  function stopPolling() {
    if (ui.pollTimer !== null) {
      clearTimeout(ui.pollTimer);
      ui.pollTimer = null;
    }
  }

  function scheduleNextPoll() {
    stopPolling();
    const interval = ui.runState === "running" ? POLL_RUNNING_MS : POLL_PAUSED_MS;
    ui.pollTimer = setTimeout(pollRunStatus, interval);
  }

  function formatProgressText(st) {
    if (!st) return "";
    if (st.state === "paused_for_confirm") {
      return `확인 대기 중 · ${st.pending_confirm?.reason || st.message || "새 경로 확인이 필요합니다."}`;
    }
    if (st.state === "done") return st.message || "작업을 완료했습니다.";
    if (st.state === "stopped") return st.message || "작업을 중단했습니다.";
    if (st.state === "error") return `오류: ${st.error || st.message || "실행 실패"}`;
    if (st.loop_mode === "auto_remaining") {
      return `자동 감지 ${st.loop_current || 1}번째 물체 처리 중 · ${st.message || ""}`.trim();
    }
    const loopTotalLabel = (ui.runContinuous || st.loop_total >= CONTINUOUS_REPEAT_COUNT)
      ? "연속"
      : `${st.loop_total || 1}회`;
    const stepNo = (st.step_index || 0) + 1;
    if ((st.loop_total || 1) > 1 || (st.step_total || 1) > 1) {
      return `반복 ${st.loop_current || 1} / ${loopTotalLabel} · ${stepNo}단계 실행 중`;
    }
    return st.message || "로봇 이동 중…";
  }

  async function applyRunStatus(st) {
    if (!st || !st.ok) return;
    const prevState = ui.runState;
    ui.runState = st.state || "idle";
    twinScene.setRunningState(ui.runState === "running");

    const progressText = formatProgressText(st);
    if (dom.runProgress) {
      dom.runProgress.textContent = progressText;
      dom.runProgress.hidden = ui.runState === "idle" && !progressText;
    }

    if (st.state === "running") {
      if (dom.movingBanner) dom.movingBanner.hidden = !isRealMode();
      if (st.current_joints) {
        twinScene.setLiveRobotState(st.current_joints, st.held_object_id, progressText, st.held_carry_dz_mm);
      }
      setStatusPill("ok", progressText);
      refreshControls();
      scheduleNextPoll();
      return;
    }

    if (st.state === "paused_for_confirm") {
      if (dom.movingBanner) dom.movingBanner.hidden = true;
      if (st.current_joints) {
        twinScene.setLiveRobotState(st.current_joints, st.held_object_id, "새 경로 확인 대기", st.held_carry_dz_mm);
      }
      const pending = st.pending_confirm;
      if (pending && pending.token !== ui.lastRenderedPendingToken) {
        ui.lastRenderedPendingToken = pending.token;
        ui.pausedConfirmToken = pending.token;
        ui.pausedNextObject = pending.next_object || null;
        ui.pausedPlace = pending.place || null;
        ui.pausedReason = pending.reason || st.message || "";
        ui.overridePlanToken = null;
        ui.draftPlan = pending.plan || null;
        clearViaPointsState();
        if (pending.plan) {
          twinScene.setDraftPlan(pending.plan, { showFloatingActions: true });
        }
        updateCollisionCard(pending.plan, ui.pausedReason);
        twinScene.showNotice("warn", `${ui.pausedReason} 초록 ✓, 노란 ▲, 빨간 ✕ 버튼으로 결정하세요.`);
      }
      setStatusPill("warn", "확인 대기 중");
      refreshControls();
      scheduleNextPoll();
      return;
    }

    // 종료 상태: idle / done / stopped / error
    stopPolling();
    if (dom.movingBanner) dom.movingBanner.hidden = true;
    ui.pausedConfirmToken = null;
    ui.pausedNextObject = null;
    ui.pausedPlace = null;
    ui.pausedReason = "";
    ui.overridePlanToken = null;
    ui.lastRenderedPendingToken = null;
    ui.runContinuous = false;

    const wasActive = prevState === "running" || prevState === "paused_for_confirm";
    if (wasActive && ["done", "stopped", "error"].includes(st.state)) {
      updateCollisionCard(null);
      ui.draftPlan = null;
      clearViaPointsState();
      twinScene.clearDraftPlan();
      if (st.state === "done") {
        ui.activeTask = null;
        ui.selectedObject = null;
        ui.autoSelectedForLoop = false;
        twinScene.setSelectedObjectId(null);
        setStatusPill("ok", "작업 완료");
        twinScene.showNotice("ok", st.message || "작업을 완료했습니다.");
      } else if (st.state === "stopped") {
        setStatusPill("warn", "작업 중단됨");
        twinScene.showNotice("warn", st.message || "작업을 중단했습니다.");
      } else {
        setStatusPill("fail", "실행 오류");
        twinScene.showNotice("fail", st.error || st.message || "실행 중 오류가 발생했습니다.");
      }
      await twinScene.reload();
      if (st.state === "done") ensureAutoSelectedForLoop();
    }
    refreshControls();
  }

  async function pollRunStatus() {
    const st = await apiCall("/api/twin/run_status");
    if (!st || !st.ok) {
      if (isActiveRun()) scheduleNextPoll();
      return;
    }
    await applyRunStatus(st);
  }

  function startPolling() {
    stopPolling();
    pollRunStatus();
  }

  // ---- 빠른 상단 버튼 (장면 촬영 / 홈 자세 / 시뮬 초기화) ----
  async function handleScan() {
    if (ui.runState === "running" || ui.requestBusy) return;
    ui.requestBusy = true;
    refreshControls();
    setStatusPill("", "장면 촬영 중…");
    try {
      const res = await apiCall("/api/twin/scan", {});
      if (!res?.ok) {
        setStatusPill("fail", "촬영 실패");
        twinScene.showNotice("fail", res?.reason || "장면을 촬영하지 못했습니다.");
        return;
      }
      if (ui.loopMode !== "auto_remaining" && !ui.pausedConfirmToken) {
        ui.planSeq += 1;
        ui.selectedObject = null;
        twinScene.setSelectedObjectId(null);
        if (ui.activeTask?.action === "pick_place") {
          clearViaPointsState();
          clearDraftState();
        }
        setChosenPlace(null);
        updateGuideText();
      }
      ui.obstacles = Array.isArray(res.obstacles) ? res.obstacles : ui.obstacles;
      const prevFrameId = twinScene.getData()?.frame_id || null;
      const photoChanged = Boolean(res.photo) || (res.frame_id && res.frame_id !== prevFrameId);
      if (photoChanged) {
        await twinScene.reload();
      } else {
        twinScene.applyScenePatch({
          objects: res.objects,
          obstacles: res.obstacles,
          table_z_mm: res.table_z_mm,
          arm_in_view_warning: res.arm_in_view_warning,
          camera_setup: res.camera_setup,
        });
      }
      ensureAutoSelectedForLoop();
      renderObstacleList();
      if (res.arm_in_view_warning) {
        twinScene.showNotice("warn", "장면을 다시 인식했습니다. 로봇 팔이 작업대 안에 있어 가림이 생길 수 있습니다.");
      } else {
        twinScene.showNotice("ok", `장면을 다시 인식했습니다. 물체 ${(res.objects || []).length}개 · 장애물 ${(res.obstacles || []).length}개. 옮길 물체를 클릭하세요.`);
      }
      setStatusPill("ok", "촬영 완료");
      if (ui.activeTask) await replanActiveTask();
    } finally {
      ui.requestBusy = false;
      refreshControls();
    }
  }

  async function handlePlanHome() {
    if (ui.runState === "running" || ui.requestBusy) return;
    await planTask({ action: "home", via_points: [] }, { preserveVia: true });
    if (ui.draftPlan?.ok) {
      twinScene.showNotice("info", "홈 자세 이동 경로를 미리 보여 줍니다. 초록 ✓ 또는 아래 버튼으로 확정하세요.");
    }
  }

  async function handleSimReset() {
    if (isRealMode() || isActiveRun() || ui.requestBusy) return;
    ui.requestBusy = true;
    refreshControls();
    try {
      const res = await apiCall("/api/twin/sim/reset", {});
      if (!res?.ok) {
        twinScene.showNotice("fail", res?.reason || "시뮬레이션 장면을 초기화하지 못했습니다.");
        return;
      }
      ui.selectedObject = null;
      ui.autoSelectedForLoop = false;
      ui.directTarget = null;
      ui.activeTask = null;
      ui.draftPlan = null;
      ui.autoDest = null;
      setPinnedCoord(null);
      if (dom.autoDestLabel) dom.autoDestLabel.textContent = "놓을 위치를 3D에서 클릭하세요";
      twinScene.setSelectedObjectId(null);
      twinScene.setDirectTargetMarker(null);
      clearViaPointsState();
      setChosenPlace(null);
      twinScene.clearDraftPlan();
      updateCollisionCard(null);
      await twinScene.reload({ resetView: true });
      ensureAutoSelectedForLoop();
      twinScene.showNotice("ok", "시뮬레이션 장면을 처음 상태로 되돌렸습니다.");
    } finally {
      ui.requestBusy = false;
      refreshControls();
    }
  }

  async function chooseDestination(dest, savedId = null) {
    if (!dest) return;
    const place = {
      x_mm: Number(dest.x_mm),
      y_mm: Number(dest.y_mm),
      z_surface_mm: Number(dest.z_surface_mm ?? twinScene.getData()?.table_z_mm ?? 0),
      landing_obstacle_id: dest.landing_obstacle_id || null,
    };
    setChosenPlace(place, savedId);
    setPinnedCoord({
      kind: place.landing_obstacle_id ? "obstacle_top" : "floor",
      x_mm: place.x_mm,
      y_mm: place.y_mm,
      z_mm: place.z_surface_mm,
      snapped: Boolean(dest.snapped),
    });
    if (ui.loopMode === "auto_remaining") {
      ui.autoDest = place;
      if (dom.autoDestLabel) {
        dom.autoDestLabel.textContent = `${describePlaceSurface(place)} (${fmt1(place.x_mm)}, ${fmt1(place.y_mm)} mm)`;
      }
      updateGuideText();
      await planTask({
        action: "macro",
        loop_mode: "auto_remaining",
        place,
        via_points: ui.viaPoints.map(normalizeViaPoint),
      });
      return;
    }
    const obj = ui.selectedObject;
    if (!obj) {
      twinScene.showNotice("warn", "먼저 옮길 물체를 클릭하세요.");
      return;
    }
    await planTask({
      action: "pick_place",
      object_id: String(obj.id),
      object: obj,
      place,
      via_points: ui.viaPoints.map(normalizeViaPoint),
    });
  }

  // ---- twinScene 콜백 연결 ----
  twinScene.setCallbacks({
    onDataLoaded: (d) => {
      if (!d) return;
      ui.real = Boolean(d.real);
      ui.obstacles = Array.isArray(d.obstacles) ? d.obstacles : [];
      ui.macros = Array.isArray(d.macros) ? d.macros : [];
      ui.savedPlaces = Array.isArray(d.saved_places) ? d.saved_places : [];
      renderSavedPlaces();
      syncModeVisibility();
      ensureAutoSelectedForLoop();
      renderObstacleList();
      renderMacroSelect();
      renderRepeatControls();
      renderStepList();
      updateGuideText();
      if (d.run_status && ["running", "paused_for_confirm"].includes(d.run_status.state)) {
        applyRunStatus(d.run_status);
      } else {
        refreshControls();
      }
    },

    onCursorCoords: (info) => {
      if (info) renderCoordBar(info);
      else renderCoordBar(ui.pinnedCoord);
    },

    onPickObject: (obj) => {
      if (!obj) return;
      ui.selectedObject = obj;
      ui.autoSelectedForLoop = false;
      clearViaPointsState();
      if (obj.x_mm !== null && obj.x_mm !== undefined && obj.x_mm !== "" && Number.isFinite(Number(obj.x_mm))
        && obj.y_mm !== null && obj.y_mm !== undefined && obj.y_mm !== "" && Number.isFinite(Number(obj.y_mm))) {
        const hasTopZ = obj.z_top_mm !== null && obj.z_top_mm !== undefined && obj.z_top_mm !== ""
          && Number.isFinite(Number(obj.z_top_mm));
        const zVal = hasTopZ
          ? Number(obj.z_top_mm)
          : Number(twinScene.getData()?.table_z_mm ?? 0) + Number(obj.height_mm || 0);
        setPinnedCoord({ kind: "object", x_mm: obj.x_mm, y_mm: obj.y_mm, z_mm: zVal });
      }
      if (ui.loopMode === "auto_remaining") {
        updateGuideText();
        twinScene.showNotice("info", "자동 감지 적재 위치(바닥 또는 장애물 윗면)를 클릭하세요.");
        return;
      }
      updateGuideText();
      twinScene.showNotice("info", `${obj.class || "물체"} 선택됨 — 2단계: 놓을 위치(바닥 또는 장애물 윗면)를 클릭하세요.`);
    },

    onPickDestination: (dest) => chooseDestination(dest),

    onDirectTarget: async (pos) => {
      if (!pos) return;
      if (ui.detourSeededVia) clearViaPointsState();
      ui.directTarget = normalizeViaPoint(pos);
      setPinnedCoord({ kind: "direct", ...ui.directTarget, snapped: Boolean(pos.snapped) });
      twinScene.setDirectTargetMarker(ui.directTarget);
      await planTask({
        action: "direct_move",
        target: deepClone(ui.directTarget),
        gripper_action: ui.gripperAction === "keep" ? "" : ui.gripperAction,
        via_points: ui.viaPoints.map(normalizeViaPoint),
      });
    },

    onAddViaPoint: async (pos) => {
      if (!pos) return;
      const via = normalizeViaPoint(pos);
      ui.viaPoints = [...ui.viaPoints, via];
      setPinnedCoord({ kind: "via", ...via, snapped: Boolean(pos.snapped) });
      updateViaBar();
      await replanActiveTask(true);
    },

    onViaPointMoved: async (idx, pos) => {
      if (!pos || idx < 0 || idx >= ui.viaPoints.length) return;
      const via = normalizeViaPoint(pos);
      ui.viaPoints = ui.viaPoints.map((p, i) => (i === idx ? via : p));
      setPinnedCoord({ kind: "via", ...via, snapped: Boolean(pos.snapped) });
      updateViaBar();
      await replanActiveTask(true);
    },

    onSelectObstacle: (obsId) => {
      ui.selectedObstacleId = obsId || null;
    },

    onObstacleCommit: (obs) => {
      if (obs) commitObstacle(obs);
    },

    onPlaybackState: ({ playing, fraction }) => {
      if (isActiveRun()) return;
      if (playing) setStatusPill("ok", "미리보기 재생 중");
      else if (fraction >= 0.999) setStatusPill("ok", "미리보기 완료");
    },
  });

  // ---- DOM 이벤트 바인딩 ----
  dom.toolBtns.forEach((btn) => {
    btn.addEventListener("click", () => setToolMode(btn.dataset.twinTool));
  });

  dom.gripperBtns.forEach((btn) => {
    btn.addEventListener("click", () => setGripperAction(btn.dataset.gripperAction));
  });

  dom.viaClearBtn?.addEventListener("click", async () => {
    const wasEditing = ui.editingFromDetour || ui.viaPoints.length > 0;
    clearViaPointsState();
    updateGuideText();
    await replanActiveTask(wasEditing);
  });

  dom.placeForm?.addEventListener("submit", (event) => {
    event.preventDefault();
    saveChosenPlace();
  });
  dom.addMacroBtn?.addEventListener("click", addCurrentTaskToMacro);
  dom.scanBtn?.addEventListener("click", handleScan);
  dom.gridToggleBtn?.addEventListener("click", () => {
    const current = typeof twinScene.isPrecisionGridEnabled === "function"
      ? Boolean(twinScene.isPrecisionGridEnabled())
      : false;
    const next = !current;
    if (typeof twinScene.setPrecisionGrid === "function") twinScene.setPrecisionGrid(next);
    syncGridToggleUI(next);
    renderCoordBar(ui.pinnedCoord);
  });
  dom.homeBtn?.addEventListener("click", handlePlanHome);
  dom.simResetBtn?.addEventListener("click", handleSimReset);

  dom.actApprove?.addEventListener("click", handleApprove);
  dom.actEdit?.addEventListener("click", handleEditDetour);
  dom.actReject?.addEventListener("click", handleReject);

  dom.estop?.addEventListener("change", refreshControls);
  dom.goBtn?.addEventListener("click", handleApprove);
  dom.stopLoopBtn?.addEventListener("click", async () => {
    const res = await apiCall("/api/twin/stop", {});
    if (res?.ok) twinScene.showNotice("warn", "현재 구간이 끝나면 루프를 정지합니다.");
    startPolling();
  });

  dom.loopTabs.forEach((btn, idx) => {
    btn.addEventListener("click", () => setLoopMode(btn.dataset.loopMode));
    btn.addEventListener("keydown", (event) => {
      let nextIdx = -1;
      if (event.key === "ArrowRight") nextIdx = (idx + 1) % dom.loopTabs.length;
      else if (event.key === "ArrowLeft") nextIdx = (idx - 1 + dom.loopTabs.length) % dom.loopTabs.length;
      else if (event.key === "Home") nextIdx = 0;
      else if (event.key === "End") nextIdx = dom.loopTabs.length - 1;
      if (nextIdx >= 0) {
        event.preventDefault();
        dom.loopTabs[nextIdx].focus();
        setLoopMode(dom.loopTabs[nextIdx].dataset.loopMode);
      }
    });
  });

  dom.repeatOneBtn?.addEventListener("click", () => {
    ui.repeatInfinite = false;
    ui.repeatCount = 1;
    renderRepeatControls();
  });
  dom.repeatMinusBtn?.addEventListener("click", () => {
    ui.repeatInfinite = false;
    ui.repeatCount = Math.max(1, ui.repeatCount - 1);
    renderRepeatControls();
  });
  dom.repeatPlusBtn?.addEventListener("click", () => {
    ui.repeatInfinite = false;
    ui.repeatCount = Math.min(99, ui.repeatCount + 1);
    if (isRealMode() && dom.rescanLoop && ui.repeatCount > 1 && !dom.rescanLoop.dataset.userTouched) {
      dom.rescanLoop.checked = true;
    }
    renderRepeatControls();
  });
  dom.repeatInfBtn?.addEventListener("click", () => {
    ui.repeatInfinite = !ui.repeatInfinite;
    if (isRealMode() && dom.rescanLoop && ui.repeatInfinite && !dom.rescanLoop.dataset.userTouched) {
      dom.rescanLoop.checked = true;
    }
    renderRepeatControls();
  });
  dom.rescanLoop?.addEventListener("change", () => {
    dom.rescanLoop.dataset.userTouched = "1";
  });

  dom.previewAllBtn?.addEventListener("click", previewWholeMacro);
  dom.clearStepsBtn?.addEventListener("click", () => {
    ui.macroSteps = [];
    renderStepList();
  });
  dom.macroSelect?.addEventListener("change", loadSelectedMacroPreset);
  dom.macroSaveBtn?.addEventListener("click", saveMacroPreset);
  dom.macroDeleteBtn?.addEventListener("click", deleteMacroPreset);
  dom.obstaclesClearBtn?.addEventListener("click", clearManualObstacles);

  window.addEventListener("keydown", (event) => {
    if (event.key !== "Escape") return;
    if (document.querySelector("dialog[open]")) return;
    if (ui.toolMode === "add_box" || ui.toolMode === "add_cylinder") {
      setToolMode("pick_place");
    }
  });

  // ---- 초기 동기화 ----
  setToolMode("pick_place");
  setLoopMode("fixed_sequence");
  renderRepeatControls();
  renderStepList();
  renderObstacleList();
  syncGridToggleUI(typeof twinScene.isPrecisionGridEnabled === "function" ? twinScene.isPrecisionGridEnabled() : false);
  renderCoordBar(null);
  syncModeVisibility();
  refreshControls();

  return {
    getState: () => ({ ...ui }),
    setToolMode,
    setLoopMode,
    pollRunStatus,
    destroy: () => stopPolling(),
  };
}
