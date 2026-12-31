// ADV_ROBOT 디지털 트윈 — 작업자 HMI 컨트롤러.
// - A형 좌측 세로 인덱스 책갈피 3탭(로봇 / 장애물 / 작업)
// - 로봇 탭: 실시간 플랜지 좌표(X~Rz) & 관절각(J1~J6), 조그(−/+) & 직접 수치 이동(/api/twin/jog), 그리퍼·홈 제어
// - 장애물 탭: 선택 장애물 수치 편집·즉시 삭제(Del/Backspace), 본체 드래그 동기화, 스크롤 목록
// - 작업 탭: 순서 작업(큐+반복) / 자동 수거, 하단 공통 실행 바 우선순위 및 안전 게이트

import {
  canDeleteSelectedObstacleOnKey,
  canDeleteViaPointOnKey,
  clampObstacleNumericPatch,
  findFreeFloorSpot,
  classifyDraftPlanAlert,
  resolveGoDispatch,
  resolveJogResponseState,
  shouldStopBeforeAutoExecute,
} from "./scene_helpers.js";

const POLL_RUNNING_MS = 60;
const POLL_PAUSED_MS = 250;
const CONTINUOUS_REPEAT_COUNT = 9999;
const MAX_SEEDED_VIA_POINTS = 4;
const SVG_NS = "http://www.w3.org/2000/svg";

const COORD_KIND_LABELS = {
  object: "물체",
  floor: "바닥",
  obstacle_top: "장애물 위",
  obstacle: "장애물",
  via: "경유점",
  direct: "이동 목표",
};

const STEP_MAX_BYTES = 30 * 1024 * 1024;
const VALID_TOOLS = ["pick_place", "direct_move", "via_point", "add_box", "add_cylinder", "edit"];
const VALID_SIDEBAR_TABS = ["robot", "obstacles", "task"];

const CONFIRM_APPROVE_TITLE = "경로 실행 확인";
const CONFIRM_APPROVE_BODY = "이 경로를 확정하고 로봇 이동을 진행하시겠습니까?";
const CONFIRM_CANCEL_TITLE = "작업 취소";
const CONFIRM_CANCEL_BODY = "현재 경로를 취소하고 작업을 정지하시겠습니까?";
const VIA_EDIT_HINT = "경유점의 세로 화살표를 끌면 높이(Z)만 바뀝니다. 위치를 바꾸려면 지우고 다시 찍으세요.";

function $(selector, root = document) {
  return root ? root.querySelector(selector) : null;
}

function el(tag, props = {}, ...children) {
  const node = document.createElement(tag);
  Object.assign(node, props);
  node.append(...children.filter((c) => c !== null && c !== undefined));
  return node;
}

function svgIcon(id) {
  const svg = document.createElementNS(SVG_NS, "svg");
  svg.setAttribute("class", "ic");
  svg.setAttribute("aria-hidden", "true");
  const use = document.createElementNS(SVG_NS, "use");
  use.setAttribute("href", `#${id}`);
  svg.append(use);
  return svg;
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
  if (place.landing_obstacle_id) return `장애물 위 (${place.landing_obstacle_id})`;
  return "작업대 바닥";
}

function stepLabel(step, index) {
  if (!step) return `${index + 1}단계`;
  if (step.action === "pick_place") {
    const cls = step.object?.class || "물체";
    const dest = step.place?.landing_obstacle_id
      ? "장애물 위"
      : `바닥 (${Math.round(step.place?.x_mm ?? 0)}, ${Math.round(step.place?.y_mm ?? 0)})`;
    return `${cls} → ${dest}`;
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
    ikToggleBtn: $("#twin-ik-toggle"),
    rangeToggleBtn: $("#twin-range-toggle"),
    ikLegend: $("#twin-ik-legend"),
    gridToggleBtn: $("#twin-grid-toggle"),
    homeBtn: $("#twin-home-btn"),
    simResetBtn: $("#twin-sim-reset"),
    actApprove: $("#twin-act-approve"),
    actEdit: $("#twin-act-edit"),
    actReject: $("#twin-act-reject"),
    statusPill: $("#twin-status-pill"),
    movingBanner: $("#moving"),

    // 책갈피 탭 & 헤더
    bmTabs: Array.from(document.querySelectorAll("[data-sidebar-tab]")),
    bmPanes: Array.from(document.querySelectorAll("[data-sidebar-pane]")),
    panelTitle: $("#bm-panel-title"),
    panelMeta: $("#bm-panel-meta"),
    syncPoseBtn: $("#op-sync-pose"),
    obstacleCount: $("#op-obstacle-count"),
    taskCount: $("#op-task-count"),

    // 경고 배너
    collisionCard: $("#op-collision-card"),
    collisionTitle: $("#op-collision-title"),
    collisionBody: $("#op-collision-body"),
    detourSummary: $("#op-detour-summary"),

    // 로봇 탭
    jogModeBtns: Array.from(document.querySelectorAll("[data-jog-mode]")),
    jogSecLabel: $("#jog-sec-label"),
    jogStepBtns: Array.from(document.querySelectorAll("[data-jog-step]")),
    jogCartRows: $("#jog-cart-rows"),
    jogJointRows: $("#jog-joint-rows"),
    jogBtns: Array.from(document.querySelectorAll("[data-jog-axis]")),
    flangeInputs: Array.from(document.querySelectorAll("[data-flange-input]")),
    jointInputs: Array.from(document.querySelectorAll("[data-joint-input]")),
    jogApplyBtn: $("#op-jog-apply"),
    jogHomeBtn: $("#op-jog-home"),
    subTeleLabel: $("#sub-tele-label"),
    subTeleGrid: $("#op-sub-telemetry"),
    gripStateBadge: $("#op-gripper-state-badge"),
    gripOpenBtn: $("#op-grip-open"),
    gripCloseBtn: $("#op-grip-close"),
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

    // 장애물 탭
    obsInspector: $("#op-obs-inspector"),
    obsEmptySel: $("#op-obs-empty-sel"),
    obsSelName: $("#op-obs-sel-name"),
    obsDeleteSelBtn: $("#op-obs-delete-sel"),
    obsInX: $("#obs-in-x"),
    obsInY: $("#obs-in-y"),
    obsInH: $("#obs-in-h"),
    obsInWx: $("#obs-in-wx"),
    obsInWy: $("#obs-in-wy"),
    obsInYaw: $("#obs-in-yaw"),
    obsLblWx: $("#obs-lbl-wx"),
    obsFieldWy: $("#obs-field-wy"),
    obsFieldYaw: $("#obs-field-yaw"),
    addMenu: $("#twin-add-menu"),
    addMenuBtns: Array.from(document.querySelectorAll("[data-add-menu]")),
    addObjectBtn: $("#twin-add-object"),
    stepFile: $("#twin-step-file"),
    obsGestureHint: $("#obs-gesture-hint"),
    obstacleList: $("#op-obstacle-list"),
    obstaclesClearBtn: $("#op-obstacles-clear"),

    // 저장한 놓는 위치 (작업 탭)
    placeCurrent: $("#op-place-current"),
    placeForm: $("#op-place-form"),
    placeName: $("#op-place-name"),
    placeSaveBtn: $("#op-place-save"),
    placeList: $("#op-place-list"),

    // 작업 탭
    loopTabs: Array.from(document.querySelectorAll("[data-loop-mode]")),
    fixedPanel: $("#op-fixed-panel"),
    autoPanel: $("#op-auto-panel"),
    guideTitle: $("#op-guide-title"),
    draftBadge: $("#op-draft-badge"),
    guideText: $("#op-guide-text"),
    addMacroBtn: $("#op-add-macro"),
    queueHeading: $("#op-queue-heading"),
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
    autoRemCount: $("#op-auto-rem-count"),
    autoDestLabel: $("#op-auto-dest-label"),
    autoPreviewBtn: $("#op-auto-preview"),
    previewAllBtn: $("#op-preview-all"),
    clearStepsBtn: $("#op-clear-steps"),
    macroSelect: $("#op-macro-select"),
    macroSaveBtn: $("#op-macro-save"),
    macroDeleteBtn: $("#op-macro-delete"),

    // 하단 고정 실행 바
    confirmBox: $("#op-confirm-box"),
    runProgress: $("#op-run-progress"),
    estop: $("#op-estop"),
    goBtn: $("#op-go"),
    stopLoopBtn: $("#op-stop-loop"),
  };

  // ---- 작업자 UI 상태 ----
  const ui = {
    real: document.body.classList.contains("real"),
    activeTab: "robot",
    toolMode: "pick_place",
    jogMode: "flange",
    jogStep: 10,
    robotPose: {
      current_joints: null,
      current_pose: null,
      current_flange_pose: null,
      gripper_open: true,
    },
    editingFromDetour: false,
    editingStepIndex: null,
    detourSeededVia: false,
    autoSelectedForLoop: false,
    gripperAction: "keep",
    selectedObject: null,
    directTarget: null,
    viaPoints: [],
    activeTask: null,
    lastExecutedReq: null,
    draftPlan: null,
    loopMode: "fixed_sequence",
    macroSteps: [],
    repeatCount: 3,
    repeatInfinite: false,
    autoDest: null,
    macros: [],
    savedPlaces: [],
    chosenPlace: null,
    chosenPlaceId: null,
    obstacles: [],
    selectedObstacleId: null,
    pinnedCoord: null,
    estopInitialized: false,

    runState: "idle",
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

  function getSelectedObstacle() {
    if (!ui.selectedObstacleId) return null;
    return (ui.obstacles || []).find((o) => o && o.id === ui.selectedObstacleId) || null;
  }

  function getSimAutoChecked() {
    return ui.loopMode === "auto_remaining"
      ? Boolean(dom.autoSimAuto?.checked)
      : Boolean(dom.simAuto?.checked);
  }

  // ---- 책갈피 탭 전환 ----
  function updatePanelHeader() {
    const manualCount = (ui.obstacles || []).filter((o) => o.source === "manual").length;
    if (dom.obstacleCount) dom.obstacleCount.textContent = String((ui.obstacles || []).length);
    if (dom.taskCount) dom.taskCount.textContent = String(ui.macroSteps.length);

    if (dom.panelTitle) {
      if (ui.activeTab === "robot") dom.panelTitle.textContent = "로봇 상태 · 직접 제어";
      else if (ui.activeTab === "obstacles") dom.panelTitle.textContent = "장애물 편집 · 목록";
      else dom.panelTitle.textContent = "작업 순서 · 반복";
    }
    if (dom.panelMeta) {
      if (ui.activeTab === "robot") {
        const modeTag = isRealMode() ? "실제 HCR-3A" : "가상 HCR-3A";
        const stateTag = ui.runState === "running" ? "이동 중" : ui.runState === "paused_for_confirm" ? "확인 대기" : "대기";
        dom.panelMeta.textContent = `${modeTag} · ${stateTag}`;
      } else if (ui.activeTab === "obstacles") {
        dom.panelMeta.textContent = `총 ${(ui.obstacles || []).length}개 (수동 ${manualCount})`;
      } else if (ui.loopMode === "auto_remaining") {
        const rem = (twinScene.getData()?.objects || []).length;
        dom.panelMeta.textContent = `자동 수거 · 남은 물체 ${rem}개`;
      } else {
        const rep = ui.repeatInfinite ? "무한" : `${ui.repeatCount}회`;
        dom.panelMeta.textContent = ui.macroSteps.length
          ? `${ui.macroSteps.length}단계 · ${rep} 반복`
          : "단일 동작 대기";
      }
    }
    if (dom.syncPoseBtn) {
      dom.syncPoseBtn.hidden = !(isRealMode() && ui.activeTab === "robot");
    }
  }

  function setSidebarTab(tab) {
    const next = VALID_SIDEBAR_TABS.includes(tab) ? tab : "robot";
    ui.activeTab = next;
    dom.bmTabs.forEach((btn) => {
      const active = btn.dataset.sidebarTab === next;
      btn.classList.toggle("active", active);
      btn.setAttribute("aria-selected", active ? "true" : "false");
      btn.tabIndex = active ? 0 : -1;
    });
    dom.bmPanes.forEach((pane) => {
      const active = pane.dataset.sidebarPane === next;
      pane.classList.toggle("active", active);
      pane.hidden = !active;
    });
    updatePanelHeader();
  }

  // ---- 로봇 탭 텔레메트리 & 조그 ----
  function renderRobotTelemetry() {
    const flange = Array.isArray(ui.robotPose.current_flange_pose) && ui.robotPose.current_flange_pose.length >= 6
      ? ui.robotPose.current_flange_pose
      : null;
    const joints = Array.isArray(ui.robotPose.current_joints) && ui.robotPose.current_joints.length >= 6
      ? ui.robotPose.current_joints
      : null;

    dom.flangeInputs.forEach((inp) => {
      const idx = Number(inp.dataset.flangeInput);
      if (document.activeElement === inp) return;
      inp.value = flange ? Number(flange[idx]).toFixed(1) : "";
    });
    dom.jointInputs.forEach((inp) => {
      const idx = Number(inp.dataset.jointInput);
      if (document.activeElement === inp) return;
      inp.value = joints ? Number(joints[idx]).toFixed(1) : "";
    });

    if (dom.subTeleLabel) {
      dom.subTeleLabel.textContent = ui.jogMode === "flange" ? "현재 관절각" : "현재 플랜지 좌표";
    }
    if (dom.subTeleGrid) {
      const entries = ui.jogMode === "flange"
        ? ["J1", "J2", "J3", "J4", "J5", "J6"].map((lbl, i) => [lbl, joints ? `${Number(joints[i]).toFixed(1)}°` : "—"])
        : ["X", "Y", "Z", "Rx", "Ry", "Rz"].map((lbl, i) => [
          lbl,
          flange ? `${Number(flange[i]).toFixed(1)}${i < 3 ? "" : "°"}` : "—",
        ]);
      dom.subTeleGrid.replaceChildren(
        ...entries.map(([k, v]) => el("div", { className: "tele-cell" }, el("span", { textContent: k }), el("strong", { textContent: v }))),
      );
    }

    if (dom.gripStateBadge) {
      dom.gripStateBadge.textContent = ui.robotPose.gripper_open === false ? "그리퍼 닫힘" : "그리퍼 열림";
    }
  }

  function syncRobotPoseFromData(d) {
    if (!d) return;
    if (Array.isArray(d.current_joints)) ui.robotPose.current_joints = d.current_joints.slice(0, 6).map(Number);
    else if (Array.isArray(d.home_joints)) ui.robotPose.current_joints = d.home_joints.slice(0, 6).map(Number);
    if (Array.isArray(d.current_pose)) ui.robotPose.current_pose = d.current_pose.slice(0, 6).map(Number);
    if (Array.isArray(d.current_flange_pose)) ui.robotPose.current_flange_pose = d.current_flange_pose.slice(0, 6).map(Number);
    if (typeof d.gripper_open === "boolean") ui.robotPose.gripper_open = d.gripper_open;
    renderRobotTelemetry();
  }

  function setJogMode(mode) {
    const next = mode === "joint" ? "joint" : "flange";
    ui.jogMode = next;
    dom.jogModeBtns.forEach((btn) => {
      const active = btn.dataset.jogMode === next;
      btn.classList.toggle("active", active);
      btn.setAttribute("aria-pressed", active ? "true" : "false");
    });
    if (dom.jogCartRows) dom.jogCartRows.hidden = next !== "flange";
    if (dom.jogJointRows) dom.jogJointRows.hidden = next !== "joint";
    if (dom.jogSecLabel) {
      dom.jogSecLabel.textContent = next === "flange" ? "직교 조그 · 수치 이동 (mm / °)" : "관절 조그 · 수치 이동 (°)";
    }
    renderRobotTelemetry();
  }

  function setJogStep(step) {
    const val = Number(step);
    if (!Number.isFinite(val) || val <= 0) return;
    ui.jogStep = val;
    dom.jogStepBtns.forEach((btn) => {
      const active = Number(btn.dataset.jogStep) === val;
      btn.classList.toggle("active", active);
      btn.setAttribute("aria-pressed", active ? "true" : "false");
    });
  }

  async function sendJogRequest(payload) {
    if (isActiveRun() || ui.requestBusy) {
      twinScene.showNotice("warn", "로봇이 실행 중입니다. 정지한 뒤 조그 이동하세요.");
      return;
    }
    ui.requestBusy = true;
    refreshControls();
    setStatusPill("", "이동 검사 중…");
    try {
      const res = await apiCall("/api/twin/jog", payload);
      if (res && (Array.isArray(res.current_joints) || Array.isArray(res.current_flange_pose))) {
        syncRobotPoseFromData(res);
      }
      const resolved = resolveJogResponseState(res);
      if (resolved.kind === "error") {
        if (resolved.shouldShowDraft) {
          twinScene.setDraftPlan(resolved.plan, { showFloatingActions: false });
        }
        updateCollisionCard(resolved.plan);
        twinScene.showNotice("fail", resolved.reason);
        setStatusPill("fail", resolved.statusLabel);
        return;
      }

      if (resolved.kind === "preview") {
        // real 모드: 절대 즉시 움직이지 않고 미리보기 + 안전 확인 유도
        ui.activeTask = resolved.activeTask;
        if (resolved.activeTask?.target) {
          ui.directTarget = {
            x_mm: resolved.activeTask.target.x_mm,
            y_mm: resolved.activeTask.target.y_mm,
            z_mm: resolved.activeTask.target.z_mm,
          };
        }
        ui.draftPlan = resolved.plan;
        twinScene.setDraftPlan(resolved.plan, { showFloatingActions: true });
        updateCollisionCard(resolved.plan);
        twinScene.showNotice("info", "실제 장비 안전 미리보기입니다. 경로를 확인한 뒤 아래 실행 버튼을 누르세요.");
        setStatusPill("ok", resolved.statusLabel);
        return;
      }

      // sim 모드 즉시 부드러운 적용
      ui.draftPlan = null;
      ui.activeTask = null;
      twinScene.clearDraftPlan();
      updateCollisionCard(null);
      syncRobotPoseFromData(res);
      if (typeof twinScene.animateJogJoints === "function") {
        twinScene.animateJogJoints(res.path_joints || [], res);
      } else {
        twinScene.applyScenePatch(res);
      }
      setStatusPill("ok", payload.mode === "gripper" ? (res.gripper_open ? "그리퍼 열림" : "그리퍼 닫힘") : "조그 이동 완료");
      twinScene.showNotice("ok", payload.mode === "gripper"
        ? (res.gripper_open ? "그리퍼를 열었습니다." : "그리퍼를 닫았습니다.")
        : "로봇 자세를 이동했습니다.");
    } finally {
      ui.requestBusy = false;
      refreshControls();
    }
  }

  async function handleJogApply() {
    const inputs = ui.jogMode === "flange" ? dom.flangeInputs : dom.jointInputs;
    const vals = inputs.map((inp) => Number(inp.value));
    if (vals.length !== 6 || vals.some((v) => !Number.isFinite(v))) {
      twinScene.showNotice("warn", "6개 축의 숫자를 모두 입력해 주세요.");
      return;
    }
    await sendJogRequest({ mode: ui.jogMode, target: vals });
  }

  async function handleSyncRealPose() {
    if (!isRealMode() || isActiveRun() || ui.requestBusy) return;
    ui.requestBusy = true;
    refreshControls();
    try {
      const res = await apiCall("/api/test/robot", {});
      if (!res?.ok) {
        twinScene.showNotice("fail", res?.reason || "로봇 현재 자세를 읽지 못했습니다.");
        return;
      }
      if (Array.isArray(res.joints_deg)) ui.robotPose.current_joints = res.joints_deg.slice(0, 6).map(Number);
      if (Array.isArray(res.tool_pose)) ui.robotPose.current_flange_pose = res.tool_pose.slice(0, 6).map(Number);
      renderRobotTelemetry();
      twinScene.applyScenePatch({
        current_joints: ui.robotPose.current_joints,
        current_flange_pose: ui.robotPose.current_flange_pose,
      });
      twinScene.showNotice("ok", "실제 로봇의 현재 자세를 동기화했습니다.");
    } finally {
      ui.requestBusy = false;
      refreshControls();
    }
  }

  // ---- 모드·표시 동기화 ----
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

    // 실장비에서는 단독 그리퍼 버튼 비활성화(기존 안전 정책 준수)
    if (dom.gripOpenBtn && dom.gripCloseBtn) {
      const tip = real ? "실제 장비에서는 펜던트 또는 확인된 이동 경로로만 조작합니다." : "";
      dom.gripOpenBtn.title = tip;
      dom.gripCloseBtn.title = tip;
    }

    // sim 모드 최초 1회는 안전 확인란 기본 체크로 테스트 편의 확보; real 모드는 반드시 미체크 강제
    if (dom.estop && !ui.estopInitialized) {
      dom.estop.checked = !real;
      ui.estopInitialized = true;
    } else if (dom.estop && real) {
      dom.estop.checked = false;
    }
    updatePanelHeader();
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
      if (dom.coordKind) dom.coordKind.textContent = "3D 커서 좌표";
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

  function syncIkToggleUI(visible) {
    const on = Boolean(visible);
    if (dom.ikToggleBtn) {
      dom.ikToggleBtn.classList.toggle("active", on);
      dom.ikToggleBtn.setAttribute("aria-pressed", on ? "true" : "false");
    }
    if (dom.ikLegend) dom.ikLegend.hidden = !on;
  }

  function updateDraftSummaryUI() {
    const objects = twinScene.getData()?.objects || [];
    if (dom.autoRemCount) dom.autoRemCount.textContent = `남은 물체 ${objects.length}개`;
    if (dom.queueHeading) {
      dom.queueHeading.textContent = ui.macroSteps.length ? `실행 순서 (${ui.macroSteps.length}단계)` : "실행 순서";
    }
    if (!dom.guideText) return;

    if (ui.activeTask && ui.activeTask.action !== "macro") {
      dom.guideText.textContent = stepLabel(ui.activeTask, 0);
      if (dom.draftBadge) {
        dom.draftBadge.textContent = ui.draftPlan?.ok
          ? (ui.draftPlan.status === "detour_proposed" ? "우회 경로" : "경로 OK")
          : ui.draftPlan ? "경로 불가" : "계산 중";
      }
      return;
    }

    if (dom.draftBadge) dom.draftBadge.textContent = ui.selectedObject ? "2단계 대기" : "대기";
    if (ui.selectedObject) {
      dom.guideText.textContent = `${ui.selectedObject.class || "물체"} 선택됨 → 3D 클릭 또는 저장 위치 선택`;
    } else {
      dom.guideText.textContent = "1. 3D 물체 클릭 → 2. 놓을 위치 클릭";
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
    dom.addObjectBtn?.classList.toggle("active", next === "add_box" || next === "add_cylinder");
    if (dom.directGripperGroup) dom.directGripperGroup.hidden = next !== "direct_move";
    updateViaBar();
    updateDraftSummaryUI();
    twinScene.setToolMode(next);

    if (!opts.preserveSidebarTab) {
      if (next === "add_box" || next === "add_cylinder" || next === "edit") {
        setSidebarTab("obstacles");
      } else if (next === "direct_move") {
        setSidebarTab("robot");
      }
    }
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

  async function deleteSelectedViaPoint() {
    const idx = twinScene.getSelectedViaIndex();
    if (idx < 0 || idx >= ui.viaPoints.length) return;
    const rest = ui.viaPoints.filter((_, i) => i !== idx);
    if (rest.length) {
      ui.viaPoints = rest;
      twinScene.setViaPoints(rest);
      updateViaBar();
    } else {
      clearViaPointsState();
    }
    setPinnedCoord(null);
    await replanActiveTask(true);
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

    if (next === "auto_remaining") {
      if (ui.detourSeededVia) clearViaPointsState();
      ensureAutoSelectedForLoop();
    } else if (next === "fixed_sequence" && ui.autoSelectedForLoop) {
      ui.selectedObject = null;
      ui.autoSelectedForLoop = false;
      twinScene.setSelectedObjectId(null);
    }
    updateDraftSummaryUI();
    updatePanelHeader();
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
      else if (isDetour) dom.collisionTitle.textContent = "충돌 위험 · 우회 경로 제안";
      else dom.collisionTitle.textContent = "경로 확인 필요";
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
        parts.push(`장애물: ${names.join(", ")}`);
      }
      if (plan?.warning) parts.push(plan.warning);
      dom.collisionBody.textContent = parts.join(" · ") || (isReachLimit ? "로봇 이동 범위를 벗어납니다." : "장애물이 경로와 겹칩니다.");
    }
    if (dom.detourSummary) {
      const summaryParts = [];
      if (plan?.detour_summary) summaryParts.push(`우회: ${plan.detour_summary}`);
      if (typeof plan?.estimated_s === "number" && plan.estimated_s > 0) summaryParts.push(`예상 ${fmtSec(plan.estimated_s)}`);
      dom.detourSummary.textContent = summaryParts.join(" · ");
      dom.detourSummary.hidden = summaryParts.length === 0;
    }
  }

  function currentDispatch() {
    return resolveGoDispatch({
      pausedConfirmToken: ui.pausedConfirmToken,
      draftPlan: ui.draftPlan,
      activeTask: ui.activeTask,
      loopMode: ui.loopMode,
      macroSteps: ui.macroSteps,
      repeatCount: ui.repeatCount,
      repeatInfinite: ui.repeatInfinite,
      autoDest: ui.autoDest,
    });
  }

  function refreshControls() {
    const busy = ui.runState === "running" || ui.requestBusy;
    const canAddStep = Boolean(
      ui.activeTask
      && ["pick_place", "direct_move", "home"].includes(ui.activeTask.action)
      && !isActiveRun()
      && ui.draftPlan?.ok,
    );
    if (dom.addMacroBtn) dom.addMacroBtn.disabled = !canAddStep;

    const dispatch = currentDispatch();
    const estopOk = Boolean(dom.estop?.checked);
    const canGo = dispatch.runnable && estopOk && !busy;
    if (dom.goBtn) {
      dom.goBtn.disabled = !canGo;
      dom.goBtn.textContent = dispatch.label;
    }
    if (dom.confirmBox) dom.confirmBox.classList.toggle("ready", canGo);
    if (dom.stopLoopBtn) dom.stopLoopBtn.hidden = !isActiveRun();

    if (dom.previewAllBtn) dom.previewAllBtn.disabled = ui.macroSteps.length === 0 || busy;
    if (dom.autoPreviewBtn) dom.autoPreviewBtn.disabled = !ui.autoDest || busy;
    if (dom.clearStepsBtn) dom.clearStepsBtn.disabled = ui.macroSteps.length === 0 || busy;
    if (dom.macroDeleteBtn) dom.macroDeleteBtn.disabled = !dom.macroSelect?.value;
    if (dom.placeSaveBtn) dom.placeSaveBtn.disabled = !ui.chosenPlace || busy;
    if (dom.scanBtn) dom.scanBtn.disabled = busy;
    if (dom.homeBtn) dom.homeBtn.disabled = busy;
    if (dom.simResetBtn) dom.simResetBtn.disabled = isActiveRun() || ui.requestBusy;

    // 로봇 탭 제어 활성 상태
    const jogDisabled = isActiveRun() || ui.requestBusy;
    dom.jogBtns.forEach((b) => { b.disabled = jogDisabled; });
    if (dom.jogApplyBtn) dom.jogApplyBtn.disabled = jogDisabled;
    if (dom.jogHomeBtn) dom.jogHomeBtn.disabled = jogDisabled;
    if (dom.syncPoseBtn) dom.syncPoseBtn.disabled = jogDisabled;
    const gripDisabled = jogDisabled || isRealMode();
    if (dom.gripOpenBtn) dom.gripOpenBtn.disabled = gripDisabled;
    if (dom.gripCloseBtn) dom.gripCloseBtn.disabled = gripDisabled;

    updateDraftSummaryUI();
    updatePanelHeader();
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
    if (typeof plan?.estimated_s === "number" && plan.estimated_s > 0) {
      items.push(`예상 소요 시간: ${fmtSec(plan.estimated_s)}`);
    }
    if (ui.overridePlanToken) items.push("수정됨: 경유점을 조정한 새 경로를 사용합니다.");
    items.push(isRealMode() ? "멈추려면 펜던트 비상정지 버튼을 누르세요." : "시뮬레이션 모드: 실제 로봇은 움직이지 않습니다.");
    return items;
  }

  function buildCancelItems() {
    if (isActiveRun()) {
      return ["진행 중이거나 확인 대기 중인 작업을 정지합니다."];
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
    ui.overridePlanToken = ui.pausedConfirmToken && res.ok && res.token ? res.token : null;

    const showActions = Boolean(
      ui.pausedConfirmToken
      || res.status === "detour_proposed"
      || res.status === "clear",
    );

    if (res.ok) {
      twinScene.setDraftPlan(res, { showFloatingActions: showActions });
      updateCollisionCard(res, ui.pausedReason);
      if (res.status === "detour_proposed") {
        twinScene.showNotice("warn", `우회 경로를 제안했습니다. ${res.detour_summary || ""}`);
      } else if (ui.editingFromDetour) {
        twinScene.showNotice("info", VIA_EDIT_HINT);
      } else if (!opts.silentNotice) {
        const est = typeof res.estimated_s === "number" ? ` · 예상 ${fmtSec(res.estimated_s)}` : "";
        twinScene.showNotice("ok", `안전 경로 확인 완료${est}.`);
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

  function buildMacroRequestFromState() {
    if (ui.loopMode === "auto_remaining") {
      if (!ui.autoDest) return null;
      return {
        action: "macro",
        loop_mode: "auto_remaining",
        place: deepClone(ui.autoDest),
        via_points: ui.viaPoints.map(normalizeViaPoint),
      };
    }
    if (!ui.macroSteps.length) return null;
    return {
      action: "macro",
      loop_mode: "fixed_sequence",
      steps: deepClone(ui.macroSteps),
      repeat_count: ui.repeatInfinite ? CONTINUOUS_REPEAT_COUNT : Math.max(1, ui.repeatCount),
    };
  }

  // ---- 승인 / 경유점 수정 / 취소 ----
  async function handleApprove() {
    if (ui.runState === "running" || ui.requestBusy) return;
    const dispatch = currentDispatch();
    const isResume = dispatch.kind === "resume";

    if (isRealMode() && !dom.estop?.checked) {
      twinScene.showNotice("warn", "비상정지 준비 및 안전 경로 확인란을 먼저 체크하세요.");
      dom.estop?.focus();
      return;
    }

    // 순서 작업 / 자동 수거 실행 시 최신 전체 계획이 없으면 자동 계획 + 안전 게이트 적용
    if (!isResume && (dispatch.kind === "fixed_sequence" || dispatch.kind === "auto_remaining")) {
      const alreadyPlannedMacro = Boolean(
        ui.draftPlan?.ok
        && ui.draftPlan?.token
        && ui.activeTask?.action === "macro"
        && ui.activeTask?.loop_mode === dispatch.kind,
      );
      if (!alreadyPlannedMacro) {
        const macroReq = buildMacroRequestFromState();
        if (!macroReq) return;
        const planned = await planTask(macroReq, { preserveVia: true, silentNotice: true });
        if (!planned?.ok) return;
        if (shouldStopBeforeAutoExecute({ real: isRealMode(), plan: planned })) {
          twinScene.showNotice(
            "warn",
            isRealMode()
              ? "실제 장비 실행 전 전체 3D 경로를 먼저 확인한 뒤 실행 버튼을 한 번 더 누르세요."
              : "예상치 못한 우회 경로가 감지되었습니다. 3D 경로를 확인한 뒤 실행 버튼을 한 번 더 누르세요.",
          );
          return;
        }
      }
    }

    if (!isResume && (!ui.draftPlan?.ok || !ui.draftPlan?.token)) {
      twinScene.showNotice("warn", "먼저 실행할 안전 경로를 계획하세요.");
      return;
    }
    if (isResume && ui.overridePlanToken === null && ui.draftPlan && ui.draftPlan.ok === false) {
      twinScene.showNotice("fail", "수정 중인 경로가 안전하지 않습니다. 경유점을 다시 조절하세요.");
      return;
    }

    const summary = buildSummaryItems(ui.draftPlan, isResume);
    const yes = await askConfirm(CONFIRM_APPROVE_TITLE, CONFIRM_APPROVE_BODY, summary, "실행", "취소");
    if (!yes) return;

    if (dom.estop && !dom.estop.checked && !isRealMode()) dom.estop.checked = true;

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
    setToolMode("via_point", { keepDetourHint: true, preserveSidebarTab: true });
    twinScene.showNotice("info", VIA_EDIT_HINT);
    updateViaBar();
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
      setToolMode("pick_place", { preserveSidebarTab: true });
      twinScene.showNotice("info", "현재 경로를 취소했습니다.");
    }
    refreshControls();
  }

  // ---- 장애물 CRUD & 인스펙터 ----
  function revertObstacleScene() {
    twinScene.applyScenePatch({ obstacles: ui.obstacles });
    renderObstacleList();
    renderSelectedObstacleInspector();
  }

  function renderSelectedObstacleInspector() {
    const sel = getSelectedObstacle();
    const isManual = Boolean(sel && sel.source === "manual");
    if (dom.obsInspector) dom.obsInspector.hidden = !isManual;
    if (dom.obsEmptySel) dom.obsEmptySel.hidden = isManual;
    if (!isManual) return;

    const isCyl = sel.kind === "cylinder";
    if (dom.obsSelName) dom.obsSelName.textContent = sel.label || sel.id;
    if (dom.obsLblWx) dom.obsLblWx.textContent = isCyl ? "지름 Ø" : "가로 W";
    if (dom.obsFieldWy) dom.obsFieldWy.hidden = isCyl;
    if (dom.obsFieldYaw) dom.obsFieldYaw.hidden = isCyl;

    [dom.obsInH, dom.obsInWx, dom.obsInWy].forEach((inp) => {
      if (inp) inp.disabled = Boolean(sel.model);
    });
    if (dom.obsGestureHint) {
      dom.obsGestureHint.textContent = sel.model
        ? "3D 본체 드래그 이동 · 크기는 STEP 파일 그대로 · 충돌은 감싸는 상자로 검사"
        : "3D 본체 드래그 이동 · 윗 화살표 높이 · 모서리 크기 조절";
    }

    const setVal = (inp, val) => {
      if (!inp || document.activeElement === inp) return;
      inp.value = String(Math.round(Number(val) * 10) / 10);
    };
    setVal(dom.obsInX, sel.x_mm);
    setVal(dom.obsInY, sel.y_mm);
    setVal(dom.obsInH, sel.height_mm);
    setVal(dom.obsInWx, sel.width_x_mm);
    setVal(dom.obsInWy, sel.width_y_mm);
    setVal(dom.obsInYaw, sel.yaw_deg ?? 0);
  }

  async function applyObstacleInspectorEdit() {
    const sel = getSelectedObstacle();
    if (!sel || sel.source !== "manual") return;
    const ws = twinScene.getData()?.box || null;
    const patch = {
      x_mm: dom.obsInX?.value,
      y_mm: dom.obsInY?.value,
      height_mm: dom.obsInH?.value,
      width_x_mm: dom.obsInWx?.value,
      width_y_mm: sel.kind === "cylinder" ? dom.obsInWx?.value : dom.obsInWy?.value,
      yaw_deg: sel.kind === "cylinder" ? 0 : dom.obsInYaw?.value,
    };
    const nextObs = clampObstacleNumericPatch(sel, patch, ws);
    await commitObstacle(nextObs);
  }

  async function commitObstacle(obs) {
    if (ui.runState === "running") {
      revertObstacleScene();
      twinScene.showNotice("warn", "로봇이 이동 중에는 장애물을 변경할 수 없습니다.");
      return;
    }
    const wasNew = !ui.obstacles.some((o) => o.id === obs.id);
    const res = await apiCall("/api/twin/obstacles", { action: "upsert", obstacle: obs });
    if (!res?.ok) {
      revertObstacleScene();
      twinScene.showNotice("fail", res?.reason || "장애물을 저장하지 못했습니다.");
      return;
    }
    ui.obstacles = Array.isArray(res.obstacles) ? res.obstacles : [];
    ui.selectedObstacleId = obs.id;
    twinScene.setSelectedObstacleId(obs.id);
    twinScene.applyScenePatch({ obstacles: ui.obstacles });
    renderObstacleList();
    renderSelectedObstacleInspector();
    updatePanelHeader();

    // 새 장애물 배치 직후 자동으로 선택·편집 모드로 전환해 즉시 이동·크기 조절·삭제 가능
    if (wasNew && (ui.toolMode === "add_box" || ui.toolMode === "add_cylinder")) {
      setToolMode("edit");
    }

    if (ui.activeTask || ui.pausedConfirmToken) {
      await replanActiveTask();
    } else {
      twinScene.showNotice("ok", `장애물 "${obs.label || obs.id}" 저장됨 · 본체 드래그로 이동하거나 Del로 삭제할 수 있습니다.`);
    }
  }

  function openAddMenu(btn) {
    const box = btn.getBoundingClientRect();
    dom.addMenu.hidden = false;
    dom.addMenu.style.left = `${Math.max(8, Math.min(box.left, window.innerWidth - dom.addMenu.offsetWidth - 8))}px`;
    dom.addMenu.style.top = `${box.bottom + 6}px`;
    btn.setAttribute("aria-expanded", "true");
    dom.addMenu.querySelector("[data-add-kind]").focus();
  }

  function closeAddMenu() {
    if (!dom.addMenu || dom.addMenu.hidden) return null;
    dom.addMenu.hidden = true;
    const opener = dom.addMenuBtns.find((btn) => btn.getAttribute("aria-expanded") === "true") || null;
    opener?.setAttribute("aria-expanded", "false");
    return opener;
  }

  async function addStepFile(file) {
    if (ui.runState === "running") {
      twinScene.showNotice("warn", "로봇이 이동 중에는 장애물을 변경할 수 없습니다.");
      return;
    }
    if (file.size > STEP_MAX_BYTES) {
      twinScene.showNotice("fail", "STEP 파일은 30 MB까지 넣을 수 있습니다.");
      return;
    }
    twinScene.showNotice("info", `"${file.name}" 파일을 읽는 중입니다.`);
    const data = await new Promise((resolve) => {
      const reader = new FileReader();
      reader.onload = () => resolve(String(reader.result).split(",")[1] || "");
      reader.onerror = () => resolve("");
      reader.readAsDataURL(file);
    });
    const res = await apiCall("/api/twin/step", { data });
    if (!res?.ok) {
      twinScene.showNotice("fail", res?.reason || "STEP 파일을 읽지 못했습니다.");
      return;
    }
    const scene = twinScene.getData() || {};
    const obs = findFreeFloorSpot({
      id: `obs_manual_${Date.now().toString(36)}_step`,
      source: "manual",
      kind: "box",
      model: res.model,
      label: file.name.replace(/\.(step|stp)$/i, ""),
      z_base_mm: Number(twinScene.getData()?.table_z_mm ?? 0),
      width_x_mm: res.width_x_mm,
      width_y_mm: res.width_y_mm,
      height_mm: res.height_mm,
      yaw_deg: 0,
      enabled: true,
    }, [...(scene.obstacles || []), ...(scene.objects || [])], scene.box);
    await commitObstacle(obs);
    setToolMode("edit");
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
    renderSelectedObstacleInspector();
    updatePanelHeader();
    if (ui.activeTask || ui.pausedConfirmToken) await replanActiveTask();
  }

  async function deleteObstacle(obsId) {
    if (!obsId || ui.runState === "running") {
      revertObstacleScene();
      return;
    }
    const target = ui.obstacles.find((o) => o.id === obsId);
    if (!target || target.source !== "manual") return;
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
    renderSelectedObstacleInspector();
    updatePanelHeader();
    twinScene.showNotice("info", `장애물 "${target.label || obsId}"을(를) 삭제했습니다.`);
    if (ui.activeTask || ui.pausedConfirmToken) await replanActiveTask();
  }

  async function clearManualObstacles() {
    if (ui.runState === "running") {
      revertObstacleScene();
      return;
    }
    const yes = await askConfirm("수동 장애물 삭제", "직접 추가한 수동 장애물을 모두 삭제하시겠습니까?", [], "삭제", "취소");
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
    renderSelectedObstacleInspector();
    updatePanelHeader();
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
        el("li", { className: "op-step-empty", textContent: "배치된 장애물이 없습니다." }),
      );
      return;
    }

    dom.obstacleList.replaceChildren(...list.map((obs) => {
      const isManual = obs.source === "manual";
      const enabled = obs.enabled !== false;
      const isSel = ui.selectedObstacleId === obs.id;

      const chk = el("input", {
        type: "checkbox",
        className: "obs-row-chk",
        checked: enabled,
        ariaLabel: `${obs.label || obs.id} 사용 여부`,
      });
      chk.addEventListener("change", () => toggleObstacle(obs.id, chk.checked));

      const dimText = obs.kind === "cylinder"
        ? `Ø${Math.round(obs.width_x_mm || 0)}×H${Math.round(obs.height_mm || 0)}`
        : `${Math.round(obs.width_x_mm || 0)}×${Math.round(obs.width_y_mm || 0)}×H${Math.round(obs.height_mm || 0)}`;
      const mainBtn = el(
        "button",
        { type: "button", className: "obs-row-main" },
        el("span", { className: "obs-row-title", textContent: obs.label || obs.id }),
        el("span", { className: "obs-row-meta", textContent: `${isManual ? "수동" : "자동"} · ${dimText}` }),
      );
      mainBtn.addEventListener("click", () => {
        ui.selectedObstacleId = obs.id;
        twinScene.setSelectedObstacleId(obs.id);
        setToolMode("edit");
        renderObstacleList();
        renderSelectedObstacleInspector();
      });

      const children = [chk, mainBtn];
      if (isManual) {
        const delBtn = el(
          "button",
          { type: "button", className: "icon-action-btn del", title: "삭제", ariaLabel: `${obs.label || obs.id} 삭제` },
          svgIcon("i-close"),
        );
        delBtn.addEventListener("click", () => deleteObstacle(obs.id));
        children.push(delBtn);
      }
      return el("li", { className: isSel ? "selected" : "" }, ...children);
    }));
  }

  // ---- 작업 탭: 단계 목록, 반복, 프리셋 ----
  function renderRepeatControls() {
    if (dom.repeatVal) dom.repeatVal.textContent = ui.repeatInfinite ? "무한" : `${ui.repeatCount}회`;
    if (dom.repeatOneBtn) dom.repeatOneBtn.classList.toggle("active", !ui.repeatInfinite && ui.repeatCount === 1);
    if (dom.repeatInfBtn) dom.repeatInfBtn.classList.toggle("active", ui.repeatInfinite);
    if (dom.repeatMinusBtn) dom.repeatMinusBtn.disabled = ui.repeatInfinite || ui.repeatCount <= 1;
    if (dom.repeatPlusBtn) dom.repeatPlusBtn.disabled = ui.repeatInfinite || ui.repeatCount >= 99;
    refreshControls();
  }

  function renderStepList() {
    if (!dom.stepList) return;
    if (dom.taskCount) dom.taskCount.textContent = String(ui.macroSteps.length);
    if (!ui.macroSteps.length) {
      dom.stepList.replaceChildren(
        el("li", { className: "op-step-empty", textContent: "단계가 비어 있으면 위 동작을 1회만 실행합니다." }),
      );
      syncQueuedObjectBadges();
      refreshControls();
      return;
    }

    dom.stepList.replaceChildren(...ui.macroSteps.map((step, idx) => {
      const numChip = el("span", { className: "step-num-chip", textContent: String(idx + 1) });
      const labelSpan = el("span", { className: "step-label-text", textContent: stepLabel(step, idx) });

      const upBtn = el(
        "button",
        { type: "button", className: "icon-action-btn", disabled: idx === 0, ariaLabel: `${idx + 1}단계 위로` },
        svgIcon("i-chev-up"),
      );
      upBtn.addEventListener("click", () => {
        const next = [...ui.macroSteps];
        [next[idx - 1], next[idx]] = [next[idx], next[idx - 1]];
        ui.macroSteps = next;
        if (ui.activeTask?.action === "macro") clearDraftState();
        renderStepList();
      });

      const downBtn = el(
        "button",
        { type: "button", className: "icon-action-btn", disabled: idx === ui.macroSteps.length - 1, ariaLabel: `${idx + 1}단계 아래로` },
        svgIcon("i-chev-down"),
      );
      downBtn.addEventListener("click", () => {
        const next = [...ui.macroSteps];
        [next[idx], next[idx + 1]] = [next[idx + 1], next[idx]];
        ui.macroSteps = next;
        if (ui.activeTask?.action === "macro") clearDraftState();
        renderStepList();
      });

      const delBtn = el(
        "button",
        { type: "button", className: "icon-action-btn del", ariaLabel: `${idx + 1}단계 삭제` },
        svgIcon("i-close"),
      );
      delBtn.addEventListener("click", () => {
        ui.macroSteps = ui.macroSteps.filter((_, i) => i !== idx);
        if (ui.activeTask?.action === "macro") clearDraftState();
        renderStepList();
      });

      const controls = el("span", { className: "step-row-actions" }, upBtn, downBtn, delBtn);
      return el("li", {}, numChip, labelSpan, controls);
    }));

    syncQueuedObjectBadges();
    refreshControls();
  }

  function renderMacroSelect() {
    if (!dom.macroSelect) return;
    const prev = dom.macroSelect.value;
    dom.macroSelect.replaceChildren(
      el("option", { value: "", textContent: "프리셋 불러오기…" }),
      ...ui.macros.map((m) => el("option", { value: String(m.id || ""), textContent: m.name || m.id || "이름 없음" })),
    );
    if (prev && ui.macros.some((m) => String(m.id) === prev)) dom.macroSelect.value = prev;
    refreshControls();
  }

  function addCurrentTaskToMacro() {
    if (!ui.activeTask || !["pick_place", "direct_move", "home"].includes(ui.activeTask.action)) return;
    const step = deepClone(ui.activeTask);
    if (!Array.isArray(step.via_points)) step.via_points = [];
    ui.macroSteps = [...ui.macroSteps, step];
    // 단일 드래프트를 비워 하단 버튼이 '작업 순서 실행 (K단계 × N회)'로 자연 전환되게 한다.
    ui.activeTask = null;
    ui.draftPlan = null;
    ui.selectedObject = null;
    twinScene.setSelectedObjectId(null);
    clearViaPointsState();
    twinScene.clearDraftPlan();
    updateCollisionCard(null);
    setLoopMode("fixed_sequence");
    setSidebarTab("task");
    renderStepList();
    twinScene.showNotice("ok", `실행 순서 ${ui.macroSteps.length}단계에 담았습니다. 다음 동작을 추가하거나 바로 실행하세요.`);
  }

  async function previewWholeMacro() {
    const req = buildMacroRequestFromState();
    if (!req) {
      twinScene.showNotice("warn", ui.loopMode === "auto_remaining" ? "3D에서 적재 위치를 먼저 클릭하세요." : "실행 순서에 단계를 1개 이상 담으세요.");
      return;
    }
    const res = await planTask(req, { preserveVia: true });
    if (res?.ok) twinScene.playPlan();
  }

  async function saveMacroPreset() {
    if (ui.macroActionBusy) return;
    if (ui.loopMode === "fixed_sequence" && !ui.macroSteps.length) {
      twinScene.showNotice("warn", "저장할 실행 순서가 비어 있습니다.");
      return;
    }
    if (ui.loopMode === "auto_remaining" && !ui.autoDest) {
      twinScene.showNotice("warn", "저장할 적재 위치를 먼저 지정하세요.");
      return;
    }
    const defaultName = ui.loopMode === "auto_remaining"
      ? `자동 수거 ${ui.macros.length + 1}`
      : `순서 작업 ${ui.macros.length + 1}`;
    const name = window.prompt("저장할 작업 프리셋 이름을 입력하세요.", defaultName);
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
        twinScene.showNotice("fail", res?.reason || "프리셋을 저장하지 못했습니다.");
        return;
      }
      ui.macros = Array.isArray(res.macros) ? res.macros : [];
      renderMacroSelect();
      const saved = ui.macros.find((m) => m.name === trimmed);
      if (saved && dom.macroSelect) dom.macroSelect.value = String(saved.id);
      twinScene.showNotice("ok", `프리셋 "${trimmed}"을(를) 저장했습니다.`);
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
    clearDraftState();
    ui.repeatInfinite = Boolean(preset.repeat_infinite);
    ui.repeatCount = Math.max(1, Number(preset.repeat_count) || 1);
    renderRepeatControls();
    if (preset.loop_mode === "auto_remaining") {
      ui.autoDest = preset.place ? deepClone(preset.place) : null;
      if (dom.autoDestLabel) {
        dom.autoDestLabel.textContent = ui.autoDest
          ? `${describePlaceSurface(ui.autoDest)} (${fmt1(ui.autoDest.x_mm)}, ${fmt1(ui.autoDest.y_mm)})`
          : "미지정 (3D 클릭)";
      }
      setLoopMode("auto_remaining");
    } else {
      ui.macroSteps = Array.isArray(preset.steps) ? deepClone(preset.steps) : [];
      setLoopMode("fixed_sequence");
      renderStepList();
    }
    twinScene.showNotice("info", `프리셋 "${preset.name || id}"을(를) 불러왔습니다.`);
    refreshControls();
  }

  async function deleteMacroPreset() {
    const id = dom.macroSelect?.value;
    if (!id) return;
    const preset = ui.macros.find((m) => String(m.id) === id);
    const yes = await askConfirm("프리셋 삭제", `"${preset?.name || id}" 프리셋을 삭제하시겠습니까?`, [], "삭제", "취소");
    if (!yes) return;
    const res = await apiCall("/api/twin/macros", { action: "delete", id });
    if (!res?.ok) {
      twinScene.showNotice("fail", res?.reason || "프리셋을 삭제하지 못했습니다.");
      return;
    }
    ui.macros = Array.isArray(res.macros) ? res.macros : [];
    renderMacroSelect();
    twinScene.showNotice("info", "프리셋을 삭제했습니다.");
  }

  // ---- run_status 폴링 ----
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
      return `확인 대기 · ${st.pending_confirm?.reason || st.message || "새 경로 확인이 필요합니다."}`;
    }
    if (st.state === "done") return st.message || "작업을 완료했습니다.";
    if (st.state === "stopped") return st.message || "작업을 중단했습니다.";
    if (st.state === "error") return `오류: ${st.error || st.message || "실행 실패"}`;
    if (st.loop_mode === "auto_remaining") {
      return `자동 수거 ${st.loop_current || 1}번째 물체 이동 중`;
    }
    const loopTotalLabel = (ui.runContinuous || st.loop_total >= CONTINUOUS_REPEAT_COUNT)
      ? "무한"
      : `${st.loop_total || 1}회`;
    const stepNo = (st.step_index || 0) + 1;
    if ((st.loop_total || 1) > 1 || (st.step_total || 1) > 1) {
      return `반복 ${st.loop_current || 1} / ${loopTotalLabel} · ${stepNo}단계`;
    }
    return st.message || "로봇 이동 중…";
  }

  async function applyRunStatus(st) {
    if (!st || !st.ok) return;
    const prevState = ui.runState;
    ui.runState = st.state || "idle";
    twinScene.setRunningState(ui.runState === "running");

    if (st.current_joints || st.current_flange_pose) {
      syncRobotPoseFromData({
        current_joints: st.current_joints,
        current_flange_pose: st.current_flange_pose,
      });
    }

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
        twinScene.setLiveRobotState(st.current_joints, st.held_object_id, "확인 대기", st.held_carry_dz_mm);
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
        if (pending.plan) twinScene.setDraftPlan(pending.plan, { showFloatingActions: true });
        updateCollisionCard(pending.plan, ui.pausedReason);
        twinScene.showNotice("warn", `${ui.pausedReason} 초록 ✓, 노란 ▲, 빨간 ✕ 버튼으로 결정하세요.`);
      }
      setStatusPill("warn", "확인 대기");
      refreshControls();
      scheduleNextPoll();
      return;
    }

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

  // ---- 상단 빠른 버튼 ----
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
        updateDraftSummaryUI();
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
      renderSelectedObstacleInspector();
      if (res.arm_in_view_warning) {
        twinScene.showNotice("warn", "장면을 다시 인식했습니다. 로봇 팔이 작업대 안에 있어 가림이 생길 수 있습니다.");
      } else {
        twinScene.showNotice("ok", `장면 인식 완료 · 물체 ${(res.objects || []).length}개, 장애물 ${(res.obstacles || []).length}개. 옮길 물체를 클릭하세요.`);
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
      twinScene.showNotice("info", "홈 자세 이동 경로입니다. 초록 ✓ 또는 아래 버튼으로 실행하세요.");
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
      if (dom.autoDestLabel) dom.autoDestLabel.textContent = "미지정 (3D 클릭)";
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
    setSidebarTab("task");
    if (ui.loopMode === "auto_remaining") {
      ui.autoDest = place;
      if (dom.autoDestLabel) {
        dom.autoDestLabel.textContent = `${describePlaceSurface(place)} (${fmt1(place.x_mm)}, ${fmt1(place.y_mm)} mm)`;
      }
      updateDraftSummaryUI();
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
      syncRobotPoseFromData(d);
      ensureAutoSelectedForLoop();
      renderObstacleList();
      renderSelectedObstacleInspector();
      renderMacroSelect();
      renderRepeatControls();
      renderStepList();
      syncIkToggleUI(typeof twinScene.isIkReachVisible === "function" ? twinScene.isIkReachVisible() : true);
      if (d.run_status && ["running", "paused_for_confirm"].includes(d.run_status.state)) {
        applyRunStatus(d.run_status);
      } else {
        refreshControls();
      }
    },

    onRobotPoseUpdated: (snap) => {
      if (snap) syncRobotPoseFromData(snap);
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
      if (Number.isFinite(Number(obj.x_mm)) && Number.isFinite(Number(obj.y_mm))) {
        const zVal = Number.isFinite(Number(obj.z_top_mm))
          ? Number(obj.z_top_mm)
          : Number(twinScene.getData()?.table_z_mm ?? 0) + Number(obj.height_mm || 0);
        setPinnedCoord({ kind: "object", x_mm: obj.x_mm, y_mm: obj.y_mm, z_mm: zVal });
      }
      updateDraftSummaryUI();
      twinScene.showNotice("info", `${obj.class || "물체"} 선택됨 — 놓을 위치(바닥 또는 장애물 위)를 클릭하세요.`);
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
      if (obsId) setSidebarTab("obstacles");
      renderObstacleList();
      renderSelectedObstacleInspector();
    },

    onObstacleDraft: (obs) => {
      if (!obs || obs.id !== ui.selectedObstacleId) return;
      ui.obstacles = ui.obstacles.map((o) => (o.id === obs.id ? { ...obs } : o));
      renderSelectedObstacleInspector();
    },

    onObstacleCommit: (obs) => {
      if (obs) commitObstacle(obs);
    },

    onPlaybackState: ({ playing, fraction }) => {
      if (isActiveRun()) return;
      if (playing) setStatusPill("ok", "미리보기 재생");
      else if (fraction >= 0.999) setStatusPill("ok", "미리보기 완료");
    },
  });

  // ---- DOM 이벤트 바인딩 ----
  dom.bmTabs.forEach((btn, idx) => {
    btn.addEventListener("click", () => setSidebarTab(btn.dataset.sidebarTab));
    btn.addEventListener("keydown", (event) => {
      let nextIdx = -1;
      if (event.key === "ArrowDown" || event.key === "ArrowRight") nextIdx = (idx + 1) % dom.bmTabs.length;
      else if (event.key === "ArrowUp" || event.key === "ArrowLeft") nextIdx = (idx - 1 + dom.bmTabs.length) % dom.bmTabs.length;
      else if (event.key === "Home") nextIdx = 0;
      else if (event.key === "End") nextIdx = dom.bmTabs.length - 1;
      if (nextIdx >= 0) {
        event.preventDefault();
        dom.bmTabs[nextIdx].focus();
        setSidebarTab(dom.bmTabs[nextIdx].dataset.sidebarTab);
      }
    });
  });

  dom.toolBtns.forEach((btn) => {
    btn.addEventListener("click", () => setToolMode(btn.dataset.twinTool));
  });

  // 로봇 탭 컨트롤
  dom.jogModeBtns.forEach((btn) => {
    btn.addEventListener("click", () => setJogMode(btn.dataset.jogMode));
  });
  dom.jogStepBtns.forEach((btn) => {
    btn.addEventListener("click", () => setJogStep(Number(btn.dataset.jogStep)));
  });
  dom.jogBtns.forEach((btn) => {
    btn.addEventListener("click", () => {
      const axis = btn.dataset.jogAxis;
      const dir = Number(btn.dataset.jogDir) || 1;
      const mode = axis && axis.startsWith("j") ? "joint" : "flange";
      sendJogRequest({ mode, delta: { axis, step: dir * ui.jogStep } });
    });
  });
  [...dom.flangeInputs, ...dom.jointInputs].forEach((inp) => {
    inp.addEventListener("keydown", (ev) => {
      if (ev.key === "Enter") {
        ev.preventDefault();
        inp.blur();
        handleJogApply();
      }
    });
  });
  dom.jogApplyBtn?.addEventListener("click", handleJogApply);
  dom.jogHomeBtn?.addEventListener("click", handlePlanHome);
  dom.syncPoseBtn?.addEventListener("click", handleSyncRealPose);
  dom.gripOpenBtn?.addEventListener("click", () => sendJogRequest({ mode: "gripper", action: "open" }));
  dom.gripCloseBtn?.addEventListener("click", () => sendJogRequest({ mode: "gripper", action: "close" }));

  // 장애물 탭 인스펙터
  [dom.obsInX, dom.obsInY, dom.obsInH, dom.obsInWx, dom.obsInWy, dom.obsInYaw].forEach((inp) => {
    if (!inp) return;
    inp.addEventListener("change", () => applyObstacleInspectorEdit());
    inp.addEventListener("keydown", (ev) => {
      if (ev.key === "Enter") {
        ev.preventDefault();
        inp.blur();
      }
    });
  });
  dom.obsDeleteSelBtn?.addEventListener("click", () => {
    if (ui.selectedObstacleId) deleteObstacle(ui.selectedObstacleId);
  });
  dom.addMenuBtns.forEach((btn) => {
    btn.addEventListener("click", () => (dom.addMenu.hidden ? openAddMenu(btn) : closeAddMenu()));
  });
  dom.addMenu?.addEventListener("click", (event) => {
    const kind = event.target.closest("[data-add-kind]")?.dataset.addKind;
    if (!kind) return;
    closeAddMenu();
    if (kind === "step") dom.stepFile.click();
    else setToolMode(kind);
  });
  dom.addMenu?.addEventListener("keydown", (event) => {
    const items = Array.from(dom.addMenu.querySelectorAll("[data-add-kind]"));
    const step = { ArrowDown: 1, ArrowUp: -1 }[event.key];
    if (step) {
      event.preventDefault();
      items[(items.indexOf(document.activeElement) + step + items.length) % items.length].focus();
    } else if (event.key === "Escape") {
      event.stopPropagation();
      closeAddMenu()?.focus();
    }
  });
  document.addEventListener("pointerdown", (event) => {
    if (dom.addMenu && !dom.addMenu.hidden && !event.target.closest("#twin-add-menu, [data-add-menu]")) closeAddMenu();
  }, true);
  window.addEventListener("resize", () => closeAddMenu());
  dom.stepFile?.addEventListener("change", () => {
    const file = dom.stepFile.files[0];
    dom.stepFile.value = "";
    if (file) addStepFile(file);
  });
  dom.obstaclesClearBtn?.addEventListener("click", clearManualObstacles);

  dom.gripperBtns.forEach((btn) => {
    btn.addEventListener("click", () => setGripperAction(btn.dataset.gripperAction));
  });
  dom.viaClearBtn?.addEventListener("click", async () => {
    const wasEditing = ui.editingFromDetour || ui.viaPoints.length > 0;
    clearViaPointsState();
    await replanActiveTask(wasEditing);
  });

  dom.placeForm?.addEventListener("submit", (event) => {
    event.preventDefault();
    saveChosenPlace();
  });
  dom.addMacroBtn?.addEventListener("click", addCurrentTaskToMacro);
  dom.scanBtn?.addEventListener("click", handleScan);
  dom.ikToggleBtn?.addEventListener("click", () => {
    const current = typeof twinScene.isIkReachVisible === "function" ? Boolean(twinScene.isIkReachVisible()) : true;
    const next = !current;
    if (typeof twinScene.setIkReachVisible === "function") twinScene.setIkReachVisible(next);
    syncIkToggleUI(next);
  });
  dom.rangeToggleBtn?.addEventListener("click", () => {
    const next = !twinScene.isCameraRangeVisible();
    twinScene.setCameraRangeVisible(next);
    dom.rangeToggleBtn.classList.toggle("active", next);
    dom.rangeToggleBtn.setAttribute("aria-pressed", next ? "true" : "false");
  });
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
    if (res?.ok) twinScene.showNotice("warn", "현재 구간이 끝나면 정지합니다.");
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
  dom.autoPreviewBtn?.addEventListener("click", previewWholeMacro);
  dom.clearStepsBtn?.addEventListener("click", () => {
    ui.macroSteps = [];
    if (ui.activeTask?.action === "macro") clearDraftState();
    renderStepList();
  });
  dom.macroSelect?.addEventListener("change", loadSelectedMacroPreset);
  dom.macroSaveBtn?.addEventListener("click", saveMacroPreset);
  dom.macroDeleteBtn?.addEventListener("click", deleteMacroPreset);

  // 전역 단축키: Escape(장애물 생성 취소), Delete/Backspace(선택된 수동 장애물 삭제)
  window.addEventListener("keydown", (event) => {
    const hasOpenDialog = Boolean(document.querySelector("dialog[open]"));
    const active = document.activeElement;
    if (canDeleteViaPointOnKey({
      key: event.key,
      activeTag: active?.tagName || "",
      isContentEditable: Boolean(active?.isContentEditable),
      hasOpenDialog,
      operatorHidden: Boolean(document.getElementById("view-operator")?.hidden),
      hasModifier: Boolean(event.ctrlKey || event.metaKey || event.altKey),
      isComposing: Boolean(event.isComposing),
      isRepeat: Boolean(event.repeat),
      isDragging: twinScene.isDragging(),
      isRunning: ui.runState === "running",
      toolMode: ui.toolMode,
      viaCount: ui.viaPoints.length,
      selectedObstacle: getSelectedObstacle(),
    })) {
      event.preventDefault();
      deleteSelectedViaPoint();
      return;
    }
    if (event.key === "Escape") {
      if (hasOpenDialog) return;
      if (ui.toolMode === "add_box" || ui.toolMode === "add_cylinder") {
        setToolMode("pick_place", { preserveSidebarTab: true });
      }
      return;
    }
    if (ui.toolMode === "via_point") return;
    if (canDeleteSelectedObstacleOnKey({
      key: event.key,
      activeTag: active?.tagName || "",
      isContentEditable: Boolean(active?.isContentEditable),
      hasOpenDialog,
      operatorHidden: Boolean(document.getElementById("view-operator")?.hidden),
      hasModifier: Boolean(event.ctrlKey || event.metaKey || event.altKey),
      isComposing: Boolean(event.isComposing),
      selectedObstacle: getSelectedObstacle(),
    })) {
      event.preventDefault();
      deleteObstacle(ui.selectedObstacleId);
    }
  });

  // ---- 초기 동기화 ----
  setSidebarTab("robot");
  setJogMode("flange");
  setJogStep(10);
  setToolMode("pick_place", { preserveSidebarTab: true });
  setLoopMode("fixed_sequence");
  renderRepeatControls();
  renderStepList();
  renderObstacleList();
  renderSelectedObstacleInspector();
  syncGridToggleUI(typeof twinScene.isPrecisionGridEnabled === "function" ? twinScene.isPrecisionGridEnabled() : false);
  syncIkToggleUI(typeof twinScene.isIkReachVisible === "function" ? twinScene.isIkReachVisible() : true);
  renderCoordBar(null);
  syncModeVisibility();
  refreshControls();

  return {
    getState: () => ({ ...ui }),
    setSidebarTab,
    setToolMode,
    setLoopMode,
    pollRunStatus,
    destroy: () => stopPolling(),
  };
}
