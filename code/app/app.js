"use strict";
// ADV_ROBOT 협동로봇 제어 화면. 서버(app.py)의 /api/만 부른다. 로봇을 움직이는 요청은 확인 창을 거친 뒤에만 보낸다.

const $ = (selector, root = document) => root.querySelector(selector);
const STATUS_TEXT = { ok: "통과", fail: "실패", warn: "경고" };
const STATUS_ICON = { ok: "i-ok", fail: "i-fail", warn: "i-warn", info: "i-wait" };
const CAMERA_STATUS = {
  disconnected: ["연결 안 됨", "warn"],
  connected: ["연결됨", "ok"],
  error: ["연결 오류", "fail"],
};
const CAMERA_SETUP_LABEL = {
  eye_to_hand: "고정 카메라 (Eye-to-Hand)",
  eye_in_hand: "손목 카메라 (Eye-in-Hand)",
};
const STAGE_NAMES = ["촬영", "검출", "좌표변환", "경로", "동작"];
const VALID_ROLES = ["operator", "manager"];
const ROLE_STORAGE_KEY = "adv_role";

const state = {
  real: false,
  mode: "sim",
  cameraSetup: null,
  captureNeedsEnter: false,
  busy: false,
  plan: null,
  readyFailed: 0,
  role: "operator",
};
const LINK_MS = 2000;
const GRIPPER_TEXT = { open: "열림", closed: "닫힘", moving: "이동 중", off: "신호 없음" };
const SVG_NS = "http://www.w3.org/2000/svg";
const CLASS_COLORS = ["#0f6c80", "#7a4fb3", "#9a5b00", "#2f7d32"];

// ---------- 공통 ----------

function icon(name) {
  const svg = document.createElementNS(SVG_NS, "svg");
  svg.setAttribute("class", "ic");
  svg.setAttribute("aria-hidden", "true");
  const use = document.createElementNS(SVG_NS, "use");
  use.setAttribute("href", `#${name}`);
  svg.append(use);
  return svg;
}

function el(tag, props = {}, ...children) {
  const node = document.createElement(tag);
  Object.assign(node, props);
  node.append(...children.filter((c) => c !== null && c !== undefined));
  return node;
}

async function api(path, body) {
  const options = body === undefined
    ? {}
    : { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) };
  let response;
  try {
    response = await fetch(path, options);
  } catch {
    return { ok: false, reason: "앱 서버에 연결하지 못했습니다. 터미널에서 python app.py가 켜져 있는지 확인하세요." };
  }
  try {
    return await response.json();
  } catch {
    return { ok: false, reason: `서버 응답을 읽지 못했습니다 (HTTP ${response.status}).` };
  }
}

/** 알림 상자: kind = ok | fail | warn | info. detail은 접어 둔 「자세히」에 들어간다. */
function notice(box, kind, title, body = "", detail = "") {
  box.className = `notice ${kind}`;
  box.tabIndex = -1;
  box.replaceChildren(icon(STATUS_ICON[kind]), el("p", { className: "notice-title", textContent: title }));
  if (body) box.append(el("p", { className: "notice-body", textContent: body }));
  if (detail) box.append(el("details", {}, el("summary", { textContent: "자세히 (오류 원문)" }), el("pre", { textContent: detail })));
  box.hidden = false;
}

/** 점검 문구의 `코드`를 <code>로 바꾼 노드 목록. */
function withCode(text) {
  return String(text || "").split("`").map((part, i) => (i % 2 ? el("code", { textContent: part }) : part));
}

/** 끈 버튼은 포커스를 잃는다. 끝난 뒤 그 버튼이 다시 켜졌으면 돌려주고, 아니면 현재 화면의 알림으로 옮긴다. */
function restoreFocus(back) {
  if (back instanceof HTMLElement && back.isConnected && back !== document.body && !back.disabled && !back.closest("[hidden]")) {
    back.focus();
    return;
  }
  const box = document.querySelector("[data-role-view]:not([hidden]) .panel:not([hidden]) .notice:not([hidden])");
  if (box) box.focus();
}

/** 실행 중에는 모든 동작 버튼을 끄고 위 상태 줄에 무엇을 하는지 띄운다. */
async function busy(text, work) {
  const back = document.activeElement;
  state.busy = true;
  $("#busy-text").textContent = text;
  $("#busy").hidden = false;
  document.body.setAttribute("aria-busy", "true");
  refreshButtons();
  try {
    return await work();
  } finally {
    state.busy = false;
    $("#busy").hidden = true;
    document.body.removeAttribute("aria-busy");
    refreshButtons();
    setTimeout(() => restoreFocus(back), 0);
  }
}

function confirmDialog(title, text, items = [], okLabel = "확인", cancelLabel = "취소") {
  const dialog = $("#confirm");
  const opener = document.activeElement;
  if (dialog.open) dialog.close("cancel");
  $("#confirm-title").textContent = title;
  $("#confirm-text").textContent = text;
  const list = $("#confirm-list");
  const safeItems = Array.isArray(items) ? items.filter(Boolean) : [];
  list.replaceChildren(...safeItems.map((item) => el("li", { textContent: String(item) })));
  list.hidden = safeItems.length === 0;
  $("#confirm-ok").textContent = okLabel;
  $("#confirm-cancel").textContent = cancelLabel;
  dialog.returnValue = "";
  dialog.showModal();
  return new Promise((resolve) => {
    dialog.addEventListener("close", () => {
      if (opener instanceof HTMLElement && opener.isConnected && !opener.closest("[hidden]")) opener.focus();
      resolve(dialog.returnValue === "ok");
    }, { once: true });
  });
}

// ---------- 헤더 높이 / 역할 전환 ----------

function syncBarHeight() {
  const bar = $("#app-bar");
  if (!bar) return;
  const h = Math.ceil(bar.getBoundingClientRect().height);
  if (h > 0) document.documentElement.style.setProperty("--bar-h", `${h}px`);
}

function readSavedRole() {
  try {
    const saved = sessionStorage.getItem(ROLE_STORAGE_KEY);
    return VALID_ROLES.includes(saved) ? saved : "operator";
  } catch {
    return "operator";
  }
}

function setRole(role, persist = true) {
  const next = VALID_ROLES.includes(role) ? role : "operator";
  state.role = next;
  document.querySelectorAll("[data-role-tab]").forEach((btn) => {
    const active = btn.dataset.roleTab === next;
    btn.setAttribute("aria-selected", active ? "true" : "false");
    btn.tabIndex = active ? 0 : -1;
  });
  document.querySelectorAll("[data-role-view]").forEach((sec) => {
    sec.hidden = sec.dataset.roleView !== next;
  });
  if (persist) {
    try {
      sessionStorage.setItem(ROLE_STORAGE_KEY, next);
    } catch {
      // sessionStorage가 막혀 있어도 화면 전환은 그대로 동작한다.
    }
  }
  syncBarHeight();
  if (next === "manager") loadManagerSummary();
  window.dispatchEvent(new CustomEvent("role-changed", { detail: { role: next } }));
}

function setSubtab(view, name) {
  document.querySelectorAll(`[data-subtab^="${view}:"]`).forEach((btn) => {
    const active = btn.dataset.subtab === `${view}:${name}`;
    btn.setAttribute("aria-selected", active ? "true" : "false");
    btn.tabIndex = active ? 0 : -1;
  });
  document.querySelectorAll(`[data-subpane^="${view}:"]`).forEach((pane) => { pane.hidden = pane.dataset.subpane !== `${view}:${name}`; });
  document.querySelectorAll("[data-subgroup]").forEach((group) => { group.hidden = !group.querySelector("[data-subpane]:not([hidden])"); });
  window.dispatchEvent(new CustomEvent("subtab-changed", { detail: { view, name } }));
}

function wireSubtabs() {
  document.querySelectorAll(".sub-tabs").forEach((bar) => {
    const tabs = Array.from(bar.querySelectorAll("[data-subtab]"));
    const open = (btn) => setSubtab(...btn.dataset.subtab.split(":"));
    tabs.forEach((btn, i) => {
      btn.addEventListener("click", () => open(btn));
      btn.addEventListener("keydown", (ev) => {
        const after = (i + 1) % tabs.length;
        const before = (i - 1 + tabs.length) % tabs.length;
        const next = { ArrowRight: after, ArrowDown: after, ArrowLeft: before, ArrowUp: before, Home: 0, End: tabs.length - 1 }[ev.key];
        if (next === undefined) return;
        ev.preventDefault();
        tabs[next].focus();
        open(tabs[next]);
      });
    });
  });
}

function showCount(selector, count) {
  const badge = $(selector);
  badge.textContent = String(count);
  badge.hidden = !count;
}

function updateCameraSetupBadge(setup) {
  const badge = $("#camera-setup-badge");
  if (!badge) return;
  state.cameraSetup = setup || null;
  badge.classList.remove("eye-to-hand", "eye-in-hand");
  if (setup === "eye_to_hand" || setup === "eye_in_hand") {
    badge.textContent = CAMERA_SETUP_LABEL[setup];
    badge.classList.add(setup.replace(/_/g, "-"));
  } else {
    badge.textContent = "카메라 구성 확인 필요";
  }
  syncBarHeight();
}

async function loadTwinMeta() {
  const data = await api("/api/twin");
  if (data && data.ok && data.camera_setup) {
    updateCameraSetupBadge(data.camera_setup);
  }
}

// ---------- 상태·점검 ----------

async function loadState() {
  const data = await api("/api/state");
  if (!data.ok) return;
  state.real = Boolean(data.real);
  state.mode = data.mode || (data.real ? "real" : "sim");
  state.captureNeedsEnter = Boolean(data.capture_needs_enter);
  document.body.classList.toggle("real", state.real);
  document.body.classList.toggle("sim", !state.real);
  const mode = $("#mode");
  mode.textContent = state.real ? "실제 장비 · 실제 로봇" : "시뮬레이션 모드 · 가상 로봇";
  mode.classList.toggle("real", state.real);
  mode.classList.toggle("sim", !state.real);
  const simReset = $("#twin-sim-reset");
  if (simReset) simReset.hidden = state.real;
  $("#moved").textContent = data.moved ?? 0;
  syncBarHeight();
}

function showLink(selector, name, on, status) {
  const root = $(selector);
  if (!root) return;
  const text = `${name} ${status}`;
  const label = $(".link-text", root);
  root.classList.toggle("on", Boolean(on));
  if (label && label.textContent !== text) label.textContent = text;
}

function stepsChanged() {
  window.dispatchEvent(new Event("steps-changed"));
}

async function watchLink() {
  const data = await api("/api/link");
  state.link = data;
  stepsChanged();
  const word = (on) => (!data.ok ? "미확인" : on ? "연결됨" : "미연결");
  showLink("#link-robot", "로봇", data.robot, word(data.robot));
  showLink("#link-camera", "카메라", data.camera, word(data.camera));
  showLink("#link-gripper", "그리퍼", ["open", "closed", "moving"].includes(data.gripper), GRIPPER_TEXT[data.gripper] || "미확인");
  setTimeout(watchLink, LINK_MS);
}

function checkItem(item) {
  const status = el("span", { className: `status ${item.status}` }, icon(STATUS_ICON[item.status]), STATUS_TEXT[item.status]);
  const summary = el("summary", {}, status, el("span", { className: "check-title", textContent: `${item.id} ${item.title}` }));
  const body = el("div", { className: "check-body" }, el("p", {}, ...withCode(item.reason)));
  if (item.fix) body.append(el("p", { className: "fix" }, "고치기: ", ...withCode(item.fix)));
  const details = el("details", { className: `check ${item.status}`, open: item.status !== "ok" }, summary, body);
  return el("li", {}, details);
}

async function loadReadiness() {
  const summary = $("#summary");
  summary.textContent = "점검 확인 중…";
  const data = await api("/api/readiness");
  if (!data.items) {
    summary.textContent = "점검 읽기 실패";
    summary.title = `준비 점검을 읽지 못했습니다: ${data.reason}`;
    state.ready = data;
    stepsChanged();
    return;
  }
  state.ready = data;
  stepsChanged();
  const warned = data.items.filter((i) => i.status === "warn").length;
  state.readyFailed = data.failed;
  state.readyProblems = data.items.filter((i) => i.status === "fail").map((i) => `${i.id} ${i.title}: ${i.reason}`);
  if (data.failed && state.real) state.plan = null;
  $("#check-list").replaceChildren(...data.items.map(checkItem));
  if (!state.real) {
    summary.textContent = data.failed ? `시뮬 준비 완료 · 참고 실패 ${data.failed}` : "시뮬 준비 완료";
    summary.title = data.failed
      ? `시뮬레이션 모드에서는 실제 장비 점검 실패(${data.failed}개)가 작업자 화면을 막지 않습니다.`
      : `필수 설정 ${data.total}개 모두 통과${warned ? ` (경고 ${warned}개)` : ""}`;
  } else {
    summary.textContent = data.failed
      ? `점검 ${data.passed}/${data.total} · 실패 ${data.failed}개`
      : `점검 ${data.total}/${data.total} 통과${warned ? ` (경고 ${warned})` : ""}`;
    summary.title = data.failed
      ? `필수 설정 ${data.total}개 중 ${data.passed}개 통과 · 실패 ${data.failed}개\n${state.readyProblems.join("\n")}`
      : `필수 설정 ${data.total}개 모두 통과${warned ? ` (경고 ${warned}개)` : ""}`;
  }
  refreshButtons();
}

async function loadCamera() {
  const box = $("#camera-check");
  box.textContent = "카메라 연결 확인 중입니다.";
  const data = await api("/api/camera/check", {});
  const [label, kind] = CAMERA_STATUS[data.state] || ["확인 못 함", "fail"];
  if (data.frame_invalidated) {
    clearFrame("카메라 연결이 바뀌었습니다. 다시 촬영하세요.");
    $("#notice").hidden = true;
    twinChanged();
  }
  const detail = [
    data.ip && (data.ip === "sim" ? "가상 카메라" : `최근 점검 · 설정 IP ${data.ip}`),
    data.reason,
    data.frame_invalidated && "이전 경로를 폐기했습니다. 다시 촬영하세요.",
  ].filter(Boolean).join(" · ");
  box.replaceChildren(
    el("strong", { textContent: "카메라 " }),
    el("span", { className: `status ${kind}` }, icon(STATUS_ICON[kind]), label),
    el("span", { className: "hint", textContent: detail, hidden: !detail }),
  );
}

function loadChecks() {
  return busy("카메라 연결과 준비 상태를 확인합니다.", () => Promise.all([loadCamera(), loadReadiness()]));
}

// ---------- 단계 줄 ----------

function setStage(name, kind, text) {
  const li = $(`#stages li[data-stage="${name}"]`);
  if (!li) return;
  li.className = kind;
  $(".st-state", li).textContent = text;
}

function resetStages(text = "대기") {
  STAGE_NAMES.forEach((name) => setStage(name, "", text));
}

function showStages(stages) {
  resetStages();
  if (!state.real && stages.length && stages[0].name !== "촬영") setStage("촬영", "ok", "건너뜀 · 옮긴 뒤 장면");
  for (const s of stages) setStage(s.name, s.ok ? "ok" : "fail", s.ok ? (s.seconds ? `${s.seconds} s` : "통과") : "멈춤");
}

// ---------- 시험 점검 ----------

function fmt(value, digits = 1) {
  return typeof value === "number" && Number.isFinite(value) ? value.toFixed(digits) : "—";
}

function showTarget(data) {
  if (!data.base && !data.target) {
    $("#target").replaceChildren(el("div", {}, el("dt", { textContent: "물체" }), el("dd", { textContent: "—" })));
    return;
  }
  const base = data.base || {};
  const found = data.target || {};
  const facts = [
    ["물체", base.name ?? found.name ?? "—"],
    ["점수", fmt(found.score, 2)],
    ["베이스 X", `${fmt(base.x_mm)} mm`],
    ["베이스 Y", `${fmt(base.y_mm)} mm`],
    ["가장 높은 곳 Z", `${fmt(base.z_mm)} mm`],
    ["물체 높이", `${fmt(base.height_mm)} mm`],
    ["손목 rz", `${fmt(data.grip_rz_deg)}°${base.yaw_base_deg === null ? " (둥근 물체, 돌리지 않음)" : ""}`],
    ["놓을 곳", data.slot ? data.slot.name : "—"],
  ];
  $("#target").replaceChildren(...facts.map(([k, v]) => el("div", {}, el("dt", { textContent: k }), el("dd", { textContent: v }))));
}

function showPath(rows) {
  const body = $("#path tbody");
  if (!rows || !rows.length) {
    body.replaceChildren(el("tr", {}, el("td", { colSpan: 8, className: "empty", textContent: "경로가 없습니다." })));
    return;
  }
  body.replaceChildren(...rows.map((r) => el("tr", { className: r.gripper ? "grip" : "" },
    el("td", { textContent: r.n }), el("td", { textContent: r.name }),
    el("td", { className: "num", textContent: fmt(r.x_mm) }), el("td", { className: "num", textContent: fmt(r.y_mm) }),
    el("td", { className: "num", textContent: fmt(r.z_mm) }), el("td", { className: "num", textContent: `${r.speed_mm_s} mm/s` }),
    el("td", { className: "num", textContent: r.expected_s === null ? "—" : fmt(r.expected_s) }),
    el("td", {}, r.gripper ? el("span", { className: "grip-tag", textContent: r.gripper }) : ""))));
}

function showRunTiming(data = {}) {
  const box = $("#run-timing");
  const parts = [];
  if (typeof data.prepare_s === "number") parts.push(`촬영 → 경로 준비 ${fmt(data.prepare_s, 2)}초`);
  if (typeof data.execute_s === "number") parts.push(`동작 확인 → 원위치 복귀 ${fmt(data.execute_s, 2)}초`);
  box.textContent = parts.join(" · ");
  box.hidden = !parts.length;
}

function showShot(frame) {
  const img = $("#shot");
  img.onload = () => {
    img.hidden = false;
    $("#shot-caption").textContent = state.real
      ? "검출 결과. 주황 상자(PICK)가 이번에 집을 물체, 파란 상자는 함께 인식한 물체입니다."
      : "검출 결과. 주황 상자가 목표 물체, 회색은 다른 물체, 흰 사각형은 작업대 영역입니다.";
  };
  img.onerror = () => {
    img.hidden = true;
    $("#shot-caption").textContent = "이번 촬영의 검출 사진을 불러오지 못했습니다.";
  };
  img.src = `/api/image/target?t=${Date.now()}&frame=${encodeURIComponent(frame || "")}`;
}

function showOverrides(used) {
  const box = $("#overrides");
  const keys = Object.entries(used || {});
  box.hidden = !keys.length;
  box.textContent = keys.length ? `설정값 사용(pick_settings.json): ${keys.map(([k, v]) => `${k} ${v}`).join(", ")}` : "";
}

function prepared(data) {
  const box = $("#notice");
  showStages(data.stages || []);
  if (data.target_image) showShot(data.frame_id);
  else $("#shot-caption").textContent = "이번 촬영에서 표시할 검출 사진이 없습니다.";
  $("#moved").textContent = data.moved ?? $("#moved").textContent;
  $("#go-home").hidden = !data.need_home;
  if (data.base) showTarget(data);
  if (data.ok) {
    showRunTiming(data);
    state.plan = data;
    showPath(data.path);
    showOverrides(data.overrides_used);
    const total = data.path.reduce((sum, r) => sum + (r.expected_s || 0), 0);
    notice(box, "ok", "경로 검사 통과 — 확인 후 「동작」을 누르세요",
      `물체 ${data.base.name} → 놓을 곳 ${data.slot.name}. 경유점 6개, 예상 ${total.toFixed(1)} s(첫 구간 제외).`);
  } else if (data.done) {
    setStage("검출", "ok", "남은 물체 없음");
    setStage("동작", "ok", `${data.moved}개 끝`);
    notice(box, "ok", `끝: ${data.moved}개 옮김`, state.real ? "목표 물체가 더 없습니다. 물체를 다시 놓고 「촬영」을 누르세요." : "목표 물체가 더 없습니다. 「촬영」을 다시 누르면 다음 연습 장면으로 시작합니다.");
  } else if (data.need_home) {
    notice(box, "warn", "촬영 대기 자세가 아닙니다", data.reason);
  } else {
    const where = data.stage ? `${data.stage} 단계에서 멈췄습니다` : "실행하지 못했습니다";
    notice(box, "fail", where, data.reason || "", data.detail || "");
  }
}

/** 디지털 트윈(twin.js)에 새 물체·경로·놓을 곳으로 다시 그리라고 알린다. */
function twinChanged() {
  window.dispatchEvent(new Event("twin-changed"));
}

function clearFrame(caption) {
  state.plan = null;
  showRunTiming();
  const img = $("#shot");
  img.hidden = true;
  img.onload = img.onerror = null;
  img.removeAttribute("src");
  $("#shot-caption").textContent = caption;
  showPath([]);
  showTarget({});
  resetStages();
}

function keepTrial() {
  const box = $("#notice");
  state.trial = { kind: ["fail", "warn"].find((kind) => box.classList.contains(kind)) || "ok", text: $(".notice-title", box).textContent };
  stepsChanged();
}

async function prepare() {
  clearFrame("촬영 결과를 기다리는 중입니다.");
  setStage("촬영", "run", state.captureNeedsEnter ? "터미널에서 Enter" : "촬영 중");
  const data = await busy(state.captureNeedsEnter ? "앱을 띄운 터미널에서 Enter를 누르면 찍습니다." : "촬영 → 검출 → 좌표 → 경로를 차례로 하는 중", () => api("/api/prepare", {}));
  prepared(data);
  keepTrial();
  twinChanged();
}

async function go() {
  const p = state.plan;
  const total = p.path.reduce((sum, r) => sum + (r.expected_s || 0), 0);
  const yes = await confirmDialog(
    state.real ? "로봇을 움직입니다" : "연습 로봇으로 실행합니다",
    state.real ? "확인을 누르면 로봇이 바로 움직입니다. 이 화면으로는 멈출 수 없습니다." : "연습 모드라 실제 로봇은 움직이지 않습니다.",
    [
      `물체: ${p.base.name} (X ${fmt(p.base.x_mm)}, Y ${fmt(p.base.y_mm)}, 가장 높은 곳 Z ${fmt(p.base.z_mm)} mm)`,
      `놓을 곳: ${p.slot.name} (X ${fmt(p.slot.x_mm)}, Y ${fmt(p.slot.y_mm)} mm)`,
      `경유점 6개, 예상 ${total.toFixed(1)} s · 2번에서 그리퍼 닫기, 5번에서 열기`,
      "끝나면 촬영 대기 자세로 돌아옵니다",
      "멈추려면 펜던트 비상정지를 누릅니다",
    ],
    "동작",
    "취소",
  );
  if (!yes) return;
  state.plan = null;
  $("#estop").checked = false;
  setStage("동작", "run", "움직이는 중");
  $("#moving").hidden = !state.real;
  const data = await busy("로봇이 움직이는 중 — 멈추려면 펜던트 비상정지", () => api("/api/execute", { token: p.token, confirm: true, estop_ok: true }));
  $("#moving").hidden = true;
  executed(data);
  keepTrial();
}

function executed(data) {
  if (data.frame_invalidated) {
    clearFrame("카메라 연결 상태를 확인한 뒤 다시 촬영하세요.");
    twinChanged();
  }
  const box = $("#notice");
  if (data.ok) {
    showRunTiming(data);
    setStage("동작", "ok", typeof data.execute_s === "number" ? `${data.execute_s} s` : "성공");
    $("#moved").textContent = data.moved;
    notice(box, data.log_warning ? "warn" : "ok", `옮겼습니다 (${data.moved}개째)`,
      `「${data.slot.name}」 자리에 놓고 원위치로 돌아왔습니다. 전체 ${data.total_s}초. 다음 물체는 「촬영」을 누르세요.${data.log_warning ? ` ${data.log_warning}` : ""}`);
  } else {
    setStage("동작", "fail", "멈춤");
    notice(box, "fail", "동작이 멈췄습니다", [data.reason, data.log_warning].filter(Boolean).join(" "), data.detail || "");
  }
  loadPlaces();
  if (state.role === "manager") loadManagerSummary();
}

async function goHome() {
  const yes = await confirmDialog(
    "촬영 대기 자세로 보냅니다",
    "로봇이 지금 X, Y 그대로 위로 곧게 올라간 뒤 관절 이동으로 촬영 대기 자세에 갑니다.",
    ["로봇 주변에 아무도 없습니다", "멈추려면 펜던트 비상정지를 누릅니다"],
    "보내기",
    "취소",
  );
  if (!yes) return;
  $("#moving").hidden = !state.real;
  const data = await busy("촬영 대기 자세로 가는 중", () => api("/api/home/go", { confirm: true, estop_ok: $("#estop").checked }));
  $("#moving").hidden = true;
  $("#go-home").hidden = data.ok;
  notice($("#notice"), data.ok ? "ok" : "fail", data.ok ? "촬영 대기 자세에 도착했습니다" : "보내지 못했습니다", data.reason || "", data.detail || "");
}

function refreshButtons() {
  const engBlocked = state.busy || (state.real && state.readyFailed > 0);
  $("#prepare").disabled = engBlocked || !state.real;
  const estop = $("#estop").checked;
  const ready = Boolean(state.plan && state.plan.ok) && (!state.real || !state.readyFailed);
  $("#go").disabled = state.busy || !ready || !estop;
  $("#go-home").disabled = state.busy || !estop || !state.real;
  $("#go-box").classList.toggle("ready", ready && estop && !state.busy);
  $("#go-why").textContent = goWhy(ready, estop);
  document.querySelectorAll("#panel-grid .btn, #panel-test .btn").forEach((b) => { b.disabled = state.busy; });
  $("#recheck").disabled = state.busy;
}

function goWhy(ready, estop) {
  if (state.busy) return "실행 중입니다. 끝날 때까지 기다리세요.";
  if (!state.real) return "시뮬레이션 모드입니다. 「작업자」 탭의 3D 화면에서 가상 로봇을 조작하세요.";
  if (state.readyFailed) return `먼저 고칠 설정 ${state.readyFailed}개가 있습니다. 고친 뒤 화면을 새로고침하세요. ${(state.readyProblems || []).join(" / ")}`;
  if (!ready) return "「촬영」으로 만든 경로가 검사를 통과해야 「동작」이 켜집니다.";
  if (!estop) return "비상정지 확인란을 체크하면 「동작」이 켜집니다. 물체마다 다시 체크합니다.";
  return "「동작」을 누르면 한 번 더 확인합니다.";
}

// ---------- 놓을 곳 ----------

function svgEl(tag, attrs, text) {
  const node = document.createElementNS(SVG_NS, tag);
  Object.entries(attrs).forEach(([k, v]) => node.setAttribute(k, v));
  if (text !== undefined) node.textContent = text;
  return node;
}

const PLACE_MM = 60;

function drawPlaces(box, places) {
  const xs = [box[0][0], box[0][1], 0, ...places.map((p) => p.x_mm)], ys = [box[1][0], box[1][1], 0, ...places.map((p) => p.y_mm)];
  const xHi = Math.max(...xs) + 60, xLo = Math.min(...xs) - 60, yHi = Math.max(...ys) + 60, yLo = Math.min(...ys) - 60;
  const scale = 560 / Math.max(yHi - yLo, xHi - xLo), size = PLACE_MM * scale;
  const px = (y) => (yHi - y) * scale, py = (x) => (xHi - x) * scale;
  const svg = $("#grid-svg");
  svg.setAttribute("viewBox", `0 0 ${((yHi - yLo) * scale).toFixed(0)} ${((xHi - xLo) * scale).toFixed(0)}`);
  svg.replaceChildren(svg.querySelector("title"));
  svg.append(svgEl("rect", { x: px(box[1][1]), y: py(box[0][1]), width: (box[1][1] - box[1][0]) * scale, height: (box[0][1] - box[0][0]) * scale, class: "ws" }));
  svg.append(svgEl("circle", { cx: px(0), cy: py(0), r: 9, class: "base" }), svgEl("text", { x: px(0) + 14, y: py(0) + 5, class: "lbl" }, "로봇 베이스"));
  places.forEach((p, i) => {
    const color = CLASS_COLORS[i % CLASS_COLORS.length];
    svg.append(svgEl("rect", { x: px(p.y_mm) - size / 2, y: py(p.x_mm) - size / 2, width: size, height: size, rx: 4, fill: p.used ? color : "#ffffff", stroke: color, "stroke-width": 3 }));
    svg.append(svgEl("text", { x: px(p.y_mm), y: py(p.x_mm) + 5, class: "num", fill: p.used ? "#fff" : color }, p.name));
  });
}

function placeItem(p, i) {
  const swatch = el("span", { className: "swatch" });
  swatch.style.background = CLASS_COLORS[i % CLASS_COLORS.length];
  const kind = p.problem ? "fail" : p.outside ? "warn" : "ok";
  const text = p.problem || (p.outside ? "작업 범위 X, Y 밖입니다. 그 자리의 높이와 주변이 비었는지 눈으로 확인하세요." : p.used ? "물체를 놓았습니다" : "비어 있습니다");
  return el("li", {}, el("strong", {}, swatch, p.name),
    p.problem ? null : el("span", { textContent: `X ${fmt(p.x_mm)}, Y ${fmt(p.y_mm)}, Z ${fmt(p.z_mm)} mm${p.outside && p.used ? " · 물체를 놓았습니다" : ""}` }),
    el("span", { className: `status ${kind}` }, icon(STATUS_ICON[kind]), text));
}

async function loadPlaces() {
  const data = await api("/api/places");
  if (!data.ok) return;
  if (data.problem) {
    $("#place-list").replaceChildren(el("li", { className: "status fail" }, icon("i-fail"), ...withCode(data.problem)));
    return;
  }
  $("#place-list").replaceChildren(...data.classes.map(placeItem));
  drawPlaces(data.box, data.classes.filter((p) => !p.problem));
}

// ---------- 장비 테스트 ----------

const TESTS = {
  robot: { path: "/api/test/robot", text: "로봇 상태를 읽는 중" },
  slots: {
    path: "/api/slots/reset", text: "놓을 곳을 비우는 중",
    ask: ["놓을 곳을 모두 비웁니다", "앱이 적어 둔 「물체를 놓았습니다」 기록을 지웁니다. 물체가 남아 있으면 다음 물체가 그 위에 부딪힙니다.", ["실제 놓을 곳의 물체도 치웠습니다"], "비우기", "취소"],
  },
};

async function runTest(name) {
  const test = TESTS[name];
  if (test.ask && !(await confirmDialog(...test.ask))) return;
  const data = await busy(test.text, () => api(test.path, { confirm: true, estop_ok: true }));
  let body = "";
  if (data.tool_pose) body = `끝단 X ${fmt(data.tool_pose[0])}, Y ${fmt(data.tool_pose[1])}, Z ${fmt(data.tool_pose[2])} mm · 관절 ${data.joints_deg.map((a) => fmt(a)).join(", ")}°`;
  notice($("#test-notice"), data.ok ? "ok" : "fail", data.ok ? data.reason : "테스트 실패", data.ok ? body : data.reason || "", data.detail || "");
  if (data.ok && name === "slots") {
    loadPlaces();
    twinChanged();
  }
}

// ---------- 전체 누적 기록 ----------

function mgrCard(label, value, sub = "", tone = "") {
  const cls = tone ? `mgr-card ${tone}` : "mgr-card";
  return el(
    "article",
    { className: cls },
    el("span", { className: "mgr-label", textContent: label }),
    el("strong", { className: "mgr-value", textContent: String(value) }),
    sub ? el("span", { className: "mgr-sub", textContent: sub }) : null,
  );
}

const resultText = (result) => (result === "완주" ? "성공" : result);

async function loadManagerSummary() {
  const cards = $("#manager-summary-cards");
  const tbody = $("#manager-recent-table tbody");
  if (!cards || !tbody) return;
  const data = await api("/api/manager/summary");
  if (!data || !data.ok) {
    cards.replaceChildren(mgrCard("요약 불러오기 실패", "—", data?.reason || "서버 응답 오류", "warn"));
    tbody.replaceChildren(el("tr", {}, el("td", { colSpan: 5, className: "empty", textContent: "최근 기록을 읽지 못했습니다." })));
    return;
  }
  const byClassEntries = Object.entries(data.demo_by_class || {});
  const classCard = el(
    "article",
    { className: "mgr-card" },
    el("span", { className: "mgr-label", textContent: "물체별 성공 (demo_log)" }),
    byClassEntries.length
      ? el("div", { className: "mgr-chips" }, ...byClassEntries.map(([name, count]) => el("span", { className: "mgr-chip", textContent: `${name} ${count}건` })))
      : el("span", { className: "mgr-sub", textContent: "성공한 기록이 아직 없습니다." }),
  );
  const modeLabel = data.mode === "real" ? "실제 장비 모드" : "시뮬레이션 모드";
  const avgDemo = typeof data.demo_avg_total_s === "number" ? `${fmt(data.demo_avg_total_s, 2)} s` : "—";
  const avgApp = typeof data.app_avg_actual_s === "number" ? `${fmt(data.app_avg_actual_s, 2)} s` : "—";
  cards.replaceChildren(
    mgrCard("현재 세션 이동", `${data.moved ?? 0}개`, modeLabel, "ok"),
    mgrCard("시연 총 실행 (demo_log)", `${data.demo_total ?? 0}회`, `성공 ${data.demo_completed ?? 0} · 실패 ${data.demo_failed ?? 0}`, (data.demo_failed || 0) > 0 ? "warn" : "ok"),
    mgrCard("시연 평균 전체 시간", avgDemo, "성공 회차 기준"),
    mgrCard("앱 경로 실행 (app_log)", `${data.app_total ?? 0}회`, `성공 ${data.app_completed ?? 0} · 실패 ${data.app_failed ?? 0}`, (data.app_failed || 0) > 0 ? "warn" : "ok"),
    mgrCard("앱 평균 실행 시간", avgApp, "실제 이동 시간 기준"),
    classCard,
  );
  const recent = Array.isArray(data.demo_recent) ? [...data.demo_recent].reverse() : [];
  if (!recent.length) {
    tbody.replaceChildren(el("tr", {}, el("td", { colSpan: 5, className: "empty", textContent: "저장된 시연 기록이 아직 없습니다." })));
    return;
  }
  tbody.replaceChildren(...recent.map((row) => el(
    "tr",
    {},
    el("td", { textContent: row.time || "—" }),
    el("td", { textContent: row.mode || "—" }),
    el("td", {}, row.result ? el("span", { className: `result-pill ${row.result === "완주" ? "ok" : "fail"}`, textContent: resultText(row.result) }) : "—"),
    el("td", { textContent: row.object || "—" }),
    el("td", { className: "num", textContent: row.total_s ? String(row.total_s) : "—" }),
  )));
}

// ---------- 시작 ----------

function wireRoleTabs() {
  const tabs = Array.from(document.querySelectorAll("[data-role-tab]"));
  tabs.forEach((btn, idx) => {
    btn.addEventListener("click", () => setRole(btn.dataset.roleTab));
    btn.addEventListener("keydown", (event) => {
      let nextIdx = -1;
      if (event.key === "ArrowRight") nextIdx = (idx + 1) % tabs.length;
      else if (event.key === "ArrowLeft") nextIdx = (idx - 1 + tabs.length) % tabs.length;
      else if (event.key === "Home") nextIdx = 0;
      else if (event.key === "End") nextIdx = tabs.length - 1;
      if (nextIdx >= 0) {
        event.preventDefault();
        tabs[nextIdx].focus();
        setRole(tabs[nextIdx].dataset.roleTab);
      }
    });
  });
}

function wireSimAutoSync() {
  const fixed = $("#op-sim-auto");
  const auto = $("#op-auto-sim-auto");
  if (!fixed || !auto) return;
  fixed.addEventListener("change", () => { auto.checked = fixed.checked; });
  auto.addEventListener("change", () => { fixed.checked = auto.checked; });
}

function wire() {
  wireRoleTabs();
  wireSubtabs();
  wireSimAutoSync();
  $("#recheck").addEventListener("click", loadChecks);
  $("#prepare").addEventListener("click", prepare);
  $("#estop").addEventListener("change", refreshButtons);
  $("#go").addEventListener("click", go);
  $("#go-home").addEventListener("click", goHome);
  $("#manager-refresh").addEventListener("click", loadManagerSummary);
  document.querySelectorAll("[data-test]").forEach((b) => b.addEventListener("click", () => runTest(b.dataset.test)));
  window.addEventListener("camera-setup-changed", (ev) => {
    if (ev && ev.detail && ev.detail.camera_setup) updateCameraSetupBadge(ev.detail.camera_setup);
  });
  window.addEventListener("twin-changed", loadTwinMeta);
  const bar = $("#app-bar");
  if (bar && typeof ResizeObserver !== "undefined") {
    let barResizeRaf = 0;
    new ResizeObserver(() => {
      if (barResizeRaf) return;
      barResizeRaf = requestAnimationFrame(() => {
        barResizeRaf = 0;
        syncBarHeight();
      });
    }).observe(bar);
  }
  window.addEventListener("resize", syncBarHeight);
}

// ES 모듈(twin/, twin.js)이 같은 API 헬퍼와 확인 창을 재사용하도록 전역 노출
window.appApi = api;
window.appConfirm = (title, text, items = [], okLabel = "예", cancelLabel = "아니오") =>
  confirmDialog(title, text, items, okLabel, cancelLabel);
window.appSetRole = setRole;

wire();
setRole(readSavedRole(), false);
syncBarHeight();
watchLink();
loadState()
  .then(() => Promise.all([loadTwinMeta(), loadChecks()]))
  .then(() => {
    loadPlaces();
    if (state.role === "manager") loadManagerSummary();
  });
