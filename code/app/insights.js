"use strict";

const SHIFT_COLORS = ["#257de0", "#f47230", "#00b894"];
const SOURCE_COLORS = { engineer: "#6a4ce2", operator: "#008a17" };
const PHONE_MS = 5000;
const insight = { data: null, days: 30, mode: "real", request: 0, measured: null, incident: "", newest: "", jump: false, phoneTimer: 0, charts: {} };

function draw(tag, attrs = {}, text) {
  const node = document.createElementNS(SVG_NS, tag);
  Object.entries(attrs).forEach(([key, value]) => node.setAttribute(key, value));
  if (text !== undefined) node.textContent = text;
  return node;
}

function niceMax(value) {
  if (!(value > 0)) return 4;
  const unit = 10 ** Math.floor(Math.log10(value));
  const step = [1, 2, 4, 5, 8, 10].find((n) => n * unit >= value) * unit;
  return Math.max(4, step);
}

function dayLabel(iso) {
  const [, month, day] = iso.split("-").map(Number);
  return `${month}/${day}`;
}

function legend(items) {
  return el("div", { className: "chart-legend" }, ...items.map(([name, color, line]) => {
    const key = el("span", { className: line ? "key line" : "key" });
    key.style.background = color;
    return el("span", {}, key, name);
  }));
}

function dayChart(host, { title, unit, daily, max, height = 230, paint, rows, items, empty }) {
  const width = Math.max(320, Math.floor(host.clientWidth || 640));
  const pad = { left: 44, right: 14, top: 14, bottom: 26 };
  const plotW = width - pad.left - pad.right;
  const plotH = height - pad.top - pad.bottom;
  const top = niceMax(max);
  const band = plotW / daily.length;
  const x = (i) => pad.left + band * (i + 0.5);
  const y = (value) => pad.top + plotH * (1 - value / top);
  const svg = draw("svg", { xmlns: SVG_NS, width, height, viewBox: `0 0 ${width} ${height}`, role: "img", tabindex: "0", "aria-label": `${title}. 좌우 화살표로 날짜별 값을 봅니다.` });
  for (let i = 0; i <= 4; i += 1) {
    const value = (top * i) / 4;
    svg.append(
      draw("line", { x1: pad.left, x2: width - pad.right, y1: y(value), y2: y(value), stroke: i ? "#e9eef4" : "#b8c4d2", "stroke-width": 1 }),
      draw("text", { x: pad.left - 8, y: y(value) + 4, "text-anchor": "end", "font-size": 12, fill: "#475569" }, String(Number(value.toFixed(1)))),
    );
  }
  const every = Math.max(1, Math.ceil(46 / band));
  daily.forEach((day, i) => {
    if ((daily.length - 1 - i) % every === 0) {
      svg.append(draw("text", { x: x(i), y: height - 7, "text-anchor": "middle", "font-size": 12, fill: "#475569" }, dayLabel(day.date)));
    }
  });
  const guide = draw("line", { y1: pad.top, y2: pad.top + plotH, stroke: "#94a3b8", "stroke-width": 1, visibility: "hidden" });
  svg.append(guide);
  paint({ svg, x, y, band });
  const tip = el("div", { className: "chart-tip", hidden: true });
  const frame = el("div", { className: "chart-frame" }, svg, tip);
  let at = daily.length - 1;
  const show = (i) => {
    at = Math.max(0, Math.min(daily.length - 1, i));
    guide.setAttribute("x1", x(at));
    guide.setAttribute("x2", x(at));
    guide.setAttribute("visibility", "visible");
    tip.replaceChildren(el("p", { textContent: daily[at].date }), ...rows(daily[at]).map(([value, name, color]) => {
      const key = el("span", { className: "key line" });
      key.style.background = color || "transparent";
      return el("p", {}, key, el("strong", { textContent: value }), ` ${name}`);
    }));
    tip.hidden = false;
    const left = x(at) + 12;
    tip.style.left = `${left + tip.offsetWidth > width ? Math.max(0, x(at) - 12 - tip.offsetWidth) : left}px`;
  };
  const hide = () => {
    guide.setAttribute("visibility", "hidden");
    tip.hidden = true;
  };
  svg.addEventListener("pointermove", (ev) => show(Math.floor((ev.clientX - svg.getBoundingClientRect().left - pad.left) / band)));
  svg.addEventListener("pointerleave", hide);
  svg.addEventListener("focus", () => { if (svg.matches(":focus-visible")) show(at); });
  svg.addEventListener("blur", hide);
  svg.addEventListener("keydown", (ev) => {
    const step = { ArrowLeft: -1, ArrowRight: 1 }[ev.key];
    if (!step) return;
    ev.preventDefault();
    show(at + step);
  });
  host.replaceChildren(el("h3", { textContent: `${title} (${unit})` }), items.length > 1 ? legend(items) : "", frame);
  if (empty) frame.append(el("p", { className: "chart-empty", textContent: empty }));
  return svg;
}

function columnPath(left, topY, w, h, round) {
  const r = round ? Math.min(4, w / 2, h) : 0;
  return `M${left},${topY + h}V${topY + r}Q${left},${topY} ${left + r},${topY}H${left + w - r}Q${left + w},${topY} ${left + w},${topY + r}V${topY + h}Z`;
}

function paintProduction(data) {
  const names = data.shifts.map((s) => s.name);
  insight.charts.production = dayChart($("#ins-production"), {
    title: "일자·작업조별 생산량", unit: "개", daily: data.daily,
    max: Math.max(...data.daily.map((d) => d.produced)),
    items: names.map((name, i) => [name, SHIFT_COLORS[i]]),
    empty: data.totals.produced ? "" : "이 기간에 옮긴 물체가 없습니다.",
    rows: (day) => [
      ...names.map((name, i) => [`${day.by_shift[i]}개`, name, SHIFT_COLORS[i]]),
      [`${day.produced}개`, "합계"], [`${day.failed}회`, "실패"],
    ],
    paint: ({ svg, x, y, band }) => {
      const w = Math.min(24, Math.max(3, band * 0.68));
      data.daily.forEach((day, i) => {
        let sum = 0;
        const last = day.by_shift.reduce((found, n, k) => (n ? k : found), -1);
        day.by_shift.forEach((n, k) => {
          if (!n) return;
          const base = y(sum) - (sum ? 2 : 0);
          sum += n;
          svg.append(draw("path", { d: columnPath(x(i) - w / 2, y(sum), w, Math.max(1, base - y(sum)), k === last), fill: SHIFT_COLORS[k] }));
        });
      });
    },
  });
}

function paintCycle(data) {
  const used = Object.keys(data.sources).filter((s) => data.daily.some((d) => d.cycle[s] !== null));
  insight.charts.cycle = dayChart($("#ins-cycle"), {
    title: "개당 평균 사이클 시간", unit: "초", daily: data.daily,
    max: Math.max(0, ...data.daily.flatMap((d) => used.map((s) => d.cycle[s] || 0))),
    items: Object.entries(data.sources).map(([s, name]) => [name, SOURCE_COLORS[s], true]),
    empty: used.length ? "" : "이 기간에 완주한 기록이 없습니다.",
    rows: (day) => Object.entries(data.sources).map(([s, name]) => [day.cycle[s] === null ? "—" : `${fmt(day.cycle[s])}초`, name, SOURCE_COLORS[s]]),
    paint: ({ svg, x, y }) => used.forEach((s) => {
      const points = data.daily.map((d, i) => [x(i), d.cycle[s]]).filter((p) => p[1] !== null).map(([px, v]) => [px, y(v)]);
      svg.append(draw("polyline", { points: points.map((p) => p.join(",")).join(" "), fill: "none", stroke: SOURCE_COLORS[s], "stroke-width": 2, "stroke-linejoin": "round", "stroke-linecap": "round" }));
      points.forEach(([px, py]) => svg.append(draw("circle", { cx: px, cy: py, r: 4, fill: SOURCE_COLORS[s], stroke: "#ffffff", "stroke-width": 2 })));
    }),
  });
}

function table(head, rows, empty) {
  const numeric = head.map((h) => h.startsWith("#"));
  const cell = (tag, value, i) => el(tag, { className: numeric[i] ? "num" : "" }, value instanceof Node ? value : String(value ?? ""));
  return el("table", {},
    el("thead", {}, el("tr", {}, ...head.map((h, i) => cell("th", h.replace("#", ""), i)))),
    el("tbody", {}, ...(rows.length ? rows.map((r) => el("tr", {}, ...r.map((v, i) => cell("td", v, i)))) : [el("tr", {}, el("td", { colSpan: head.length, className: "empty", textContent: empty }))])));
}

const seconds = (value) => (value === null || value === undefined ? "—" : `${fmt(value)}초`);
const firstLine = (text) => String(text || "").split("\n")[0];

function dailyTable(data) {
  return table(["날짜", ...data.shifts.map((s) => `#${s.name}`), "#합계", "#실패", ...Object.values(data.sources).map((n) => `#사이클 · ${n}`)],
    data.daily.filter((d) => d.produced || d.failed).reverse().map((d) => [d.date, ...d.by_shift, d.produced, d.failed, ...Object.keys(data.sources).map((s) => seconds(d.cycle[s]))]),
    "이 기간에 기록이 없습니다.");
}

const objectTable = (data) => table(["물체", "#옮긴 수", "#실패", ...Object.values(data.sources).map((n) => `#사이클 · ${n}`)],
  data.objects.map((o) => [o.name, o.produced, o.failed, ...Object.keys(data.sources).map((s) => seconds(o.cycle[s]))]), "기록이 없습니다.");
const reasonTable = (data, links = false) => table(["멈춘 이유", "#횟수", ...(links ? ["마지막 기록"] : [])],
  data.reasons.map((r) => [firstLine(r.reason), r.count, ...(links ? [r.incident ? whyButton(r.incident) : "—"] : [])]), "실패 기록이 없습니다.");

function whyButton(id) {
  const button = el("button", { type: "button", className: "btn btn-quiet why-btn", textContent: "원인 살펴보기" });
  button.addEventListener("click", () => {
    insight.incident = id;
    insight.jump = true;
    setRole("engineer");
  });
  return button;
}

function summaryItems(data) {
  const t = data.totals;
  return [
    ["옮긴 물체", `${t.produced}개`, `${data.from} ~ ${data.to}`],
    ["완주율", t.rate === null ? "—" : `${t.rate}%`, `완주 ${t.done} · 실패 ${t.failed} · 사람이 중단 ${t.stopped}`],
    ...Object.entries(data.sources).map(([s, name]) => [`사이클 · ${name}`, seconds(t.cycle[s]), s === "engineer" ? "촬영부터 원위치까지" : "이동 시작부터 끝까지, 개당"]),
    ["재시도", `${t.retries}회`, "실패 뒤 10분 안에 다시 실행"],
    ["충돌·안전 신호", data.mode === "sim" ? "—" : `${t.events}회`, data.mode === "sim" ? "시뮬레이션에는 없음" : "앱을 켜 둔 동안 로봇이 보낸 신호"],
  ];
}

function anomalyItem(a) {
  return el("li", { className: a.level }, el("span", { className: `status ${a.level}` }, icon(STATUS_ICON[a.level]), a.title), el("span", { textContent: a.detail.split("\n")[0] }), el("time", { textContent: a.time }), a.incident ? whyButton(a.incident) : null);
}

function renderInsights() {
  const data = insight.data;
  if (!data || $("#view-manager").hidden) return;
  $("#ins-cards").replaceChildren(...summaryItems(data).map(([label, value, sub]) => mgrCard(label, value, sub)));
  paintProduction(data);
  paintCycle(data);
  $("#ins-daily").replaceChildren(dailyTable(data));
  $("#ins-anomalies").replaceChildren(...(data.anomalies.length ? data.anomalies.map(anomalyItem)
    : [el("li", { className: "ok" }, el("span", { className: "status ok" }, icon("i-ok"), "이상 없음"), el("span", { textContent: "이 기간 기록에서 기준을 넘은 것이 없습니다." }))]));
  $("#ins-objects").replaceChildren(objectTable(data));
  $("#ins-reasons").replaceChildren(reasonTable(data, true));
  $("#ins-shifts").textContent = data.shifts.map((s) => `${s.name} ${s.from}~${s.to}시`).join(" · ");
}

async function loadInsights() {
  const mine = insight.request += 1;
  $("#ins-body").classList.add("loading");
  const data = await api("/api/manager/insights", { days: insight.days, mode: insight.mode });
  if (mine !== insight.request) return;
  $("#ins-body").classList.remove("loading");
  $("#ins-error").hidden = data.ok;
  document.querySelectorAll("[data-report]").forEach((b) => { b.disabled = !data.ok; });
  if (!data.ok) {
    notice($("#ins-error"), "fail", "통계를 불러오지 못했습니다", data.reason);
    return;
  }
  insight.data = data;
  renderInsights();
}

function save(name, type, text) {
  const url = URL.createObjectURL(new Blob([text], { type }));
  const link = el("a", { href: url, download: name });
  document.body.append(link);
  link.click();
  link.remove();
  setTimeout(() => URL.revokeObjectURL(url), 10000);
}

function csvCell(value) {
  const text = value === null || value === undefined ? "" : String(value);
  const safe = typeof value !== "number" && /^[=+\-@\t\r]/.test(text) ? `'${text}` : text;
  return /[",\n\r]/.test(safe) ? `"${safe.replaceAll('"', '""')}"` : safe;
}

function reportCsv(data) {
  const head = ["시각", "작업일", "작업조", "실행 화면", "물체", "결과", "옮긴 수", "사이클_s", "재시도", "멈춘 이유"];
  const rows = data.runs.map((r) => [r.time, r.day, r.shift, r.source, r.object, r.result, r.count, r.cycle_s, r.retry ? "예" : "", r.reason]);
  return `\ufeff${[head, ...rows].map((r) => r.map(csvCell).join(",")).join("\r\n")}\r\n`;
}

function reportHtml(data) {
  const doc = document.implementation.createHTMLDocument("품질 리포트");
  doc.documentElement.lang = "ko";
  const mode = data.mode === "real" ? "실제 장비" : "시뮬레이션";
  const position = data.position;
  const css = "body{font:15px/1.5 'Segoe UI','Malgun Gothic',sans-serif;color:#0f172a;max-width:1000px;margin:32px auto;padding:0 20px}h1{font-size:24px}h2{font-size:18px;margin-top:28px}table{border-collapse:collapse;width:100%}th,td{border-bottom:1px solid #dce3eb;padding:6px 8px;text-align:left}.num{text-align:right}svg{max-width:100%;height:auto}.key{display:inline-block;width:12px;height:12px;margin:0 5px 0 12px;border-radius:2px;print-color-adjust:exact;-webkit-print-color-adjust:exact}@media print{h2{break-after:avoid}tr,svg{break-inside:avoid}}";
  const head = (text) => el("h2", { textContent: text });
  const chart = (svg, items) => {
    const copy = svg.cloneNode(true);
    copy.removeAttribute("tabindex");
    return el("div", {}, legend(items), copy);
  };
  const nodes = [
    el("h1", { textContent: "품질 리포트" }),
    el("p", { textContent: `${data.from} ~ ${data.to} · ${mode} · 작성 ${data.made}` }),
    head("요약"), table(["항목", "값", "기준"], summaryItems(data), ""),
    head("일자·작업조별 생산량"), chart(insight.charts.production, data.shifts.map((s, i) => [`${s.name} ${s.from}~${s.to}시`, SHIFT_COLORS[i]])),
    head("개당 평균 사이클 시간 (초)"), chart(insight.charts.cycle, Object.entries(data.sources).map(([s, name]) => [name, SOURCE_COLORS[s]])),
    dailyTable(data), head("물체별"), objectTable(data), head("멈춘 이유"), reasonTable(data),
    head("이상 탐지"), table(["시각", "종류", "내용"], data.anomalies.map((a) => [a.time, a.title, firstLine(a.detail)]), "기준을 넘은 기록이 없습니다."),
    head("위치 오차 (지금 보정 기준)"), el("p", { textContent: position.n ? `${position.n}회 측정 · XY 오차 RMS ${position.rms_xy} mm, 최대 ${position.max_xy} mm. ${position.verdict}` : position.verdict }),
  ];
  doc.head.append(el("meta", { name: "viewport", content: "width=device-width" }), el("style", { textContent: css }));
  doc.body.append(...nodes);
  return `<!doctype html>\n${doc.documentElement.outerHTML.replace("<head>", '<head><meta charset="utf-8">')}`;
}

function exportReport(kind) {
  const data = insight.data;
  if (!data) return;
  const name = `품질리포트_${data.mode === "real" ? "실제" : "시뮬"}_${data.from}_${data.to}`;
  if (kind === "csv") save(`${name}.csv`, "text/csv;charset=utf-8", reportCsv(data));
  else save(`${name}.html`, "text/html;charset=utf-8", reportHtml(data));
}

const percent = (value) => (typeof value === "number" ? `${(value * 100).toFixed(1)}%` : "—");

async function loadShot() {
  const data = await api("/api/engineer/shot");
  if (!data.ok) {
    $("#eng-shot-when").textContent = `촬영 결과를 읽지 못했습니다: ${data.reason}`;
    return;
  }
  const taken = data.taken;
  $("#eng-shot-when").textContent = taken ? `${taken.time} 촬영 · ${taken.ok ? "경로까지 통과" : `멈춤: ${firstLine(taken.reason)}`}` : "저장된 촬영이 없습니다. 실제 장비에서 「촬영」을 누르면 여기에 나옵니다.";
  const stamp = Date.now();
  [["#eng-shot-color", "target"], ["#eng-shot-depth", "depth"]].forEach(([selector, name]) => {
    const img = $(selector);
    img.onload = () => { img.hidden = false; };
    img.onerror = () => { img.hidden = true; };
    img.src = `/api/image/${name}?t=${stamp}`;
  });
  $("#eng-depth-caption").textContent = data.depth
    ? `depth 사진. 진할수록 가깝습니다(${data.depth.near_mm}~${data.depth.far_mm} mm). 주황색은 거리를 못 잰 곳입니다.` : "depth 사진이 없습니다.";
  const camera = taken?.camera || {};
  const facts = [
    ["거리를 잰 비율 (전체)", percent(taken?.valid_frame ?? data.depth?.valid)], ["거리를 잰 비율 (목표 물체)", percent(taken?.valid_target)],
    ["물체 높이", taken?.base ? `${fmt(taken.base.height_mm)} mm` : "—"], ["작업대 높이 Z", taken?.base ? `${fmt(taken.base.table_z_mm)} mm` : "—"],
    ["3D 노출", camera.exposure_3d_ms ? `${camera.exposure_3d_ms.join(", ")} ms` : "—"], ["2D 노출", camera.exposure_2d_mode || "—"],
    ...(taken?.stages || []).map((s) => [`${s.name} 시간`, `${fmt(s.s, 2)}초`]),
  ];
  $("#eng-shot-facts").replaceChildren(...facts.map(([k, v]) => el("div", {}, el("dt", { textContent: k }), el("dd", { textContent: v }))));
  $("#eng-shot-objects").replaceChildren(table(["#번호", "물체", "#점수", "#카메라 거리 mm", "#윗면 거리 mm", "#넓이 px", "#depth 빈 곳"],
    data.objects.map((o, i) => [i + 1, o.name, fmt(o.score, 2), fmt(o.z_mm), fmt(o.z_top_mm), fmt(o.area_px, 0), o.nan_pct === null ? "—" : `${fmt(o.nan_pct)}%`]), "찾은 물체가 없습니다."));
}

function incidentMap(data) {
  const [[xLo, xHi], [yLo, yHi]] = data.box;
  const stops = data.path.filter((p) => p.x_mm !== null && p.y_mm !== null);
  const xs = [xLo, xHi, 0, ...stops.map((p) => p.x_mm)];
  const ys = [yLo, yHi, 0, ...stops.map((p) => p.y_mm)];
  const pad = 50;
  const [top, left] = [Math.max(...xs) + pad, Math.max(...ys) + pad];
  const px = (p) => [left - p.y_mm, top - p.x_mm];
  const [width, height] = [left - Math.min(...ys) + pad, top - Math.min(...xs) + pad];
  const svg = draw("svg", { viewBox: `0 0 ${width} ${height}`, role: "img", "aria-label": "위에서 본 경로와 멈춘 구간" });
  svg.append(draw("rect", { x: left - yHi, y: top - xHi, width: yHi - yLo, height: xHi - xLo, fill: "none", stroke: "#94a3b8", "stroke-width": 1.5, "stroke-dasharray": "7 6" }));
  const shape = (item, fill, stroke) => {
    const [cx, cy] = px(item);
    const w = item.width_x_mm ?? item.long_mm ?? item.size_mm ?? 40;
    const d = item.width_y_mm ?? item.short_mm ?? w;
    svg.append(item.round
      ? draw("circle", { cx, cy, r: w / 2, fill, stroke, "stroke-width": 1.5 })
      : draw("rect", { x: cx - d / 2, y: cy - w / 2, width: d, height: w, fill, stroke, "stroke-width": 1.5, transform: `rotate(${-(item.yaw_deg || 0)} ${cx} ${cy})` }),
    draw("text", { x: cx, y: cy - w / 2 - 6, "text-anchor": "middle", "font-size": 13, fill: "#475569" }, item.name));
  };
  data.obstacles.forEach((o) => shape(o, "#e2e8f0", "#64748b"));
  data.objects.forEach((o) => shape(o, "#dbeafe", "#257de0"));
  svg.append(draw("circle", { cx: left, cy: top, r: 9, fill: "#334155" }), draw("text", { x: left - 14, y: top + 5, "text-anchor": "end", "font-size": 13, fill: "#475569" }, "로봇 받침"));
  data.path.slice(1).forEach((point, i) => {
    const before = data.path[i];
    if ([before.x_mm, before.y_mm, point.x_mm, point.y_mm].includes(null)) return;
    const [[x1, y1], [x2, y2]] = [px(before), px(point)];
    const part = i + 1 <= data.reached ? { stroke: "#334155", "stroke-width": 3 }
      : i === data.reached ? { stroke: "#dc2626", "stroke-width": 5 } : { stroke: "#94a3b8", "stroke-width": 2, "stroke-dasharray": "5 5" };
    svg.append(draw("line", { x1, y1, x2, y2, "stroke-linecap": "round", ...part }));
  });
  const goal = data.path[data.reached + 1];
  if (goal && goal.x_mm !== null) {
    const [cx, cy] = px(goal);
    const from = data.path[data.reached];
    const upright = from && Math.hypot(from.x_mm - goal.x_mm, from.y_mm - goal.y_mm) < 1;
    const text = !upright ? "여기로 가던 중" : goal.z_mm > from.z_mm ? "여기서 올라가던 중" : "여기서 내려가던 중";
    svg.append(draw("circle", { cx, cy, r: 9, fill: "#dc2626", stroke: "#ffffff", "stroke-width": 2 }),
      draw("text", { x: cx, y: cy + 42, "text-anchor": "middle", "font-size": 16, "font-weight": 700, fill: "#b91c1c", stroke: "#ffffff", "stroke-width": 5, "paint-order": "stroke" }, text));
  }
  return svg;
}

function whereStopped(data) {
  const total = data.path.length;
  if (!total) return "경로를 만들기 전이나 만드는 중에 멈췄습니다.";
  const goal = data.path[data.reached + 1];
  if (!goal) return `경유점 ${total}개를 모두 지난 뒤 멈췄습니다.`;
  if (data.reached < 0) return `첫 경유점(${goal.name})에 닿기 전에 멈췄습니다.`;
  return `${total}개 중 ${data.reached + 1}번째 「${data.path[data.reached].name}」까지 가고, 「${goal.name}」에 닿기 전에 멈췄습니다.`;
}

function ago(value) {
  return value < 90 ? `${Math.round(value)}초` : `${Math.round(value / 60)}분`;
}

function showIncident(data) {
  const box = el("div", { className: "notice" });
  notice(box, "fail", firstLine(data.reason) || "멈춘 이유가 기록되지 않았습니다", [data.reason.split("\n").slice(1).join("\n"), whereStopped(data)].filter(Boolean).join("\n"));
  const hints = el("ul", { className: "incident-hints" }, ...(data.hints.length ? data.hints : [{ kind: "info", text: "자동으로 찾은 이상은 없습니다. 멈춘 이유와 경로를 먼저 보세요." }])
    .map((h) => el("li", { className: h.kind }, icon(STATUS_ICON[h.kind]), el("span", { textContent: h.text }))));
  const captions = { color: "실패 전 마지막 사진", depth: "거리 사진. 주황색은 거리를 못 잰 곳입니다." };
  const photos = data.images.map((kind) => el("figure", {},
    el("img", { src: `/api/engineer/incident_image?id=${encodeURIComponent(data.id)}&kind=${kind}`, alt: captions[kind] }),
    el("figcaption", { textContent: kind === "color" ? `${captions.color} (실패 ${ago(data.shot.age_s)} 전)` : captions.depth })));
  const facts = [
    ["시각", data.time], ["실행", `${data.mode === "real" ? "실제 장비" : "시뮬레이션"} · ${data.source}`], ["물체", data.object || "미확인"],
    ["멈출 때까지", seconds(data.seconds)], ["그리퍼에 든 물체", data.holding === null ? "모름" : data.holding ? "있었음 (명령 기준)" : "없었음 (명령 기준)"],
  ];
  $("#incident-body").replaceChildren(
    box, el("h3", { textContent: "살펴볼 점" }), hints,
    el("div", { className: "incident-grid" },
      el("figure", { className: "incident-map" }, incidentMap(data), el("figcaption", { textContent: "위에서 본 그림. 검은 선은 지나간 길, 빨간 선은 멈춘 구간, 점선은 남은 길입니다." })),
      el("div", { className: "incident-photos" }, ...(photos.length ? photos : [el("p", { className: "hint", textContent: data.mode === "sim" ? "시뮬레이션이라 사진이 없습니다." : "남은 사진이 없습니다." })]))),
    el("dl", { className: "target" }, ...facts.map(([k, v]) => el("div", {}, el("dt", { textContent: k }), el("dd", { textContent: v })))),
    el("div", { className: "table-wrap" }, table(["#번호", "경유점", "#X mm", "#Y mm", "#Z mm", "그리퍼", "상태"],
      data.path.map((p, i) => [i + 1, p.name, p.x_mm === null ? "—" : fmt(p.x_mm), p.y_mm === null ? "—" : fmt(p.y_mm), p.z_mm === null ? "—" : fmt(p.z_mm), p.grip,
        i <= data.reached ? "지나감" : i === data.reached + 1 ? "가던 중" : "남음"]), "남은 경로가 없습니다.")),
  );
}

async function openIncident(id) {
  insight.incident = id;
  $("#incident-pick").value = id;
  const data = await api(`/api/engineer/incident?id=${encodeURIComponent(id)}`);
  if (insight.incident !== id) return;
  if (data.ok) {
    showIncident(data);
    return;
  }
  const box = el("div", {});
  notice(box, "warn", "기록을 열지 못했습니다", data.reason);
  $("#incident-body").replaceChildren(box);
}

async function loadIncidents() {
  const jump = insight.jump;
  insight.jump = false;
  const data = await api("/api/engineer/incidents");
  const items = data.ok ? data.items : [];
  $("#incident-pick").disabled = !items.length;
  $("#incident-pick").replaceChildren(...(items.length ? items.map((i) => el("option", { value: i.id, textContent: `${i.time} · ${i.mode === "real" ? "실제" : "시뮬"} · ${i.object} · ${firstLine(i.reason).slice(0, 40)}` }))
    : [el("option", { value: "", textContent: "기록 없음" })]));
  if (!items.length) {
    $("#incident-body").replaceChildren(el("p", { className: "hint", textContent: data.ok ? "아직 실패 기록이 없습니다. 로봇이 작업 중에 멈추면 사진, 경로, 멈춘 곳이 여기에 남습니다." : data.reason }));
  } else {
    const fresh = insight.newest !== items[0].id;
    insight.newest = items[0].id;
    await openIncident(jump || (!fresh && items.some((i) => i.id === insight.incident)) ? insight.incident : items[0].id);
  }
  if (jump) {
    $("#panel-incident").scrollIntoView({ block: "start" });
    $("#incident-title").focus({ preventScroll: true });
  }
}

function errorBox(kind, title, body = "") {
  notice($("#eng-error-notice"), kind, title, body);
}

function showErrors(data) {
  const picker = $("#eng-error-object");
  const kept = insight.measured?.id === data.measured?.id ? picker.value : "0";
  insight.measured = data.measured;
  const objects = data.measured?.objects || [];
  picker.replaceChildren(...(objects.length ? objects.map((o, i) => el("option", { value: String(i), textContent: `${i + 1}. ${o.name} (X ${fmt(o.x_mm)}, Y ${fmt(o.y_mm)}, 윗면 Z ${fmt(o.z_mm)})` }))
    : [el("option", { value: "", textContent: "먼저 촬영하세요" })]));
  if (objects.length) picker.value = kept;
  $("#eng-error-when").textContent = data.measured ? `${data.measured.time}에 잰 위치입니다.` : "앱을 켠 뒤 촬영한 물체가 없습니다. 「촬영」이나 작업자 화면의 「장면 촬영」을 먼저 누르세요.";
  $("#eng-error-save").disabled = !objects.length;
  const s = data.summary;
  const facts = s.n ? [["측정 횟수", `${s.n}회`], ["평균 차이 X", `${fmt(s.mean_dx, 2)} mm`], ["평균 차이 Y", `${fmt(s.mean_dy, 2)} mm`], ["평균 차이 Z", s.mean_dz === null ? "—" : `${fmt(s.mean_dz, 2)} mm`],
    ["XY 오차 RMS", `${fmt(s.rms_xy, 2)} mm`], ["XY 오차 최대", `${fmt(s.max_xy, 2)} mm`]] : [["측정 횟수", "0회"]];
  $("#eng-error-facts").replaceChildren(...facts.map(([k, v]) => el("div", {}, el("dt", { textContent: k }), el("dd", { textContent: v }))));
  const verdict = $("#eng-error-verdict");
  verdict.className = `eng-verdict ${s.kind}`;
  verdict.replaceChildren(icon(STATUS_ICON[s.kind]), `${s.verdict} (보정 날짜 ${s.calibration})`);
  $("#eng-error-rows").replaceChildren(table(["시각", "물체", "#실제 X", "#실제 Y", "#차이 X", "#차이 Y", "#차이 Z", "#XY 거리"],
    data.rows.map((r) => [r.time, r.name, fmt(r.actual[0]), fmt(r.actual[1]), fmt(r.dx, 2), fmt(r.dy, 2), fmt(r.dz, 2), fmt(r.xy, 2)]), "지금 보정으로 잰 기록이 없습니다."));
}

async function loadErrors() {
  const data = await api("/api/engineer/errors");
  if (data.ok) showErrors(data);
}

async function saveError(event) {
  event.preventDefault();
  const read = (id) => ($(id).value.trim() === "" ? null : Number($(id).value));
  const data = await api("/api/engineer/errors", {
    shot: insight.measured?.id, object: Number($("#eng-error-object").value), x_mm: read("#eng-error-x"), y_mm: read("#eng-error-y"), z_mm: read("#eng-error-z"),
  });
  if (!data.ok) {
    errorBox("fail", "기록하지 못했습니다", data.reason);
    loadErrors();
    return;
  }
  showErrors(data);
  const row = data.rows[0];
  errorBox("ok", "기록했습니다", `차이 X ${fmt(row.dx, 2)}, Y ${fmt(row.dy, 2)}, Z ${fmt(row.dz, 2)} mm`);
}

async function readTip() {
  const data = await busy("로봇 손가락 끝 위치를 읽는 중", () => api("/api/engineer/tip", {}));
  if (!data.ok) {
    errorBox("fail", "로봇 위치를 읽지 못했습니다", data.reason);
    return;
  }
  ["x", "y", "z"].forEach((axis, i) => { $(`#eng-error-${axis}`).value = data.tip[i].toFixed(1); });
  errorBox("info", "손가락 끝 위치를 넣었습니다", "손가락 끝이 물체 윗면 한가운데에 닿아 있을 때만 맞는 값입니다. 아니면 직접 고치세요.");
}

async function watchPhone() {
  clearTimeout(insight.phoneTimer);
  if (state.role !== "engineer") return;
  if (!document.hidden) {
    const data = await api("/api/engineer/phone");
    const status = $("#phone-state");
    const kind = data.ok ? data.kind : "fail";
    status.className = `status ${kind}`;
    status.replaceChildren(icon(STATUS_ICON[kind]), data.ok ? data.label : "확인 못 함");
    $("#phone-detail").textContent = data.ok ? data.detail : data.reason;
  }
  clearTimeout(insight.phoneTimer);
  insight.phoneTimer = setTimeout(watchPhone, PHONE_MS);
}

async function testPhone() {
  const button = $("#phone-test");
  button.disabled = true;
  button.textContent = "확인 중…";
  const data = await api("/api/engineer/phone/test", {});
  button.disabled = false;
  button.textContent = "영상 확인";
  $("#phone-result").hidden = !data.ok;
  $("#phone-notice").hidden = data.ok && data.live;
  if (!data.ok) {
    notice($("#phone-notice"), "fail", "영상을 확인하지 못했습니다", data.reason);
    return;
  }
  if (!data.live) notice($("#phone-notice"), "warn", "영상이 멈춰 있습니다", "2초 동안 화면이 바뀌지 않았습니다. 폰 화면이 꺼졌거나 연결이 끊겼는지 확인하세요.");
  $("#phone-image").src = data.image;
  const facts = [["초당 새 화면", `${fmt(data.fps)}장`], ["가장 길게 멈춘 시간", `${fmt(data.longest_gap_s, 2)}초`], ["화면 크기", `${data.width} × ${data.height}`], ["확인한 시각", new Date().toLocaleTimeString("ko-KR")]];
  $("#phone-facts").replaceChildren(...facts.map(([k, v]) => el("div", {}, el("dt", { textContent: k }), el("dd", { textContent: v }))));
}

function openRole(role) {
  if (role === "manager") loadInsights();
  if (role === "engineer") {
    loadIncidents();
    loadShot();
    loadErrors();
    watchPhone();
  }
}

$("#ins-days").addEventListener("change", (ev) => { insight.days = Number(ev.target.value); loadInsights(); });
$("#ins-mode").addEventListener("change", (ev) => { insight.mode = ev.target.value; loadInsights(); });
$("#manager-refresh").addEventListener("click", loadInsights);
document.querySelectorAll("[data-report]").forEach((b) => b.addEventListener("click", () => exportReport(b.dataset.report)));
$("#eng-error-form").addEventListener("submit", saveError);
$("#eng-error-tip").addEventListener("click", readTip);
$("#incident-pick").addEventListener("change", (ev) => { if (ev.target.value) openIncident(ev.target.value); });
$("#phone-test").addEventListener("click", testPhone);
window.addEventListener("role-changed", (ev) => openRole(ev.detail.role));
window.addEventListener("twin-changed", () => {
  if (state.role === "engineer") {
    loadIncidents();
    loadShot();
    loadErrors();
  }
});
let insightResize = 0;
window.addEventListener("resize", () => {
  clearTimeout(insightResize);
  insightResize = setTimeout(renderInsights, 150);
});
openRole(state.role);
