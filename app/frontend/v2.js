"use strict";

/* ============================================================================
 * FabFlow 관제실 v2 — 인터랙티브 SVG 팹 지도 + 실시간 관제 + 일괄 Pod 추가 + 데모 모드
 * 기존 index.html / dashboard.js / style.css 및 백엔드 API 계약은 그대로 유지합니다.
 * ============================================================================ */

const SVG_NS = "http://www.w3.org/2000/svg";
const MAP_SCALE = 37.5;
const MAP_PAD_X = 18;
const MAP_PAD_Y = 20;
const WORLD_MIN_X = -21.0;
const WORLD_MAX_Y = 18.0;

const toX = wx => MAP_PAD_X + (wx - WORLD_MIN_X) * MAP_SCALE;
const toY = wy => MAP_PAD_Y + (WORLD_MAX_Y - wy) * MAP_SCALE;
const toWorld = (sx, sy) => [
  WORLD_MIN_X + (sx - MAP_PAD_X) / MAP_SCALE,
  WORLD_MAX_Y - (sy - MAP_PAD_Y) / MAP_SCALE,
];

// nav_map_dual.json (54개 구조물 좌표)
const WALL_BOXES = [
  {name:"Walls/S_L", min:[-21.0,-2.075], max:[-8.0,-1.925]},
  {name:"Walls/S_R", min:[-6.0,-2.075], max:[7.0,-1.925]},
  {name:"Walls/N", min:[-21.0,17.925], max:[7.0,18.075]},
  {name:"Walls/W", min:[-21.075,-2.0], max:[-20.925,18.0]},
  {name:"Walls/E", min:[6.925,-2.0], max:[7.075,18.0]},
  {name:"Door/Frame0", min:[-8.08,-2.1], max:[-8.0,-1.9]},
  {name:"Door/Frame1", min:[-6.0,-2.1], max:[-5.92,-1.9]},
  {name:"Walls/Pillar0", min:[-17.65,-1.925], max:[-17.35,-1.675]},
  {name:"Walls/Pillar1", min:[-17.65,17.675], max:[-17.35,17.925]},
  {name:"Walls/Pillar2", min:[-14.15,-1.925], max:[-13.85,-1.675]},
  {name:"Walls/Pillar3", min:[-14.15,17.675], max:[-13.85,17.925]},
  {name:"Walls/Pillar4", min:[-10.65,-1.925], max:[-10.35,-1.675]},
  {name:"Walls/Pillar5", min:[-10.65,17.675], max:[-10.35,17.925]},
  {name:"Walls/Pillar6", min:[-7.15,17.675], max:[-6.85,17.925]},
  {name:"Walls/Pillar7", min:[-3.65,-1.925], max:[-3.35,-1.675]},
  {name:"Walls/Pillar8", min:[-3.65,17.675], max:[-3.35,17.925]},
  {name:"Walls/Pillar9", min:[-0.15,-1.925], max:[0.15,-1.675]},
  {name:"Walls/Pillar10", min:[-0.15,17.675], max:[0.15,17.925]},
  {name:"Walls/Pillar11", min:[3.35,-1.925], max:[3.65,-1.675]},
  {name:"Walls/Pillar12", min:[3.35,17.675], max:[3.65,17.925]},
  {name:"Walls/Pillar13", min:[-20.925,1.35], max:[-20.675,1.65]},
  {name:"Walls/Pillar14", min:[6.675,1.35], max:[6.925,1.65]},
  {name:"Walls/Pillar15", min:[-20.925,4.85], max:[-20.675,5.15]},
  {name:"Walls/Pillar16", min:[6.675,4.85], max:[6.925,5.15]},
  {name:"Walls/Pillar17", min:[-20.925,8.35], max:[-20.675,8.65]},
  {name:"Walls/Pillar18", min:[6.675,8.35], max:[6.925,8.65]},
  {name:"Walls/Pillar19", min:[-20.925,11.85], max:[-20.675,12.15]},
  {name:"Walls/Pillar20", min:[6.675,11.85], max:[6.925,12.15]},
  {name:"Walls/Pillar21", min:[-20.925,15.35], max:[-20.675,15.65]},
  {name:"Walls/Pillar22", min:[6.675,15.35], max:[6.925,15.65]},
];

// 공정 장비 (tool5는 장비이며 스토커라고 부르지 않습니다)
const TOOL_GEOM = {
  tool1: {sub:"EPR10", min:[-6.529,12.497], max:[-4.0,14.003], dock:[-2.98,13.25], inPort:[-4.1,13.6], outPort:[-4.1,12.9]},
  tool2: {sub:"EOX10", min:[-6.531,8.595], max:[-3.2,11.105], dock:[-2.18,9.85], inPort:[-3.3,10.2], outPort:[-3.3,9.5]},
  tool3: {sub:"LST10", min:[-6.529,5.397], max:[-3.8,7.204], dock:[-2.78,6.3], inPort:[-3.9,6.65], outPort:[-3.9,5.95]},
  tool4: {sub:"DOX10", min:[2.0,-1.527], max:[6.541,-0.023], dock:[0.98,-0.78], inPort:[2.1,-1.1], outPort:[2.1,-0.4]},
  tool5: {sub:"장비 · IO", min:[5.325,13.4], max:[6.525,15.8], dock:[3.78,14.6], inPort:[5.02,15.1], outPort:[5.02,14.1]},
  tool6: {sub:"EPR10_B", min:[-10.0,12.497], max:[-7.471,14.003], dock:[-11.03,13.25], inPort:[-9.9,12.9], outPort:[-9.9,13.6]},
  tool7: {sub:"EOX10_B", min:[-10.8,8.595], max:[-7.469,11.105], dock:[-11.83,9.85], inPort:[-10.7,9.5], outPort:[-10.7,10.2]},
  tool8: {sub:"LST10_B", min:[-10.2,5.396], max:[-7.471,7.203], dock:[-11.23,6.3], inPort:[-10.1,5.95], outPort:[-10.1,6.65]},
};

// 선반 (미완 스토커 s1~s8, 완료 스토커 d1~d5)
const SHELF_GEOM = {
  s1: {kind:"stocker", dir:"N", min:[-2.02,17.105], max:[-0.38,17.545], cols:[-1.6,-1.2,-0.8,-0.4]},
  s2: {kind:"stocker", dir:"N", min:[0.08,17.105], max:[1.72,17.545], cols:[0.5,0.9,1.3,1.7]},
  s3: {kind:"stocker", dir:"N", min:[2.18,17.105], max:[3.82,17.545], cols:[2.6,3.0,3.4,3.8]},
  s4: {kind:"stocker", dir:"E", min:[6.105,10.08], max:[6.545,11.72], cols:[11.3,10.9,10.5,10.1]},
  s5: {kind:"stocker", dir:"E", min:[6.105,7.98], max:[6.545,9.62], cols:[9.2,8.8,8.4,8.0]},
  s6: {kind:"stocker", dir:"E", min:[6.105,5.88], max:[6.545,7.52], cols:[7.1,6.7,6.3,5.9]},
  s7: {kind:"stocker", dir:"E", min:[6.105,3.78], max:[6.545,5.42], cols:[5.0,4.6,4.2,3.8]},
  s8: {kind:"stocker", dir:"E", min:[6.105,1.68], max:[6.545,3.32], cols:[2.9,2.5,2.1,1.7]},
  d1: {kind:"done_stocker", dir:"W", min:[-20.545,10.08], max:[-20.105,11.72], cols:[10.5,10.9,11.3,11.7]},
  d2: {kind:"done_stocker", dir:"W", min:[-20.545,7.98], max:[-20.105,9.62], cols:[8.4,8.8,9.2,9.6]},
  d3: {kind:"done_stocker", dir:"W", min:[-20.545,5.88], max:[-20.105,7.52], cols:[6.3,6.7,7.1,7.5]},
  d4: {kind:"done_stocker", dir:"W", min:[-20.545,3.78], max:[-20.105,5.42], cols:[4.2,4.6,5.0,5.4]},
  d5: {kind:"done_stocker", dir:"W", min:[-20.545,1.68], max:[-20.105,3.32], cols:[2.1,2.5,2.9,3.3]},
};

const CHARGER_PADS = [
  {id:"c1", x:-18.0, y:16.2},
  {id:"c2", x:-16.0, y:16.2},
  {id:"c3", x:-14.0, y:16.2},
  {id:"c4", x:-12.0, y:16.2},
];

// 로봇 시작 자리 4곳 (6.2)
const HOME_PADS = [
  {id:"amr_1", label:"H1", x:0.0, y:0.0},
  {id:"amr_2", label:"H2", x:-6.0, y:0.5},
  {id:"amr_3", label:"H3", x:-19.28, y:-0.28},
  {id:"amr_4", label:"H4", x:-15.68, y:-0.28},
];

// 지금까지 실행으로 팔 동작을 확인한 칸 (7.3)
const VERIFIED_FACILITIES = new Set(["s1", "s2", "s4"]);
const VERIFIED_SLOTS = new Set(["Slot_4", "Slot_5", "Slot_6"]);
// 12-17: 팔 계획은 모든 선반(s1~s8)·모든 칸에 만들어져 있음 -> 칸을 확인/미확인으로 나누지 않고 전부 같은 빈 칸으로 보여 줌
const isVerifiedSlot = (fac, slot) => true;

const PHASE_KR = {
  idle: "대기",
  to_stocker: "집으러 이동",
  loading: "싣는 중",
  to_tool: "장비로 이동",
  arrived_loaded: "도착 · 적재 유지",
  unloading: "내리는 중",
  load_failed: "적재 실패",
  unload_failed: "하역 실패",
  blocked: "확인 필요",
};

function phaseLabelFor(dev, state) {
  if (!dev) return "대기";
  if (dev.fault) return "고장 시험 중";
  if (!dev.online) return "연결 대기";
  if (dev.phase === "to_tool" && dev.destination && state?.facilities?.[dev.destination]?.kind === "done_stocker") {
    return "완료 선반 이동";
  }
  return PHASE_KR[dev.phase] || dev.phase || "대기";
}

const PROCESS_KR = {
  available: "투입 가능",
  awaiting_intake: "인수 대기",
  processing: "가공 중",
  awaiting_pickup: "회수 대기",
  recovering: "회수 중",
  needs_confirmation: "상태 확인 필요",
  not_configured: "미연동",
};

const WAIT_KR = {
  stock_restore: "자동 배차 대기 · Isaac 재고 복원 확인이 필요합니다.",
  amr: "자동 배차 대기 · 이동·적재·하역이 준비된 AMR이 없습니다.",
  stock: "자동 배차 대기 · 픽업 가능한 확정 재고가 없습니다.",
  destination: "자동 배차 대기 · 투입 가능한 빈 장비 또는 완료 선반 칸이 없습니다.",
};

const AMR_COLORS = {
  amr_1: "#22d3ee",
  amr_2: "#38bdf8",
  amr_3: "#a78bfa",
  amr_4: "#34d399",
};

// 앱 상태
const app = {
  state: null,
  serverConnected: false,
  pending: false,
  controlRev: 0,
  demoMode: new URLSearchParams(location.search).get("demo") === "1",
  clickMode: "single", // "single" | "multi"
  selectedSlots: new Map(), // key "s1:Slot_4" -> {facility, port}
  batchRunning: false,
  tripPick: null, // {pod, fromFacility, fromPort}
  focusedAmr: null,
  alerts: [],
  seenEditIds: new Set(),
  launcherOnline: false,
  launcherUrl: `http://${location.hostname || "127.0.0.1"}:8001`,
  demoSim: null,
  trend: [],
  lastTrendTs: 0,
};

const $ = id => document.getElementById(id);

function svgEl(tag, attrs = {}, parent = null) {
  const el = document.createElementNS(SVG_NS, tag);
  for (const [k, v] of Object.entries(attrs)) el.setAttribute(k, String(v));
  if (parent) parent.appendChild(el);
  return el;
}

function nowTime() {
  return new Date().toTimeString().slice(0, 8);
}

function pushAlert(msg, level = "info") {
  if (!msg) return;
  const top = app.alerts[0];
  if (top && top.msg === msg && top.level === level) return;
  app.alerts.unshift({time: nowTime().slice(0, 5), msg, level});
  if (app.alerts.length > 30) app.alerts.length = 30;
  renderAlerts();
}

function renderAlerts() {
  const ul = $("alert-list");
  if (!app.alerts.length) {
    ul.innerHTML = `<li class="alert-item info"><span class="al-time">--:--</span><span class="al-msg">특이 사항 없음</span></li>`;
    return;
  }
  ul.innerHTML = app.alerts.map(a =>
    `<li class="alert-item ${a.level}"><span class="al-time">${a.time}</span><span class="al-msg">${escapeHtml(a.msg)}</span></li>`
  ).join("");
}

function escapeHtml(s) {
  return String(s).replace(/[&<>"']/g, c => ({ "&":"&amp;", "<":"&lt;", ">":"&gt;", '"':"&quot;", "'":"&#39;" }[c]));
}

/* ============================================================================
 * SVG 지도 정적 레이어 구축
 * ============================================================================ */
let layerRoutes, layerSlots, layerTools, layerAmrs, layerHomes;

function buildMapBase() {
  const svg = $("fab-svg");
  svg.replaceChildren();

  const defs = svgEl("defs", {}, svg);
  // 발광 필터
  const glow = svgEl("filter", {id:"glow-cyan", x:"-40%", y:"-40%", width:"180%", height:"180%"}, defs);
  svgEl("feGaussianBlur", {stdDeviation:"3.2", result:"b"}, glow);
  const merge = svgEl("feMerge", {}, glow);
  svgEl("feMergeNode", {in:"b"}, merge);
  svgEl("feMergeNode", {in:"SourceGraphic"}, merge);

  // 바닥 그리드
  const gGrid = svgEl("g", {class:"layer-grid"}, svg);
  svgEl("rect", {
    x: toX(-21), y: toY(18),
    width: 28 * MAP_SCALE, height: 20 * MAP_SCALE,
    fill: "#061122", stroke: "rgba(56,189,248,0.28)", "stroke-width": 1.2,
  }, gGrid);

  for (let x = -20; x <= 6; x += 2) {
    const sx = toX(x);
    svgEl("line", {x1:sx, y1:toY(18), x2:sx, y2:toY(-2), stroke:"rgba(56,189,248,0.07)", "stroke-width":1}, gGrid);
  }
  for (let y = 0; y <= 16; y += 2) {
    const sy = toY(y);
    svgEl("line", {x1:toX(-21), y1:sy, x2:toX(7), y2:sy, stroke:"rgba(56,189,248,0.07)", "stroke-width":1}, gGrid);
  }
  // 중앙 섹터 구분선 (x = -7)
  svgEl("line", {
    x1: toX(-7), y1: toY(18), x2: toX(-7), y2: toY(-2),
    stroke: "rgba(34,211,238,0.16)", "stroke-width": 1.2, "stroke-dasharray": "6 6",
  }, gGrid);

  // 섹터 워터마크
  const lblW = svgEl("text", {x:toX(-14.5), y:toY(1.2), fill:"rgba(56,189,248,0.18)", "font-size":13, "font-weight":700, "text-anchor":"middle", "letter-spacing":"0.14em"}, gGrid);
  lblW.textContent = "WEST SECTOR · 완료 선반 · 장비";
  const lblE = svgEl("text", {x:toX(0), y:toY(1.2), fill:"rgba(56,189,248,0.18)", "font-size":13, "font-weight":700, "text-anchor":"middle", "letter-spacing":"0.14em"}, gGrid);
  lblE.textContent = "EAST SECTOR · 미완 선반 · 장비";

  // 벽 및 기둥
  const gWalls = svgEl("g", {class:"layer-walls"}, svg);
  for (const b of WALL_BOXES) {
    const x = toX(b.min[0]), y = toY(b.max[1]);
    const w = Math.max(2, (b.max[0] - b.min[0]) * MAP_SCALE);
    const h = Math.max(2, (b.max[1] - b.min[1]) * MAP_SCALE);
    svgEl("rect", {
      x, y, width:w, height:h,
      fill: b.name.startsWith("Door") ? "#38bdf8" : "#152b48",
      stroke: "rgba(56,189,248,0.45)", "stroke-width": 0.8,
    }, gWalls);
  }
  const doorTxt = svgEl("text", {x:toX(-7), y:toY(-2) + 14, fill:"#60a5fa", "font-size":10, "text-anchor":"middle"}, gWalls);
  doorTxt.textContent = "출입구";

  // 무선 충전 구역 (c1~c4)
  const gChargers = svgEl("g", {class:"layer-chargers"}, svg);
  for (const c of CHARGER_PADS) {
    const cx = toX(c.x), cy = toY(c.y);
    svgEl("rect", {
      x: cx - 18, y: cy - 18, width: 36, height: 36, rx: 5,
      fill: "rgba(15, 34, 58, 0.85)", stroke: "rgba(56, 189, 248, 0.35)", "stroke-dasharray": "3 2",
    }, gChargers);
    const t = svgEl("text", {x:cx, y:cy + 4, fill:"#7f9ec2", "font-size":11, "font-weight":700, "text-anchor":"middle"}, gChargers);
    t.textContent = c.id;
  }

  // 동적 레이어들 (순서: 시작자리 -> 이동경로 -> 장비 -> 선반슬롯 -> 로봇)
  layerHomes = svgEl("g", {class:"layer-homes"}, svg);
  layerRoutes = svgEl("g", {class:"layer-routes"}, svg);
  layerTools = svgEl("g", {class:"layer-tools"}, svg);
  layerSlots = svgEl("g", {class:"layer-slots"}, svg);
  layerAmrs = svgEl("g", {class:"layer-amrs"}, svg);

  // 좌표 hover 표시
  svg.addEventListener("mousemove", e => {
    const pt = svg.createSVGPoint();
    pt.x = e.clientX; pt.y = e.clientY;
    const local = pt.matrixTransform(svg.getScreenCTM().inverse());
    const [wx, wy] = toWorld(local.x, local.y);
    $("coord-readout").textContent = `X ${wx.toFixed(2)} · Y ${wy.toFixed(2)} m`;
  });
  svg.addEventListener("click", e => {
    if (e.target === svg || e.target.closest(".layer-grid")) closePopover();
  });
}

/* ============================================================================
 * 동적 지도 렌더링
 * ============================================================================ */
function getDockCoords(state) {
  const map = {};
  for (const [fid, fac] of Object.entries(state?.facilities || {})) {
    for (const st of fac.stops || []) {
      if (st.station_id && Array.isArray(st.dock)) {
        map[st.station_id] = [st.dock[0], st.dock[1]];
      }
    }
  }
  return map;
}

function getCarriedPods(dev) {
  const list = Array.isArray(dev?.carrying) ? [...dev.carrying] : [];
  if (dev?.pod && ["to_tool", "arrived_loaded", "unloading"].includes(dev.phase) && !list.includes(dev.pod)) {
    list.unshift(dev.pod);
  }
  return list;
}

function getPodStage(podId, state) {
  const slot = state?.pod_slots?.[podId];
  if (!slot) return "raw";
  const facId = slot.facility;
  const fs = state?.facility_status?.[facId];
  if (fs?.kind === "done_stocker") return "done";
  if (fs?.kind === "process_tool") {
    if (fs.process_status === "awaiting_pickup" || fs.process_status === "recovering") return "done";
    const outPort = state?.facilities?.[facId]?.process_ports?.output;
    if (outPort && slot.port === outPort) return "done";
  }
  // AMR에 실려 있는 경우: 목적지가 d1~d5면 완성 Pod
  const dev = state?.devices?.[facId];
  if (dev && dev.destination && state?.facilities?.[dev.destination]?.kind === "done_stocker") {
    return "done";
  }
  return "raw";
}

function renderMap(state) {
  renderHomePads(state);
  renderTools(state);
  renderShelves(state);
  renderRoutes(state);
  renderAmrs(state);
}

function renderHomePads(state) {
  layerHomes.replaceChildren();
  const wantAmrs = Number($("cfg-amrs").value) || 4;
  const activeCount = Object.keys(state?.devices || {}).length;

  HOME_PADS.forEach((pad, idx) => {
    const num = idx + 1;
    const enabled = num <= wantAmrs;
    const g = svgEl("g", {class:"svg-home-pad"}, layerHomes);
    const cx = toX(pad.x), cy = toY(pad.y);
    svgEl("circle", {
      cx, cy, r: 15,
      fill: enabled ? "rgba(34,211,238,0.12)" : "rgba(15,23,42,0.5)",
      stroke: enabled ? "rgba(34,211,238,0.65)" : "rgba(100,116,139,0.4)",
      "stroke-width": enabled ? 1.5 : 1,
      "stroke-dasharray": enabled ? "" : "3 3",
    }, g);
    const t = svgEl("text", {
      x: cx, y: cy + 4, "text-anchor": "middle",
      "font-size": 10, "font-weight": 700,
      fill: enabled ? "#67e8f9" : "#64748b",
    }, g);
    t.textContent = pad.label;

    g.addEventListener("click", e => {
      e.stopPropagation();
      $("cfg-amrs").value = String(num);
      renderHomePads(state);
      const runningNote = activeCount ? ` (실행 중 대수 변경은 정지 후 [시작]을 눌러야 적용됩니다)` : "";
      pushAlert(`로봇 대수 설정을 ${num}대로 변경했습니다.${runningNote}`, "info");
    });
  });
}

function renderTools(state) {
  layerTools.replaceChildren();
  const validTripDests = app.tripPick ? computeValidDestinations(app.tripPick.pod, state) : new Set();

  for (const [tid, gdef] of Object.entries(TOOL_GEOM)) {
    const fs = state?.facility_status?.[tid];
    const pStatus = fs?.process_status || "available";
    const isTarget = validTripDests.has(tid);

    const g = svgEl("g", {class: `svg-tool${isTarget ? " trip-target" : ""}`}, layerTools);
    const x = toX(gdef.min[0]), y = toY(gdef.max[1]);
    const w = (gdef.max[0] - gdef.min[0]) * MAP_SCALE;
    const h = (gdef.max[1] - gdef.min[1]) * MAP_SCALE;

    let fill = "#0c223f";
    let stroke = "rgba(56,189,248,0.55)";
    if (pStatus === "processing") { fill = "#0e3152"; stroke = "#22d3ee"; }
    else if (pStatus === "awaiting_pickup") { fill = "#0d332a"; stroke = "#22c55e"; }
    else if (pStatus === "awaiting_intake") { fill = "#33240d"; stroke = "#f59e0b"; }
    else if (fs?.reserved_by) { fill = "#122b4a"; stroke = "#38bdf8"; }

    svgEl("rect", {
      class: "tool-body",
      x, y, width: w, height: h, rx: 6,
      fill, stroke, "stroke-width": 1.6,
    }, g);

    // 장비 이름 + 서브라벨
    const cx = x + w / 2, cy = y + h / 2;
    const tName = svgEl("text", {
      x: cx, y: cy - 3, "text-anchor": "middle",
      fill: "#f0f9ff", "font-size": 12.5, "font-weight": 800,
    }, g);
    tName.textContent = tid;

    const tSub = svgEl("text", {
      x: cx, y: cy + 12, "text-anchor": "middle",
      fill: pStatus === "awaiting_pickup" ? "#86efac" : pStatus === "processing" ? "#67e8f9" : "#7f9ec2",
      "font-size": 9.5, "font-weight": 600,
    }, g);
    tSub.textContent = fs ? (PROCESS_KR[pStatus] || gdef.sub) : gdef.sub;

    // 투입/배출 포트 점 표시 + Pod 표시
    const pods = fs?.pods || {};
    const pp = state?.facilities?.[tid]?.process_ports || {input: tid === "tool5" ? "IO1" : "LP1", output: tid === "tool5" ? "IO0" : "LP0"};
    const inPod = Object.entries(pods).find(([, p]) => p === pp.input)?.[0];
    const outPod = Object.entries(pods).find(([, p]) => p === pp.output)?.[0];

    const ix = toX(gdef.inPort[0]), iy = toY(gdef.inPort[1]);
    svgEl("rect", {
      x: ix - 6, y: iy - 6, width: 12, height: 12, rx: 2,
      fill: inPod ? "#f59e0b" : "rgba(245,158,11,0.18)",
      stroke: "#f59e0b", "stroke-width": 1.2,
    }, g);

    const ox = toX(gdef.outPort[0]), oy = toY(gdef.outPort[1]);
    svgEl("rect", {
      x: ox - 6, y: oy - 6, width: 12, height: 12, rx: 2,
      fill: outPod ? "#22c55e" : "rgba(34,197,94,0.18)",
      stroke: "#22c55e", "stroke-width": 1.2,
    }, g);

    // 가공 중인 Pod 뱃지
    if (pStatus === "processing" && fs?.process?.pod) {
      svgEl("circle", {cx: x + w - 10, cy: y + 10, r: 4.5, fill: "#22d3ee", filter: "url(#glow-cyan)"}, g);
    }

    g.addEventListener("click", e => {
      e.stopPropagation();
      if (app.tripPick && isTarget) {
        executeManualTrip(app.tripPick.pod, tid);
        return;
      }
      openToolPopover(tid, e);
    });
  }
}

function renderShelves(state) {
  layerSlots.replaceChildren();
  const validTripDests = app.tripPick ? computeValidDestinations(app.tripPick.pod, state) : new Set();

  for (const [sid, sdef] of Object.entries(SHELF_GEOM)) {
    const fs = state?.facility_status?.[sid];
    const isDone = sdef.kind === "done_stocker";
    const isTarget = validTripDests.has(sid);
    const podsByPort = {};
    for (const [pod, port] of Object.entries(fs?.pods || {})) podsByPort[port] = pod;
    const addable = new Set(fs?.stock_add_ports || []);

    const g = svgEl("g", {class: "svg-shelf"}, layerSlots);
    const bx = toX(sdef.min[0]), by = toY(sdef.max[1]);
    const bw = (sdef.max[0] - sdef.min[0]) * MAP_SCALE;
    const bh = (sdef.max[1] - sdef.min[1]) * MAP_SCALE;

    // 선반 본체 (클릭하면 선반 빠른 Pod 추가 팝업)
    const bodyRect = svgEl("rect", {
      class: isDone ? "" : "svg-shelf-hit",
      x: bx, y: by, width: bw, height: bh, rx: 3,
      fill: isDone ? "rgba(22, 101, 52, 0.35)" : "rgba(180, 83, 9, 0.28)",
      stroke: isTarget ? "#fbbf24" : fs?.reserved_by ? "#38bdf8" : (isDone ? "rgba(34,197,94,0.65)" : "rgba(245,158,11,0.65)"),
      "stroke-width": isTarget ? 2.4 : 1.3,
    }, g);

    // 선반 이름표
    let lx, ly, anchor = "middle";
    if (sdef.dir === "N") { lx = bx + bw / 2; ly = by - 5; }
    else if (sdef.dir === "E") { lx = bx - 44; ly = by + bh / 2 + 4; anchor = "end"; }
    else { lx = bx + bw + 44; ly = by + bh / 2 + 4; anchor = "start"; }

    const lbl = svgEl("text", {
      class: isDone ? "" : "svg-shelf-hit",
      x: lx, y: ly, "text-anchor": anchor,
      fill: isDone ? "#86efac" : "#fcd34d",
      "font-size": 11.5, "font-weight": 800,
    }, g);
    lbl.textContent = sdef.dir === "N" && fs?.reserved_by
      ? `${sid} · ${fs.reserved_by.replace("amr_", "A")}`
      : sid;

    if (!isDone) {
      const openQuick = e => {
        e.stopPropagation();
        openShelfPopover(sid, e);
      };
      bodyRect.addEventListener("click", openQuick);
      lbl.addEventListener("click", openQuick);
    }

    if (fs?.reserved_by && sdef.dir !== "N") {
      const rlbl = svgEl("text", {
        x: lx, y: ly + 11, "text-anchor": anchor,
        fill: "#38bdf8", "font-size": 8.5, "font-weight": 700,
      }, g);
      rlbl.textContent = `예약:${fs.reserved_by.replace("amr_", "A")}`;
    }

    // 4열 × 2단 인터랙티브 슬롯 그리드 (C0..C3, 상단 Slot_4..7 / 하단 Slot_0..3)
    const sz = 13.5, gap = 2;
    for (let col = 0; col < 4; col++) {
      for (let tier = 0; tier < 2; tier++) {
        // tier 0: Slot_4..7 (확인된 상단 칸을 안쪽에 배치해 클릭하기 쉽게), tier 1: Slot_0..3
        const slotName = `Slot_${tier === 0 ? col + 4 : col}`;
        const podId = podsByPort[slotName] || null;
        const verified = !isDone && isVerifiedSlot(sid, slotName);
        const key = `${sid}:${slotName}`;
        const selected = app.selectedSlots.has(key);

        let sx, sy;
        if (sdef.dir === "N") {
          sx = bx + col * (sz + gap) + 1;
          sy = by + bh + 3 + tier * (sz + gap);
        } else if (sdef.dir === "E") {
          sx = bx - (tier + 1) * (sz + gap) - 3;
          sy = by + col * (sz + gap) + 1;
        } else {
          sx = bx + bw + 3 + tier * (sz + gap);
          sy = by + (3 - col) * (sz + gap) + 1;
        }

        let fill, stroke;
        if (podId) {
          fill = isDone ? "#22c55e" : "#f59e0b";
          stroke = isDone ? "#bbf7d0" : "#fef3c7";
        } else if (selected) {
          fill = "rgba(34, 211, 238, 0.45)";
          stroke = "#22d3ee";
        } else if (verified) {
          fill = "rgba(34, 211, 238, 0.14)";
          stroke = "rgba(34, 211, 238, 0.72)";
        } else {
          fill = "rgba(15, 29, 52, 0.85)";
          stroke = "rgba(100, 116, 139, 0.48)";
        }

        const rect = svgEl("rect", {
          class: `svg-slot${selected ? " selected" : ""}`,
          x: sx, y: sy, width: sz, height: sz, rx: 2.5,
          fill, stroke,
          "stroke-width": podId ? 1.2 : (verified ? 1.2 : 0.9),
          "stroke-dasharray": !podId && !verified && !selected ? "2 1.5" : "",
        }, g);

        const title = svgEl("title", {}, rect);
        title.textContent = `${sid} ${slotName}` +
          (podId ? ` · ${podId}` : " (빈 칸)") +
          (!isDone && fs && !addable.has(slotName) && !podId ? " · 현재 추가 불가" : "");

        // 확인된 빈 칸에 작은 시안 점
        if (!podId && verified && !selected) {
          svgEl("circle", {
            cx: sx + sz / 2, cy: sy + sz / 2, r: 1.8,
            fill: "#22d3ee", "pointer-events": "none",
          }, g);
        }

        // Pod가 있으면 끝 두 자리 숫자 표시
        if (podId) {
          const pt = svgEl("text", {
            x: sx + sz / 2, y: sy + sz - 3, "text-anchor": "middle",
            fill: "#04101f", "font-size": 8, "font-weight": 900, "pointer-events": "none",
          }, g);
          pt.textContent = podId.replace(/\D/g, "").slice(-2) || "P";
        }

        rect.addEventListener("click", e => {
          e.stopPropagation();
          if (app.tripPick && isTarget) {
            executeManualTrip(app.tripPick.pod, sid, slotName);
            return;
          }
          onSlotClick(sid, slotName, podId, isDone, e);
        });
      }
    }
  }
}

function renderRoutes(state) {
  layerRoutes.replaceChildren();
  const docks = getDockCoords(state);
  const poses = state?.nav_pose || {};

  for (const [id, dev] of Object.entries(state?.devices || {})) {
    const pose = poses[id];
    const target = docks[dev.station] || (dev.destination && TOOL_GEOM[dev.destination]?.dock);
    if (!pose || !target || !dev.job_id || dev.phase === "idle") continue;

    const x1 = toX(pose[0]), y1 = toY(pose[1]);
    const x2 = toX(target[0]), y2 = toY(target[1]);
    const dx = x2 - x1, dy = y2 - y1;
    const len = Math.hypot(dx, dy);
    if (len < 12) continue;

    const color = dev.fault ? "#ef4444" : (AMR_COLORS[id] || "#22d3ee");

    // 목적지 방향 지시선 (직선 경로가 아닌 목적지 방향 벡터임을 명확히 표현)
    svgEl("line", {
      x1, y1, x2, y2,
      stroke: color, "stroke-width": 1.4, "stroke-opacity": 0.38,
      "stroke-dasharray": "4 6",
    }, layerRoutes);

    // 로봇 앞쪽 방향 화살표 (벡터 방향 강조)
    const ux = dx / len, uy = dy / len;
    const tipDist = Math.min(44, len * 0.45);
    const tx = x1 + ux * tipDist, ty = y1 + uy * tipDist;
    const bx = tx - ux * 8, by = ty - uy * 8;
    const px = -uy * 4.2, py = ux * 4.2;
    svgEl("polygon", {
      points: `${tx.toFixed(1)},${ty.toFixed(1)} ${(bx + px).toFixed(1)},${(by + py).toFixed(1)} ${(bx - px).toFixed(1)},${(by - py).toFixed(1)}`,
      fill: color, "fill-opacity": 0.85,
    }, layerRoutes);

    // 목적지 도크 비콘 링
    svgEl("circle", {
      cx: x2, cy: y2, r: 7,
      fill: "none", stroke: color, "stroke-width": 1.4, "stroke-opacity": 0.72,
    }, layerRoutes);
    svgEl("circle", {cx: x2, cy: y2, r: 2.8, fill: color, "fill-opacity": 0.9}, layerRoutes);
  }
}

// ---- 로봇 움직임 부드럽게 (12-17) ----------------------------------------------------------
// 관제의 로봇 위치는 1.5~2초에 한 번 바뀐다(Isaac 쪽 예상 시간 계산 주기). 그대로 그리면 2초마다 뚝뚝 건너뜀
// -> 위치가 바뀔 때마다 '직전 간격'만큼의 시간에 걸쳐 이전 위치에서 새 위치로 매 화면 프레임 이어서 그림
const amrMotion = {};      // id -> {x,y,deg(지금 화면), fx,fy,fdeg(출발), tx,ty,tdeg(목표), t0, dur, last, g, body}
function amrTarget(id, x, y, deg) {
  const now = performance.now();
  let m = amrMotion[id];
  if (!m) {
    m = amrMotion[id] = {x, y, deg, fx: x, fy: y, fdeg: deg, tx: x, ty: y, tdeg: deg, t0: now, dur: 1, last: now};
  } else if (Math.abs(m.tx - x) > 0.05 || Math.abs(m.ty - y) > 0.05 || Math.abs(m.tdeg - deg) > 0.05) {
    const jump = Math.hypot(x - m.x, y - m.y) > 400;             // 다시 시작 등으로 멀리 옮겨졌으면 바로 옮김
    m.fx = jump ? x : m.x; m.fy = jump ? y : m.y; m.fdeg = jump ? deg : m.deg;
    m.tx = x; m.ty = y; m.tdeg = deg;
    m.dur = Math.max(300, Math.min(3000, now - m.last));
    m.last = now; m.t0 = now;
  }
  return m;
}
function amrAnimate() {
  const now = performance.now();
  for (const m of Object.values(amrMotion)) {
    const k = Math.min(1, (now - m.t0) / m.dur);
    m.x = m.fx + (m.tx - m.fx) * k;
    m.y = m.fy + (m.ty - m.fy) * k;
    const dd = ((m.tdeg - m.fdeg + 540) % 360) - 180;            // 가까운 쪽으로 회전
    m.deg = m.fdeg + dd * k;
    if (m.g && m.g.isConnected) m.g.setAttribute("transform", `translate(${m.x.toFixed(1)}, ${m.y.toFixed(1)})`);
    if (m.body && m.body.isConnected) m.body.setAttribute("transform", `rotate(${m.deg.toFixed(1)})`);
  }
  requestAnimationFrame(amrAnimate);
}
requestAnimationFrame(amrAnimate);

function renderAmrs(state) {
  layerAmrs.replaceChildren();
  for (const id of Object.keys(amrMotion)) if (!(state?.devices || {})[id]) delete amrMotion[id];
  const poses = state?.nav_pose || {};
  const cap = state?.amr_capacity || 2;

  Object.entries(state?.devices || {}).forEach(([id, dev], idx) => {
    const fallback = HOME_PADS[idx] || {x: 0, y: 0};
    const pose = poses[id] || [fallback.x, fallback.y, Math.PI / 2];
    const cx = toX(pose[0]), cy = toY(pose[1]);
    const deg = -(pose[2] || 0) * 180 / Math.PI;
    const color = dev.fault ? "#ef4444" : (!dev.online ? "#64748b" : (AMR_COLORS[id] || "#22d3ee"));
    const focused = app.focusedAmr === id;

    const mo = amrTarget(id, cx, cy, deg);
    const g = svgEl("g", {
      class: "svg-amr",
      style: "transition:none",
      transform: `translate(${mo.x.toFixed(1)}, ${mo.y.toFixed(1)})`,
    }, layerAmrs);
    mo.g = g;

    // 포커스 / 활성 헤일로
    if (dev.enabled || focused || dev.fault) {
      svgEl("circle", {
        cx: 0, cy: 0, r: focused ? 25 : 21,
        fill: "none", stroke: color,
        "stroke-width": focused ? 2.2 : 1.2,
        "stroke-opacity": focused ? 0.95 : 0.42,
        filter: "url(#glow-cyan)",
      }, g);
    }

    // 회전하는 로봇 본체 + 방향 화살표
    const body = svgEl("g", {transform: `rotate(${mo.deg.toFixed(1)})`}, g);
    mo.body = body;
    svgEl("rect", {
      x: -14, y: -11, width: 28, height: 22, rx: 5,
      fill: "#0b1e38", stroke: color, "stroke-width": 2,
    }, body);
    // 앞 방향 삼각형
    svgEl("polygon", {
      points: "12,-6 21,0 12,6",
      fill: color,
    }, body);

    // 로봇 번호
    const num = id.replace(/^amr_/, "");
    const t = svgEl("text", {
      x: 0, y: 4, "text-anchor": "middle",
      fill: "#f0f9ff", "font-size": 10.5, "font-weight": 900,
    }, g);
    t.textContent = "A" + num;

    // 로봇 옆에 싣고 있는 Pod 표시 (칸 수만큼 작은 네모)
    const carrying = getCarriedPods(dev);
    const sq = 9, sqGap = 2;
    const totalW = cap * sq + (cap - 1) * sqGap;
    for (let i = 0; i < cap; i++) {
      const pId = carrying[i];
      const stage = pId ? getPodStage(pId, state) : null;
      svgEl("rect", {
        x: -totalW / 2 + i * (sq + sqGap),
        y: -25,
        width: sq, height: sq, rx: 2,
        fill: pId ? (stage === "done" ? "#22c55e" : "#f59e0b") : "rgba(9, 20, 38, 0.85)",
        stroke: pId ? "#ffffff" : "rgba(127, 158, 194, 0.55)",
        "stroke-width": pId ? 1 : 0.9,
      }, g);
    }

    g.addEventListener("click", e => {
      e.stopPropagation();
      app.focusedAmr = id;
      renderAmrCards(state);
      openAmrPopover(id, e);
    });
  });
}

/* ============================================================================
 * 지도 인터랙션 (슬롯 클릭 / 팝오버 / 일괄 추가 / 수동 운반)
 * ============================================================================ */
function positionPopover(e) {
  const stage = $("map-stage");
  const rect = stage.getBoundingClientRect();
  const pop = $("map-popover");
  pop.hidden = false;
  let left = e.clientX - rect.left + 14;
  let top = e.clientY - rect.top - 10;
  const pw = pop.offsetWidth || 240;
  const ph = pop.offsetHeight || 160;
  if (left + pw > rect.width - 8) left = Math.max(8, e.clientX - rect.left - pw - 14);
  if (top + ph > rect.height - 8) top = Math.max(8, rect.height - ph - 8);
  pop.style.left = left + "px";
  pop.style.top = Math.max(8, top) + "px";
}

function closePopover() {
  $("map-popover").hidden = true;
}

function nextPodName(usedSet) {
  let n = 1;
  while (usedSet.has(`pod_${String(n).padStart(2, "0")}`)) n++;
  return `pod_${String(n).padStart(2, "0")}`;
}

function onSlotClick(facility, port, podId, isDone, e) {
  // 다중 선택 모드이거나 Shift+클릭이고 빈 미완 선반 칸이면 즉시 담기 토글
  if (!podId && !isDone && (app.clickMode === "multi" || e.shiftKey)) {
    toggleBatchSlot(facility, port);
    return;
  }

  const fs = app.state?.facility_status?.[facility];
  const verified = isVerifiedSlot(facility, port);
  const popTitle = $("pop-title");
  const popBody = $("pop-body");

  if (podId) {
    const stage = getPodStage(podId, app.state);
    const canRemove = (fs?.stock_remove_pods || []).includes(podId);
    const canPickup = (fs?.pickup_pods || []).includes(podId);

    popTitle.textContent = `${podId} · ${facility}/${port}`;
    popBody.innerHTML = `
      <div class="pop-meta">
        상태: <b>${stage === "done" ? "완성 Pod (초록)" : "미완 Pod (주황)"}</b><br>
        위치: <b>${facility} / ${port}</b>
      </div>
      <div class="pop-row">
        <button type="button" class="btn btn-sm btn-cyan" id="pop-trip" ${canPickup ? "" : "disabled"}>수동 운반 지시</button>
        <button type="button" class="btn btn-sm btn-danger-outline" id="pop-remove" ${canRemove || app.demoMode ? "" : "disabled"}>Pod 빼기</button>
      </div>
      ${!canRemove && !app.demoMode ? `<div class="pop-warn">예약 중이거나 재고 편집이 잠긴 선반에서는 뺄 수 없습니다.</div>` : ""}
    `;
    positionPopover(e);

    $("pop-trip").onclick = () => {
      closePopover();
      startTripPick(podId, facility, port);
    };
    $("pop-remove").onclick = async () => {
      closePopover();
      await sendStockEdit("remove", podId, facility, port);
    };
    return;
  }

  // 빈 칸 클릭
  if (isDone) {
    popTitle.textContent = `${facility} / ${port} (완료 선반)`;
    popBody.innerHTML = `<div class="pop-meta">완료 선반 빈 칸입니다. 장비에서 완료된 Pod가 자동으로 입고됩니다.</div>`;
    positionPopover(e);
    return;
  }

  const used = new Set(Object.keys(app.state?.pods || {}));
  const autoName = nextPodName(used);
  const canAdd = app.demoMode || (app.state?.stock_edit_online && (fs?.stock_add_ports || []).includes(port));
  let blockReason = "";
  if (!app.demoMode) {
    if (!app.state?.stock_edit_online) blockReason = "Isaac 재고 편집이 연결되기 전에는 추가할 수 없습니다.";
    else if (fs?.stock_edit_pending) blockReason = "이 선반에 처리 대기 중인 재고 변경이 있습니다. 확인 후 다시 시도하세요.";
    else if (fs?.reserved_by) blockReason = `운반 작업(${fs.reserved_by})이 예약한 선반은 편집할 수 없습니다. 라인 일시정지 후 시도하세요.`;
    else if (!(fs?.stock_add_ports || []).includes(port)) blockReason = "현재 이 칸에는 Pod를 추가할 수 없습니다.";
  }

  popTitle.textContent = `${facility} / ${port} (빈 칸)`;
  popBody.innerHTML = `
    <div class="pop-meta">
      
      자동 부여 이름: <b>${autoName}</b>
    </div>
    ${blockReason ? `<div class="pop-warn">${escapeHtml(blockReason)}</div>` : ""}
    <div class="pop-row">
      <button type="button" class="btn btn-sm btn-cyan" id="pop-add-one" ${canAdd ? "" : "disabled"}>바로 Pod 추가</button>
      <button type="button" class="btn btn-sm btn-ghost" id="pop-add-batch">일괄 목록에 담기</button>
    </div>
    <div class="pop-row">
      <button type="button" class="btn btn-xs btn-ghost" id="pop-shelf-2">${facility} 빈 칸 2개 담기</button>
      <button type="button" class="btn btn-xs btn-ghost" id="pop-shelf-3">${facility} 빈 칸 3개 담기</button>
    </div>
  `;
  positionPopover(e);

  $("pop-add-one").onclick = async () => {
    closePopover();
    await sendStockEdit("add", autoName, facility, port);
  };
  $("pop-add-batch").onclick = () => {
    toggleBatchSlot(facility, port, true);
    closePopover();
  };
  $("pop-shelf-2").onclick = () => { pickShelfEmptySlots(facility, 2); closePopover(); };
  $("pop-shelf-3").onclick = () => { pickShelfEmptySlots(facility, 3); closePopover(); };
}

function openShelfPopover(sid, e) {
  const fs = app.state?.facility_status?.[sid];
  const occupied = new Set(Object.values(fs?.pods || {}));
  const addable = fs?.stock_add_ports || [];
  const priority = ["Slot_4", "Slot_5", "Slot_6", "Slot_7", "Slot_0", "Slot_1", "Slot_2", "Slot_3"];
  const nextPort = app.demoMode
    ? priority.find(p => !occupied.has(p))
    : (priority.find(p => addable.includes(p)) || addable[0]);
  const used = new Set(Object.keys(app.state?.pods || {}));
  const autoName = nextPodName(used);
  const canAdd = Boolean(nextPort) && (app.demoMode || Boolean(app.state?.stock_edit_online));

  let blockReason = "";
  if (!app.demoMode) {
    if (!app.state?.stock_edit_online) blockReason = "Isaac 재고 편집이 연결되기 전에는 추가할 수 없습니다.";
    else if (fs?.stock_edit_pending) blockReason = "이 선반에 처리 대기 중인 재고 변경이 있습니다.";
    else if (fs?.reserved_by) blockReason = `운반 작업(${fs.reserved_by})이 예약 중입니다. 일시정지 또는 일괄 추가를 사용하세요.`;
    else if (!nextPort) blockReason = "추가 가능한 빈 칸이 없습니다.";
  }

  $("pop-title").textContent = `미완 선반 ${sid} 빠른 추가`;
  $("pop-body").innerHTML = `
    <div class="pop-meta">
      현재 적재: <b>${Object.keys(fs?.pods || {}).length} / 8칸</b><br>
      추천 빈 칸: <b>${nextPort || "없음"}</b> (${autoName})
    </div>
    ${blockReason ? `<div class="pop-warn">${escapeHtml(blockReason)}</div>` : ""}
    <div class="pop-row">
      <button type="button" class="btn btn-sm btn-cyan" id="pop-sh-add1" ${canAdd ? "" : "disabled"}>+1개 바로 추가</button>
      <button type="button" class="btn btn-sm btn-ghost" id="pop-sh-q2">2개 담기</button>
      <button type="button" class="btn btn-sm btn-ghost" id="pop-sh-q3">3개 담기</button>
    </div>
  `;
  positionPopover(e);

  $("pop-sh-add1").onclick = async () => {
    closePopover();
    if (nextPort) await sendStockEdit("add", autoName, sid, nextPort);
  };
  $("pop-sh-q2").onclick = () => { pickShelfEmptySlots(sid, 2); closePopover(); };
  $("pop-sh-q3").onclick = () => { pickShelfEmptySlots(sid, 3); closePopover(); };
}

function openToolPopover(tid, e) {
  const fs = app.state?.facility_status?.[tid];
  const pods = Object.entries(fs?.pods || {});
  const pStatus = fs?.process_status || "available";
  const regPorts = fs?.register_ports || [];
  const autoName = nextPodName(new Set(Object.keys(app.state?.pods || {})));

  $("pop-title").textContent = `공정 장비 ${tid} (${TOOL_GEOM[tid].sub})`;
  $("pop-body").innerHTML = `
    <div class="pop-meta">
      상태: <b>${PROCESS_KR[pStatus] || pStatus}</b><br>
      예약/도킹: <b>${[fs?.reserved_by && "예약 " + fs.reserved_by, fs?.docked_by && "도킹 " + fs.docked_by].filter(Boolean).join(" · ") || "없음"}</b><br>
      보유 Pod: <b>${pods.length ? pods.map(([p, port]) => `${p}(${port})`).join(", ") : "없음"}</b>
    </div>
    ${regPorts.length ? `<div class="pop-row">${regPorts.map(port =>
      `<button type="button" class="btn btn-xs btn-cyan pop-tool-reg" data-port="${port}">${port}에 Pod 등록 (${autoName})</button>`
    ).join("")}</div>` : ""}
    ${pods.length ? `<div class="pop-row">${pods.map(([p, port]) =>
      `<button type="button" class="btn btn-xs btn-ghost pop-tool-trip" data-pod="${p}" data-port="${port}">${p} 수동 회수 지시</button>`
    ).join("")}</div>` : ""}
  `;
  positionPopover(e);

  for (const btn of $("pop-body").querySelectorAll(".pop-tool-reg")) {
    btn.onclick = async () => {
      const port = btn.dataset.port;
      closePopover();
      if (app.demoMode) {
        demoAddPod(autoName, tid, port);
        renderAll(app.state);
        return;
      }
      await mutateControl("/api/control/fleet/pods", "POST",
        {pod: autoName, facility: tid, port},
        `장비 Pod 등록: ${autoName} (${tid}/${port})`);
    };
  }
  for (const btn of $("pop-body").querySelectorAll(".pop-tool-trip")) {
    btn.onclick = () => {
      closePopover();
      startTripPick(btn.dataset.pod, tid, btn.dataset.port);
    };
  }
}

function openAmrPopover(id, e) {
  const dev = app.state?.devices?.[id];
  if (!dev) return;
  const pose = app.state?.nav_pose?.[id];
  const carrying = (dev.carrying || []).join(", ") || (dev.pod || "없음");
  $("pop-title").textContent = `FABMOVER ${id.replace("amr_", "")} (${id})`;
  $("pop-body").innerHTML = `
    <div class="pop-meta">
      단계: <b>${escapeHtml(phaseLabelFor(dev, app.state))}</b><br>
      적재 Pod: <b>${escapeHtml(carrying)}</b><br>
      경로: <b>${dev.job_id ? `${dev.source || "—"} → ${dev.destination || "—"}` : "대기 중"}</b><br>
      좌표: <b>${pose ? `X ${pose[0].toFixed(2)}, Y ${pose[1].toFixed(2)} m` : "—"}</b>
    </div>
    <div class="pop-row">
      <button type="button" class="btn btn-sm ${dev.fault ? "btn-cyan" : "btn-danger-outline"}" id="pop-fault">
        ${dev.fault ? "고장 해제" : "고장 시험 주입"}
      </button>
    </div>
  `;
  positionPopover(e);
  $("pop-fault").onclick = async () => {
    closePopover();
    await toggleDeviceFault(id, !dev.fault);
  };
}

/* ── 일괄 추가 큐 관리 ── */
function toggleBatchSlot(facility, port, forceAdd = false) {
  const key = `${facility}:${port}`;
  if (!forceAdd && app.selectedSlots.has(key)) app.selectedSlots.delete(key);
  else app.selectedSlots.set(key, {facility, port});
  renderBatchPanel();
  if (app.state) renderShelves(app.state);
}

function pickShelfEmptySlots(facility, count) {
  const fs = app.state?.facility_status?.[facility];
  const occupied = new Set(Object.values(fs?.pods || {}));
  const priority = ["Slot_4", "Slot_5", "Slot_6", "Slot_7", "Slot_0", "Slot_1", "Slot_2", "Slot_3"];
  let added = 0;
  for (const port of priority) {
    if (added >= count) break;
    if (occupied.has(port)) continue;
    app.selectedSlots.set(`${facility}:${port}`, {facility, port});
    added++;
  }
  renderBatchPanel();
  if (app.state) renderShelves(app.state);
}

function renderBatchPanel() {
  const list = [...app.selectedSlots.values()];
  $("batch-count").textContent = `${list.length}칸 선택`;
  const box = $("batch-chips");
  if (!list.length) {
    box.innerHTML = `<span class="empty-hint">지도에서 빈 칸을 클릭해 담아 보세요</span>`;
  } else {
    box.innerHTML = list.map(({facility, port}) => {
      const ver = isVerifiedSlot(facility, port);
      return `<span class="slot-chip ${ver ? "" : "unverified"}" title="빈 칸">
        ${facility}/${port}
        <button type="button" data-key="${facility}:${port}" aria-label="제거">✕</button>
      </span>`;
    }).join("");
    for (const btn of box.querySelectorAll("button")) {
      btn.onclick = () => {
        app.selectedSlots.delete(btn.dataset.key);
        renderBatchPanel();
        if (app.state) renderShelves(app.state);
      };
    }
  }
  const canRun = list.length > 0 && !app.batchRunning && (app.demoMode || (app.serverConnected && app.state?.stock_edit_online));
  $("btn-batch-run").disabled = !canRun;
}

// 7.2 규칙 처리: 일괄 추가 중 일시정지 -> 차례로 1개씩 보내고 Isaac 확인 대기 -> 완료 후 재개
async function runBatchAdd() {
  const queue = [...app.selectedSlots.values()];
  if (!queue.length || app.batchRunning) return;

  if (app.demoMode) {
    const used = new Set(Object.keys(app.state.pods));
    for (const {facility, port} of queue) {
      const pod = nextPodName(used);
      used.add(pod);
      demoAddPod(pod, facility, port);
    }
    app.selectedSlots.clear();
    renderBatchPanel();
    pushAlert(`[데모] ${queue.length}개 Pod 일괄 추가 완료`, "ok");
    renderAll(app.state);
    return;
  }

  if (!app.state?.stock_edit_online) {
    pushAlert("Isaac 재고 편집이 아직 연결되지 않았습니다.", "err");
    return;
  }

  app.batchRunning = true;
  renderBatchPanel();
  const progBox = $("batch-progress");
  const progFill = $("batch-progress-fill");
  const progText = $("batch-progress-text");
  progBox.hidden = false;

  const wasPaused = Boolean(app.state?.paused);
  let done = 0;
  const failed = [];

  try {
    if (!wasPaused) {
      progText.textContent = "예약 충돌 방지를 위해 라인 일시정지 중...";
      await apiRequest("/api/control/line-paused", "PUT", {active: true});
    }

    const used = new Set(Object.keys((await apiRequest("/api/control/overview")).pods || {}));

    for (let i = 0; i < queue.length; i++) {
      const {facility, port} = queue[i];
      const pod = nextPodName(used);
      used.add(pod);
      progFill.style.width = `${Math.round((i / queue.length) * 100)}%`;
      progText.textContent = `추가 중 (${i + 1}/${queue.length}): ${pod} → ${facility}/${port}`;

      try {
        await apiRequest("/api/control/fleet/stock-edits", "POST", {
          action: "add", pod, facility, port,
        });
      } catch (err) {
        failed.push(`${facility}/${port}: ${err.detail || err.message}`);
        pushAlert(`추가 거부 (${facility}/${port}): ${err.detail || err.message}`, "err");
        continue;
      }

      // Isaac 확인 대기 (최대 20초)
      let confirmed = false;
      for (let t = 0; t < 40; t++) {
        await sleep(500);
        const snap = await apiRequest("/api/control/overview");
        app.state = snap;
        renderAll(snap);
        if (snap.pods && pod in snap.pods) {
          confirmed = true;
          done++;
          break;
        }
        const rej = (snap.stock_edits || []).find(e => e.pod === pod && e.status === "rejected");
        if (rej) {
          failed.push(`${pod}: ${rej.reason || "거부됨"}`);
          pushAlert(`Isaac 거부 (${pod}): ${rej.reason || "거부됨"}`, "err");
          break;
        }
      }
      if (!confirmed && !failed.some(f => f.startsWith(pod))) {
        failed.push(`${pod}: Isaac 확인 시간 초과`);
        pushAlert(`${pod} (${facility}/${port}) Isaac 확인 대기 시간 초과`, "warn");
      }
    }

    progFill.style.width = "100%";
  } finally {
    if (!wasPaused) {
      progText.textContent = "라인 운전 재개 중...";
      await apiRequest("/api/control/line-paused", "PUT", {active: false}).catch(() => {});
    }
    app.batchRunning = false;
    app.selectedSlots.clear();
    renderBatchPanel();
    setTimeout(() => { progBox.hidden = true; }, 1400);
    if (done) pushAlert(`일괄 추가 완료: ${done}개 추가됨` + (failed.length ? ` (실패 ${failed.length}건)` : ""), failed.length ? "warn" : "ok");
    else if (failed.length) pushAlert(`일괄 추가 실패 (${failed.length}건)`, "err");
  }
}

/* ── 수동 운반 지시 (지도에서 Pod 클릭 -> 도착 설비 클릭) ── */
function startTripPick(pod, fromFacility, fromPort) {
  app.tripPick = {pod, fromFacility, fromPort};
  $("trip-banner").hidden = false;
  $("trip-banner-text").textContent = `${pod} (${fromFacility}/${fromPort}) → 도착할 장비 또는 선반을 지도에서 누르세요`;
  if (app.state) renderMap(app.state);
}

function cancelTripPick() {
  app.tripPick = null;
  $("trip-banner").hidden = true;
  if (app.state) renderMap(app.state);
}

function computeValidDestinations(pod, state) {
  const valid = new Set();
  if (!state?.facility_status || !state?.pod_slots) return valid;
  const here = state.pod_slots[pod];
  if (!here) return valid;
  const readyAmr = Object.keys(state.devices || {}).find(id => state.devices[id].ready_for_trip);
  if (!readyAmr && !app.demoMode) return valid;

  const mirror = ["dual", "mirror_west"].includes(state.map_profile);
  for (const [id, info] of Object.entries(state.facility_status)) {
    if (id === here.facility) continue;
    if (info.reserved_by || (info.docked_by && info.docked_by !== readyAmr)) continue;
    if (mirror && state.facilities?.[here.facility]?.kind === "stocker" && info.kind === "done_stocker") continue;
    const drops = info.drop_ports || (info.kind === "process_tool" && !info.occupied ? {LP1: ["S3","S4"]} : {});
    if (Object.keys(drops).length) valid.add(id);
  }
  return valid;
}

async function executeManualTrip(pod, destination, preferredPort = null) {
  cancelTripPick();
  const state = app.state;
  const amr = Object.keys(state.devices || {}).find(id => state.devices[id].ready_for_trip);
  if (!amr) {
    pushAlert("수동 운반 불가: 현재 대기 중인(ready) AMR이 없습니다.", "err");
    return;
  }
  const here = state.pod_slots?.[pod];
  const pick = here && state.facilities?.[here.facility]?.stops?.flatMap(s => s.picks || []).find(p => p.team_port === here.port);
  const pickupRacks = pick?.rack_slots || ["S3", "S4"];
  const info = state.facility_status?.[destination];
  const drops = info?.drop_ports || {};
  const portEntry = (preferredPort && drops[preferredPort])
    ? [preferredPort, drops[preferredPort]]
    : Object.entries(drops).find(([, racks]) => racks.some(r => pickupRacks.includes(r)));

  if (!portEntry) {
    pushAlert(`${destination}에 호환되는 빈 도착 칸이 없습니다.`, "err");
    return;
  }
  const [port, deliveryRacks] = portEntry;
  const rack_slot = pickupRacks.find(r => deliveryRacks.includes(r)) || deliveryRacks[0] || "S3";

  if (app.demoMode) {
    pushAlert(`[데모] 수동 운반 지시: ${amr} · ${pod} → ${destination}/${port}`, "ok");
    return;
  }
  await mutateControl("/api/control/fleet/trips", "POST", {device: amr, pod, destination, port, rack_slot},
    `수동 운반 지시: ${amr} ← ${pod} (${destination}/${port})`);
}

/* ============================================================================
 * KPI, AMR 카드, 배차 결정 로그 렌더링
 * ============================================================================ */
function renderAll(state) {
  if (!state) return;
  renderTopbar(state);
  renderKpis(state);
  renderMap(state);
  renderAmrCards(state);
  renderDispatchLog(state);
  recordTrend(state);
  renderTrend();
  renderRestoreAndWait(state);
  renderBatchPanel();
  inspectStockEditsForAlerts(state);
}

function renderTopbar(state) {
  const modeBadge = $("mode-badge");
  if (app.demoMode) {
    modeBadge.textContent = "데모 시뮬레이션";
    modeBadge.classList.add("demo");
  } else {
    modeBadge.classList.remove("demo");
    modeBadge.textContent = state.auto_dispatch ? "자동 배차 운전" : state.fleet ? "다중 AMR 관제" : "모사 운전";
  }
  $("cap-badge").textContent = `적재 용량 ${state.amr_capacity || 1}개`;

  setPill("pill-server", "st-server",
    app.demoMode ? "ok" : (app.serverConnected ? "ok" : "err"),
    app.demoMode ? "데모" : (app.serverConnected ? "연결됨" : "끊김"));

  const devs = Object.values(state.devices || {});
  const brCnt = devs.filter(d => d.bridge_online).length;
  setPill("pill-isaac", "st-isaac",
    state.isaac_online ? "ok" : (brCnt ? "warn" : "err"),
    state.isaac_online ? `연결 (${brCnt}/${devs.length})` : `대기 (${brCnt}/${devs.length})`);

  setPill("pill-stock", "st-stock",
    state.stock_edit_online ? "ok" : "warn",
    state.stock_edit_online ? "가능" : "연결 대기");

  const btnPause = $("btn-pause");
  btnPause.dataset.paused = String(Boolean(state.paused));
  $("pause-icon").textContent = state.paused ? "▶" : "⏸";
  $("pause-label").textContent = state.paused ? "운전 재개" : "일시정지";
  btnPause.disabled = app.pending || (!app.demoMode && !app.serverConnected) ||
    (state.paused && Boolean(state.stock_restore?.blocked));
}

function setPill(pillId, textId, state, label) {
  $(pillId).dataset.state = state;
  $(textId).textContent = label;
}

function renderKpis(state) {
  const devs = Object.values(state.devices || {});
  const totalAmr = devs.length;
  const faultAmr = devs.filter(d => d.fault).length;
  const workAmr = devs.filter(d => !d.fault && d.online && (d.enabled || d.job_id)).length;
  const idleAmr = Math.max(0, totalAmr - workAmr - faultAmr);

  $("kpi-amr-active").textContent = `${workAmr}/${totalAmr}`;
  $("kpi-amr-work").textContent = workAmr;
  $("kpi-amr-idle").textContent = idleAmr;
  $("kpi-amr-fault").textContent = faultAmr;
  setGauge("gauge-amr", totalAmr ? workAmr / totalAmr : 0);

  let shelf = 0, amr = 0, tool = 0, done = 0;
  const pods = state.pods || {};
  for (const [pod, loc] of Object.entries(pods)) {
    const kind = state.facilities?.[loc]?.kind;
    if (kind === "done_stocker") done++;
    else if (kind === "stocker") shelf++;
    else if (kind === "process_tool") tool++;
    else if (state.devices?.[loc]) amr++;
    else shelf++;
  }
  const totalPods = Object.keys(pods).length;
  $("kpi-pod-done").textContent = done;
  $("kpi-pod-shelf").textContent = shelf;
  $("kpi-pod-amr").textContent = amr;
  $("kpi-pod-tool").textContent = tool;
  $("kpi-pod-total").textContent = totalPods;
  setGauge("gauge-done", totalPods ? done / totalPods : 0);

  const tools = Object.values(state.facility_status || {}).filter(f => f.kind === "process_tool");
  const busyTools = tools.filter(t => t.occupied || t.process_status === "processing").length;
  $("kpi-tools-busy").textContent = `${busyTools}/${tools.length || 8}`;
  $("kpi-dispatch-mode").textContent = state.dispatch_mode === "eta" ? "최단시간(ETA)" : (state.dispatch_mode || "자동");
}

function setGauge(id, ratio) {
  const C = 289;
  const clamped = Math.max(0, Math.min(1, ratio));
  $(id).setAttribute("stroke-dashoffset", String((C * (1 - clamped)).toFixed(1)));
}

function renderAmrCards(state) {
  const wrap = $("amr-list");
  const entries = Object.entries(state.devices || {});
  $("amr-summary-hint").textContent = `${entries.length}대`;
  const cap = state.amr_capacity || 2;
  const STEP_LABELS = ["집기 이동", "싣기", "운반 이동", "내리기"];
  const STEP_INDEX = {to_stocker: 0, loading: 1, to_tool: 2, arrived_loaded: 2, unloading: 3};

  wrap.innerHTML = entries.map(([id, dev]) => {
    const color = dev.fault ? "#ef4444" : (!dev.online ? "#64748b" : (AMR_COLORS[id] || "#22d3ee"));
    const phaseLabel = phaseLabelFor(dev, state);
    const phaseClass = dev.fault ? "fault" : (!dev.online || dev.phase === "idle") ? "idle" : dev.phase?.includes("failed") ? "warn" : "";
    const carrying = getCarriedPods(dev);
    const route = dev.job_id ? `${dev.source || "—"} → ${dev.destination || "—"}` : (dev.docked_at ? `도킹 · ${dev.docked_at}` : "작업 대기 중");
    const pct = Math.round((dev.progress || 0) * 100);
    const hasProgress = Boolean(dev.job_id && pct > 0);
    const curStep = dev.job_id ? (STEP_INDEX[dev.phase] ?? -1) : -1;

    const slotsHtml = Array.from({length: cap}, (_, i) => {
      const p = carrying[i];
      if (!p) return `<span class="rack-slot">빈 칸</span>`;
      const st = getPodStage(p, state);
      return `<span class="rack-slot ${st}">${escapeHtml(p)}</span>`;
    }).join("");

    const bottomHtml = hasProgress
      ? `<div class="prog-track"><div class="prog-fill" style="width:${pct}%"></div></div><span class="prog-pct">${pct}%</span>`
      : `<div class="phase-stepper">${STEP_LABELS.map((lbl, idx) => {
          const cls = curStep < 0 ? "" : idx < curStep ? "done" : idx === curStep ? "active" : "";
          return `<div class="step-seg ${cls}"><div class="step-bar"></div><span class="step-lbl">${lbl}</span></div>`;
        }).join("")}</div>`;

    return `
      <div class="amr-card ${dev.fault ? "fault" : ""} ${app.focusedAmr === id ? "focused" : ""}" data-amr="${id}">
        <div class="amr-top">
          <div class="amr-name">
            <i class="amr-dot" style="background:${color};box-shadow:0 0 7px ${color}"></i>
            <span>${id.toUpperCase()}</span>
            <span class="amr-phase ${phaseClass}">${escapeHtml(phaseLabel)}</span>
          </div>
          <button type="button" class="btn btn-xs ${dev.fault ? "btn-danger-outline" : "btn-subtle"} amr-fault-btn" data-amr="${id}" title="${dev.fault ? "시험 고장 해제" : "이 로봇에 시험 고장 주입"}">
            ${dev.fault ? "고장 해제" : "고장 시험"}
          </button>
        </div>
        <div class="amr-mid">
          <span class="amr-route" title="${escapeHtml(route)}">${escapeHtml(route)}</span>
          <div class="amr-rack">${slotsHtml}</div>
        </div>
        <div class="amr-bot">${bottomHtml}</div>
      </div>
    `;
  }).join("");

  for (const card of wrap.querySelectorAll(".amr-card")) {
    card.onclick = () => {
      app.focusedAmr = app.focusedAmr === card.dataset.amr ? null : card.dataset.amr;
      renderAmrCards(state);
      renderAmrs(state);
    };
  }
  for (const btn of wrap.querySelectorAll(".amr-fault-btn")) {
    btn.onclick = e => {
      e.stopPropagation();
      const id = btn.dataset.amr;
      toggleDeviceFault(id, !state.devices[id].fault);
    };
  }
}

function renderDispatchLog(state) {
  const wrap = $("dispatch-list");
  const logs = Array.isArray(state.dispatch_log) ? state.dispatch_log.slice(0, 4) : [];
  if (!logs.length) {
    wrap.innerHTML = `<div class="empty-hint">아직 배차 기록이 없습니다. Pod를 추가하면 로봇별 예상 시간 비교가 표시됩니다.</div>`;
    return;
  }

  wrap.innerHTML = logs.map(item => {
    const rawTime = Number(item.go || 0) + Number(item.leg || 0) + Number(item.crowd || 0);
    const isRecoveryPriority = Number(item.cost) < 0 || (rawTime - Number(item.cost)) > 40;
    const displayTime = isRecoveryPriority ? Math.max(0.1, rawTime) : Math.max(0.1, Number(item.cost || rawTime));
    const bonusOffset = isRecoveryPriority ? (rawTime - Number(item.cost)) : 0;

    const others = Object.entries(item.others || {})
      .map(([oid, ocost]) => [oid, Number(ocost) < 0 ? Math.max(0.1, Number(ocost) + bonusOffset) : Number(ocost)])
      .sort((a, b) => a[1] - b[1]);

    const maxCost = Math.max(displayTime, ...others.map(([, v]) => v), 1);
    const goW = Math.round(((item.go || 0) / maxCost) * 100);
    const legW = Math.round(((item.leg || 0) / maxCost) * 100);
    const crowdW = Math.round(((item.crowd || 0) / maxCost) * 100);

    const othersHtml = others.map(([oid, ocost]) => {
      const w = Math.min(100, Math.round((ocost / maxCost) * 100));
      return `
        <div class="disp-bar-row lose">
          <span>${escapeHtml(oid)}</span>
          <div class="bar-bg"><div class="bar-other" style="width:${w}%"></div></div>
          <span>${ocost.toFixed(1)}초</span>
        </div>`;
    }).join("");

    return `
      <article class="disp-card">
        <div class="disp-head">
          <div class="disp-winner">
            <span>${escapeHtml(item.amr)}</span> ← <span class="pod-tag">${escapeHtml(item.pod)}</span>
            <span class="route-tag">(${escapeHtml(item.from)} → ${escapeHtml(item.to)})</span>
          </div>
          <div>
            ${isRecoveryPriority ? `<span class="disp-priority">회수 우선</span>` : ""}
            <span class="disp-cost">${displayTime.toFixed(1)}초</span>
          </div>
        </div>
        <div class="disp-breakdown">
          <span>가는 길 ${Number(item.go || 0).toFixed(1)} + 운반 ${Number(item.leg || 0).toFixed(1)}${item.crowd ? ` + 붐빔 ${Number(item.crowd).toFixed(1)}` : ""}</span>
          <span>${escapeHtml(item.how || "최단 시간")}</span>
        </div>
        <div class="disp-bars">
          <div class="disp-bar-row win">
            <span>★ ${escapeHtml(item.amr)}</span>
            <div class="bar-bg">
              <div class="bar-go" style="width:${goW}%"></div>
              <div class="bar-leg" style="width:${legW}%"></div>
              <div class="bar-crowd" style="width:${crowdW}%"></div>
            </div>
            <span>${displayTime.toFixed(1)}초</span>
          </div>
          ${othersHtml}
        </div>
      </article>
    `;
  }).join("");
}

function recordTrend(state) {
  const now = Date.now();
  if (app.trend.length && now - app.lastTrendTs < 2000) return;
  app.lastTrendTs = now;
  const devs = Object.values(state.devices || {});
  const activeAmr = devs.filter(d => !d.fault && d.online && (d.enabled || d.job_id)).length;
  let donePods = 0;
  for (const loc of Object.values(state.pods || {})) {
    if (state.facilities?.[loc]?.kind === "done_stocker") donePods++;
  }
  app.trend.push({activeAmr, donePods});
  if (app.trend.length > 24) app.trend.shift();
}

function renderTrend() {
  const svg = $("trend-svg");
  if (!svg) return;
  svg.replaceChildren();
  const data = app.trend.length >= 2 ? app.trend : [...app.trend, ...(app.trend.length ? app.trend : [{activeAmr:0, donePods:0}, {activeAmr:0, donePods:0}])];
  const W = 340, H = 92, padL = 22, padR = 8, padT = 8, padB = 14;
  const plotW = W - padL - padR;
  const plotH = H - padT - padB;
  const maxY = Math.max(4, ...data.map(d => Math.max(d.activeAmr, d.donePods)));

  // 수평 가이드선
  for (let i = 0; i <= 2; i++) {
    const y = padT + (plotH * i) / 2;
    svgEl("line", {x1: padL, y1: y, x2: W - padR, y2: y, stroke: "rgba(56,189,248,0.12)", "stroke-width": 1}, svg);
    const val = Math.round(maxY * (1 - i / 2));
    const t = svgEl("text", {x: padL - 4, y: y + 3, "text-anchor": "end", fill: "#6b88ab", "font-size": 9}, svg);
    t.textContent = String(val);
  }

  const pts = key => data.map((d, i) => {
    const x = padL + (plotW * i) / Math.max(1, data.length - 1);
    const y = padT + plotH * (1 - d[key] / maxY);
    return [x, y];
  });

  const drawSeries = (key, stroke, fill) => {
    const p = pts(key);
    const lineD = p.map(([x, y], i) => `${i === 0 ? "M" : "L"}${x.toFixed(1)},${y.toFixed(1)}`).join(" ");
    const areaD = `${lineD} L${p[p.length - 1][0].toFixed(1)},${(padT + plotH).toFixed(1)} L${p[0][0].toFixed(1)},${(padT + plotH).toFixed(1)} Z`;
    svgEl("path", {d: areaD, fill}, svg);
    svgEl("path", {d: lineD, fill: "none", stroke, "stroke-width": 2, "stroke-linejoin": "round"}, svg);
    const last = p[p.length - 1];
    svgEl("circle", {cx: last[0], cy: last[1], r: 3, fill: stroke}, svg);
  };

  drawSeries("activeAmr", "#22d3ee", "rgba(34,211,238,0.14)");
  drawSeries("donePods", "#22c55e", "rgba(34,197,94,0.14)");
}

function renderRestoreAndWait(state) {
  const rb = $("restore-banner");
  const restore = state.stock_restore;
  if (restore && restore.status === "awaiting_operator") {
    rb.hidden = false;
    $("restore-text").textContent = "새 Isaac 장면이 감지되었습니다. 이전 장면 종료를 확인하고 저장 재고를 복원하세요.";
    $("btn-restore").disabled = app.pending || !restore.can_start;
  } else {
    rb.hidden = true;
  }

  const wb = $("wait-banner");
  if (state.dispatch_wait && WAIT_KR[state.dispatch_wait]) {
    wb.hidden = false;
    wb.textContent = WAIT_KR[state.dispatch_wait];
  } else {
    wb.hidden = true;
  }
}

function inspectStockEditsForAlerts(state) {
  for (const edit of (state.stock_edits || []).slice(0, 5)) {
    const tag = `${edit.id}:${edit.status}`;
    if (app.seenEditIds.has(tag)) continue;
    app.seenEditIds.add(tag);
    if (edit.status === "rejected") {
      pushAlert(`재고 편집 거부 (${edit.pod} · ${edit.facility}/${edit.port}): ${edit.reason || "사유 없음"}`, "err");
    } else if (edit.status === "applied" && app.seenEditIds.size > 5) {
      const act = {add: "추가", remove: "제거", register: "등록"}[edit.action] || edit.action;
      pushAlert(`재고 ${act} 완료: ${edit.pod} (${edit.facility}/${edit.port})`, "ok");
    }
  }
}

/* ============================================================================
 * 관제 API 통신 & 런처(8001) 연동
 * ============================================================================ */
const sleep = ms => new Promise(r => setTimeout(r, ms));

async function apiRequest(url, method = "GET", payload = null) {
  const opts = {method, signal: AbortSignal.timeout(2500)};
  if (payload !== null) {
    opts.headers = {"Content-Type": "application/json"};
    opts.body = JSON.stringify(payload);
  }
  const res = await fetch(url, opts);
  if (!res.ok) {
    const body = await res.json().catch(() => null);
    const err = new Error("HTTP " + res.status);
    err.httpStatus = res.status;
    err.detail = typeof body?.detail === "string" ? body.detail : "";
    throw err;
  }
  return res.json();
}

async function mutateControl(url, method, payload, successMsg = "") {
  if (app.pending) return;
  app.controlRev++;
  app.pending = true;
  try {
    const next = await apiRequest(url, method, payload);
    if (next && typeof next === "object") {
      if (!next.facilities && app.state?.facilities) next.facilities = app.state.facilities;
      app.state = next;
      renderAll(next);
    }
    if (successMsg) pushAlert(successMsg, "ok");
  } catch (err) {
    pushAlert(err.detail || `요청 실패 (${err.message})`, "err");
  } finally {
    app.pending = false;
    if (app.state) renderTopbar(app.state);
  }
}

async function sendStockEdit(action, pod, facility, port) {
  if (app.demoMode) {
    if (action === "add") demoAddPod(pod, facility, port);
    else if (action === "remove") demoRemovePod(pod, facility);
    renderAll(app.state);
    return;
  }
  const actKr = action === "add" ? "추가 요청" : "제거 요청";
  await mutateControl("/api/control/fleet/stock-edits", "POST",
    {action, pod, facility, port},
    `${actKr}: ${pod} (${facility}/${port})`);
}

async function toggleDeviceFault(id, active) {
  if (app.demoMode) {
    app.state.devices[id].fault = active;
    pushAlert(`[데모] ${id} ${active ? "고장 주입" : "고장 해제"}`, active ? "warn" : "ok");
    renderAll(app.state);
    return;
  }
  await mutateControl(`/api/control/devices/${id}/test-fault`, "PUT", {active},
    `${id} ${active ? "고장 시험 주입" : "고장 해제"}`);
}

async function pollControl() {
  if (!app.demoMode && !app.batchRunning && !app.pending) {
    const rev = app.controlRev;
    try {
      const next = await apiRequest("/api/control/overview");
      if (!app.demoMode && !app.pending && rev === app.controlRev) {
        app.serverConnected = true;
        app.state = next;
        renderAll(next);
      }
    } catch {
      if (!app.demoMode && rev === app.controlRev) {
        app.serverConnected = false;
        setPill("pill-server", "st-server", "err", "끊김");
        $("btn-pause").disabled = true;
        // 관제가 아직 꺼져 있어도(시작 전) 지도 자체는 보이게: 설비·선반·시작 자리만 빈 상태로 그림
        if (!app.state && !app.offlineMapDrawn) {
          try { renderMap({}); app.offlineMapDrawn = true; } catch (e) { console.warn("offline map", e); }
        }
      }
    }
  }
  setTimeout(pollControl, 750);
}

// 런처(8001) 폴링 (미연결 시 시작/정지·설정 컨트롤 비활성화 + 이유 표시)
function setLauncherControlsEnabled(online, statusText) {
  const bar = $("launcher-bar");
  bar.dataset.online = String(online);
  $("launcher-state").textContent = statusText;
  $("btn-launch-start").disabled = !online;
  $("btn-launch-stop").disabled = !online;
  $("cfg-amrs").disabled = !online;
  $("cfg-cap").disabled = !online;
  $("cfg-gui").disabled = !online;
  bar.title = online
    ? "관제 런처(8001)에 연결됨 · 로봇 대수·적재량 설정 후 시작/정지 가능"
    : "런처(8001)가 꺼져 있거나 연결되지 않아 시작·정지 버튼이 비활성화되었습니다.";
}

async function pollLauncher() {
  try {
    const res = await fetch(`${app.launcherUrl}/status`, {signal: AbortSignal.timeout(1500)});
    if (!res.ok) throw new Error();
    const s = await res.json();
    app.launcherOnline = true;
    const c = s.config || {};
    setLauncherControlsEnabled(true, c.state === "run" ? `운전 중 (${c.amrs}대)` : "런처 연결됨");
  } catch {
    app.launcherOnline = false;
    setLauncherControlsEnabled(false, "런처(8001) 미연결");
  }
  setTimeout(pollLauncher, 3000);
}

async function callLauncher(path, body = {}) {
  try {
    const res = await fetch(`${app.launcherUrl}${path}`, {
      method: "POST",
      headers: {"Content-Type": "application/json"},
      body: JSON.stringify(body),
      signal: AbortSignal.timeout(4000),
    });
    if (!res.ok) throw new Error("HTTP " + res.status);
    pushAlert(path === "/start"
      ? `운전 시작 요청: 로봇 ${body.amrs}대 · 적재 ${body.capacity}개`
      : "운전 정지 요청을 런처(8001)로 보냈습니다.", "ok");
  } catch {
    pushAlert("런처(8001)에 연결할 수 없습니다. 관제 런처 실행 여부 및 CORS 설정을 확인하세요.", "warn");
  }
}

/* ============================================================================
 * ?demo=1 가짜 실시간 시뮬레이션 모드
 * ============================================================================ */
function createDemoState() {
  const facilities = {};
  const facility_status = {};

  for (const [tid, g] of Object.entries(TOOL_GEOM)) {
    const isT5 = tid === "tool5";
    facilities[tid] = {
      kind: "process_tool",
      process_ports: {input: isT5 ? "IO1" : "LP1", output: isT5 ? "IO0" : "LP0"},
      stops: [{station_id: `${tid}_dock`, dock: [...g.dock, 0], picks: [{team_port: isT5 ? "IO0" : "LP0", rack_slots: ["S3","S4"]}]}],
    };
    facility_status[tid] = {
      kind: "process_tool", ports: isT5 ? ["IO1","IO0"] : ["LP1","LP0"], pods: {},
      stock_add_ports: [], stock_remove_pods: [], register_ports: [],
      occupied: false, reserved_by: null, docked_by: null, pickup_pods: [],
      drop_ports: {[isT5 ? "IO1" : "LP1"]: ["S3","S4"]}, arm_configured: true,
      process_status: "available", process: null,
    };
  }
  for (const [sid, s] of Object.entries(SHELF_GEOM)) {
    const ports = ["Slot_0","Slot_1","Slot_2","Slot_3","Slot_4","Slot_5","Slot_6","Slot_7"];
    facilities[sid] = {
      kind: s.kind, process_ports: null,
      stops: [{station_id: `${sid}_dock`, dock: [(s.min[0]+s.max[0])/2, (s.min[1]+s.max[1])/2, 0], picks: ports.map(p => ({team_port: p, rack_slots: ["S3","S4"]}))}],
    };
    facility_status[sid] = {
      kind: s.kind, ports, pods: {},
      stock_add_ports: s.kind === "stocker" ? [...ports] : [],
      stock_remove_pods: [], register_ports: [...ports],
      occupied: false, reserved_by: null, docked_by: null, pickup_pods: [],
      drop_ports: s.kind === "done_stocker" ? Object.fromEntries(ports.map(p => [p, ["S3","S4"]])) : {},
      arm_configured: true, process_status: null, process: null,
    };
  }

  // 초기 데모 Pod 배치
  const pods = {
    pod_01: "amr_2", pod_02: "s2", pod_03: "s4", pod_04: "amr_2",
    pod_05: "s2", pod_06: "amr_1", pod_07: "s1", pod_08: "tool2",
    pod_09: "amr_1", pod_10: "tool6", pod_11: "d1", pod_12: "d2",
  };
  const pod_slots = {
    pod_01: {facility:"amr_2", port:""}, pod_02: {facility:"s2", port:"Slot_4"},
    pod_03: {facility:"s4", port:"Slot_4"}, pod_04: {facility:"amr_2", port:""},
    pod_05: {facility:"s2", port:"Slot_5"}, pod_06: {facility:"amr_1", port:""},
    pod_07: {facility:"s1", port:"Slot_6"}, pod_08: {facility:"tool2", port:"LP1"},
    pod_09: {facility:"amr_1", port:""}, pod_10: {facility:"tool6", port:"LP0"},
    pod_11: {facility:"d1", port:"Slot_4"}, pod_12: {facility:"d2", port:"Slot_4"},
  };

  facility_status.s1.pods = {pod_07: "Slot_6"};
  facility_status.s1.pickup_pods = ["pod_07"];
  facility_status.s1.stock_remove_pods = ["pod_07"];
  facility_status.s2.pods = {pod_02: "Slot_4", pod_05: "Slot_5"};
  facility_status.s2.pickup_pods = ["pod_02", "pod_05"];
  facility_status.s2.stock_remove_pods = ["pod_02", "pod_05"];
  facility_status.s2.reserved_by = "amr_4";
  facility_status.s4.pods = {pod_03: "Slot_4"};
  facility_status.s4.pickup_pods = ["pod_03"];
  facility_status.s4.stock_remove_pods = ["pod_03"];
  facility_status.tool2.pods = {pod_08: "LP1"};
  facility_status.tool2.occupied = true;
  facility_status.tool2.process_status = "processing";
  facility_status.tool2.process = {pod: "pod_08"};
  facility_status.tool6.pods = {pod_10: "LP0"};
  facility_status.tool6.occupied = true;
  facility_status.tool6.process_status = "awaiting_pickup";
  facility_status.tool6.pickup_pods = ["pod_10"];
  facility_status.d1.pods = {pod_11: "Slot_4"};
  facility_status.d2.pods = {pod_12: "Slot_4"};

  return {
    fleet: true, auto_dispatch: true, paused: false, running: true,
    bridge_online: true, isaac_online: true, stock_edit_online: true,
    map_profile: "dual", dispatch_mode: "eta", amr_capacity: 2,
    dispatch_wait: null, stock_edits: [], stock_restore: {status: "idle"},
    facilities, facility_status, pods, pod_slots,
    devices: {
      amr_1: {online:true, bridge_online:true, fault:false, enabled:true, job_id:"demo1", phase:"to_tool", pod:"pod_06", source:"s4", destination:"tool3", station:"tool3_dock", progress:0.62, carrying:["pod_06","pod_09"], ready_for_trip:false},
      amr_2: {online:true, bridge_online:true, fault:false, enabled:true, job_id:"demo2", phase:"to_tool", pod:"pod_04", source:"s1", destination:"tool1", station:"tool1_dock", progress:0.44, carrying:["pod_01","pod_04"], ready_for_trip:false},
      amr_3: {online:true, bridge_online:true, fault:false, enabled:false, job_id:"", phase:"idle", pod:"", source:"", destination:"", station:"", progress:0, carrying:[], ready_for_trip:true},
      amr_4: {online:true, bridge_online:true, fault:false, enabled:true, job_id:"demo4", phase:"to_stocker", pod:"pod_05", source:"s2", destination:"tool4", station:"s2_dock", progress:0.78, carrying:[], ready_for_trip:false},
    },
    nav_pose: {
      amr_1: [1.2, 7.6, -2.6],
      amr_2: [-1.4, 14.8, -2.2],
      amr_3: [-15.2, 6.2, 0.2],
      amr_4: [1.5, 13.8, 1.7],
    },
    dispatch_log: [
      {amr:"amr_1", pod:"pod_09", from:"s4", to:"tool3", cost:74.2, go:38.1, leg:36.1, crowd:0, how:"주행 계산", others:{amr_2:83.1, amr_3:98.4, amr_4:91.0}},
      {amr:"amr_2", pod:"pod_04", from:"s1", to:"tool1", cost:79.5, go:47.5, leg:32.0, crowd:0, how:"주행 계산", others:{amr_1:84.0, amr_4:92.6}},
      {amr:"amr_4", pod:"pod_05", from:"s2", to:"tool4", cost:88.4, go:51.2, leg:34.2, crowd:3.0, how:"주행 계산", others:{amr_3:102.5}},
    ],
  };
}

function demoAddPod(pod, facility, port) {
  const fs = app.state.facility_status[facility];
  if (!fs) return;
  fs.pods[pod] = port;
  fs.occupied = true;
  if (!fs.pickup_pods.includes(pod)) fs.pickup_pods.push(pod);
  if (!fs.stock_remove_pods.includes(pod)) fs.stock_remove_pods.push(pod);
  fs.stock_add_ports = fs.stock_add_ports.filter(p => p !== port);
  app.state.pods[pod] = facility;
  app.state.pod_slots[pod] = {facility, port};
  pushAlert(`[데모] Pod 추가됨: ${pod} → ${facility}/${port}`, "ok");
}

function demoRemovePod(pod, facility) {
  const fs = app.state.facility_status[facility];
  if (!fs) return;
  const port = fs.pods[pod];
  delete fs.pods[pod];
  fs.pickup_pods = fs.pickup_pods.filter(p => p !== pod);
  fs.stock_remove_pods = fs.stock_remove_pods.filter(p => p !== pod);
  if (port && !fs.stock_add_ports.includes(port)) fs.stock_add_ports.push(port);
  delete app.state.pods[pod];
  delete app.state.pod_slots[pod];
  pushAlert(`[데모] Pod 제거됨: ${pod} (${facility})`, "info");
}

function stepDemo() {
  if (!app.demoMode || !app.state || app.state.paused) return;
  const targets = {amr_1: [-2.78, 6.3], amr_2: [-2.98, 13.25], amr_4: [0.9, 16.0]};
  for (const [id, tgt] of Object.entries(targets)) {
    const dev = app.state.devices[id];
    if (!dev || dev.fault) continue;
    const p = app.state.nav_pose[id];
    const dx = tgt[0] - p[0], dy = tgt[1] - p[1];
    const dist = Math.hypot(dx, dy);
    if (dist > 0.35) {
      const step = 0.28;
      p[0] += (dx / dist) * step;
      p[1] += (dy / dist) * step;
      p[2] = Math.atan2(dy, dx);
      dev.progress = Math.min(0.98, (dev.progress || 0) + 0.02);
    } else {
      // 데모 루프: 시작 위치로 자연스럽게 복귀해 계속 움직이는 시연 가능
      const home = {amr_1: [3.2, 9.8], amr_2: [0.2, 15.8], amr_4: [3.2, 4.5]}[id];
      p[0] = home[0]; p[1] = home[1];
      dev.progress = 0.08;
    }
  }
  renderAll(app.state);
}

function toggleDemoMode(force = null) {
  app.demoMode = force !== null ? force : !app.demoMode;
  $("btn-demo").classList.toggle("active", app.demoMode);
  $("btn-demo").textContent = app.demoMode ? "데모 종료" : "데모 모드";
  if (app.demoMode) {
    app.state = createDemoState();
    app.trend = [
      {activeAmr:1, donePods:0}, {activeAmr:2, donePods:0}, {activeAmr:2, donePods:1},
      {activeAmr:3, donePods:1}, {activeAmr:3, donePods:1}, {activeAmr:4, donePods:2},
      {activeAmr:3, donePods:2}, {activeAmr:3, donePods:2},
    ];
    app.lastTrendTs = Date.now();
    pushAlert("데모 시뮬레이션 모드를 켰습니다. 지도에서 빈 칸 클릭·일괄 추가·고장 시험을 바로 체험할 수 있습니다.", "info");
    renderAll(app.state);
    if (!app.demoSim) app.demoSim = setInterval(stepDemo, 650);
  } else {
    app.trend = [];
    app.lastTrendTs = 0;
    if (app.demoSim) { clearInterval(app.demoSim); app.demoSim = null; }
    pushAlert("실제 관제 서버 모드로 전환했습니다.", "info");
  }
}

/* ============================================================================
 * 초기화 및 이벤트 바인딩
 * ============================================================================ */
function init() {
  buildMapBase();

  // 시계
  const tickClock = () => { $("sys-clock").textContent = nowTime(); };
  tickClock();
  setInterval(tickClock, 1000);

  // 일시정지 / 재개
  $("btn-pause").onclick = () => {
    if (!app.state) return;
    if (app.demoMode) {
      app.state.paused = !app.state.paused;
      pushAlert(`[데모] 라인 ${app.state.paused ? "일시정지" : "운전 재개"}`, "info");
      renderAll(app.state);
      return;
    }
    mutateControl("/api/control/line-paused", "PUT", {active: !app.state.paused},
      !app.state.paused ? "라인을 일시정지했습니다." : "라인 운전을 재개했습니다.");
  };

  // 데모 토글
  $("btn-demo").onclick = () => toggleDemoMode();

  // 지도 클릭 모드 스위치
  for (const btn of document.querySelectorAll(".seg-btn")) {
    btn.onclick = () => {
      app.clickMode = btn.dataset.mode;
      for (const b of document.querySelectorAll(".seg-btn")) b.classList.toggle("active", b === btn);
    };
  }

  // 팝오버 닫기 / 수동 운반 취소
  $("pop-close").onclick = closePopover;
  $("btn-cancel-trip").onclick = cancelTripPick;
  document.addEventListener("keydown", e => {
    if (e.key === "Escape") { closePopover(); cancelTripPick(); }
  });

  // 일괄 추가 프리셋 & 실행
  $("btn-pick-verified").onclick = () => {
    for (const fac of ["s1", "s2", "s3", "s4"]) {
      const occ = new Set(Object.values(app.state?.facility_status?.[fac]?.pods || {}));
      for (const port of ["Slot_4", "Slot_5", "Slot_6"]) {
        if (!occ.has(port)) app.selectedSlots.set(`${fac}:${port}`, {facility: fac, port});
      }
    }
    renderBatchPanel();
    if (app.state) renderShelves(app.state);
  };
  $("btn-pick-s14").onclick = () => {
    for (const fac of ["s1", "s2", "s3", "s4"]) pickShelfEmptySlots(fac, 1);
  };
  $("btn-batch-clear").onclick = () => {
    app.selectedSlots.clear();
    renderBatchPanel();
    if (app.state) renderShelves(app.state);
  };
  $("btn-batch-run").onclick = runBatchAdd;

  // 알림 지우기 / 재고 복원
  $("btn-clear-alerts").onclick = () => { app.alerts = []; renderAlerts(); };
  $("btn-restore").onclick = () => {
    const r = app.state?.stock_restore;
    if (!r) return;
    mutateControl("/api/control/fleet/scene-restoration", "POST",
      {previous_scene_id: r.previous_scene_id, scene_id: r.scene_id, previous_scene_stopped: true},
      "저장 재고 복원을 요청했습니다.");
  };

  // 런처 시작 / 정지
  $("btn-launch-start").onclick = () => callLauncher("/start", {
    amrs: Number($("cfg-amrs").value),
    capacity: Number($("cfg-cap").value),
    gui: $("cfg-gui").checked,
  });
  $("btn-launch-stop").onclick = () => callLauncher("/stop", {});
  $("cfg-amrs").onchange = () => { if (app.state) renderHomePads(app.state); };

  if (app.demoMode) toggleDemoMode(true);
  pollControl();
  pollLauncher();
}

init();
