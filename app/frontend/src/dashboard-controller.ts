import type {MapController} from "./features/map-controller";
import {AMR_COLORS, PROCESS_KR, SHELF_GEOM, TOOL_GEOM, getCarriedPods, getPodStage} from "./features/map-data";
import {controlState, type ControlState, type DeviceStatus, type Point2, type SlotRef} from './types/control';
import {requiredElement} from './types/dom';
import type {Directions, TransportFrame, TransportProgram} from './features/viewer3d/types';

type AlertLevel = 'info' | 'ok' | 'warn' | 'err';
type TrendEntry = {activeAmr: number; donePods: number};
type ToolPhase = 'available' | 'awaiting_intake' | 'processing' | 'awaiting_pickup';
type BrowserTimer = ReturnType<typeof setInterval>;
type ButtonId = 'btn-batch-run' | 'btn-launch-start' | 'btn-launch-stop' | 'btn-pause' | 'btn-restore';
type LauncherStatus = {
  config: { state: "run" | "stop"; amrs: number; error?: string };
  operation: "start" | "stop" | null;
};
type DashboardElementId<Id extends string> =
  Id extends ButtonId ? HTMLButtonElement
    : Id extends 'cfg-amrs' | 'cfg-cap' | 'cfg-parked' | 'cfg-workers' ? HTMLSelectElement
    : Id extends 'cfg-gui' ? HTMLInputElement
    : Id extends 'trend-svg' ? SVGSVGElement
    : HTMLElement;

class ControlRequestError extends Error {
  constructor(status: number, readonly detail: string) {
    super("HTTP " + status);
  }
}

function errorMessage(error: unknown) {
  if (error instanceof ControlRequestError) return error.detail || error.message;
  return error instanceof Error ? error.message : String(error);
}



export function startDashboard(root: HTMLElement, mapMode: "2d" | "3d") {
  const lifetime = new AbortController();
  const scheduled = new Set<ReturnType<typeof setTimeout>>();
  let clock: BrowserTimer | undefined;

  function later(task: () => void, milliseconds: number) {
    if (lifetime.signal.aborted) return;
    const id = setTimeout(() => {
      scheduled.delete(id);
      task();
    },milliseconds);
    scheduled.add(id);
  }

  const SVG_NS = "http://www.w3.org/2000/svg"; // 추이 그래프
  const PHASE_KR: Record<string,string> = {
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

  function phaseLabelFor(dev: DeviceStatus | undefined, state: ControlState | null) {
    if (!dev) return "대기";
    if (dev.fault) return "고장 시험 중";
    if (!dev.online) return "연결 대기";
    if (dev.phase === "to_tool" && dev.destination && state?.facilities?.[dev.destination]?.kind === "done_stocker") {
      return "완료 선반 이동";
    }
    return (dev.phase && PHASE_KR[dev.phase]) || dev.phase || "대기";
  }

  const WAIT_KR: Record<string,string> = {
    stock_restore: "자동 배차 대기 · Isaac 재고 복원 확인이 필요합니다.",
    amr: "자동 배차 대기 · 이동·적재·하역이 준비된 AMR이 없습니다.",
    stock: "자동 배차 대기 · 픽업 가능한 확정 재고가 없습니다.",
    destination: "자동 배차 대기 · 투입 가능한 빈 장비 또는 완료 선반 칸이 없습니다.",
  };

  // 앱 상태
  const app = {
    state: null as ControlState | null,
    serverConnected: false,
    pending: false,
    controlRev: 0,
    demoMode: new URLSearchParams(location.search).get("demo") === "1",
    clickMode: "single" as "single" | "multi", // "single" | "multi"
    selectedSlots: new Map<string,SlotRef>(), // key "s1:Slot_4" -> {facility, port}
    batchRunning: false,
    tripPick: null as {pod: string; fromFacility: string; fromPort: string} | null, // {pod, fromFacility, fromPort}
    focusedAmr: null as string | null,
    alerts: [] as Array<{time: string; msg: string; level: AlertLevel}>,
    seenEditIds: new Set<string>(),
    launcherRequest: false,
    launcherUrl: "/launcher",
    demoSim: null as BrowserTimer | null,
    lastDemoTransport: null as string | null,
    offlineMapDrawn: false,
    trend: [] as TrendEntry[],
    lastTrendTs: 0,
  };

  const $ = <Id extends string>(id: Id) => requiredElement<DashboardElementId<Id>>(root,id);

  function svgEl<K extends keyof SVGElementTagNameMap>(tag: K, attrs: Record<string,string | number> = {}, parent: SVGElement | null = null) {
    const el = document.createElementNS(SVG_NS, tag);
    for (const [k, v] of Object.entries(attrs)) el.setAttribute(k, String(v));
    if (parent) parent.appendChild(el);
    return el;
  }

  function nowTime() {
    return new Date().toTimeString().slice(0, 8);
  }

  function pushAlert(msg: string, level: AlertLevel = "info") {
    if (!msg || lifetime.signal.aborted) return;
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

  function escapeHtml(s: unknown) {
    return String(s).replace(/[&<>"']/g, c => ({ "&":"&amp;", "<":"&lt;", ">":"&gt;", '"':"&quot;", "'":"&#39;" }[c] ?? c));
  }

  function getDockCoords(state: ControlState) {
    const map: Record<string,Point2> = {};
    for (const fac of Object.values(state.facilities)) {
      for (const st of fac.stops || []) {
        if (st.station_id && Array.isArray(st.dock)) {
          map[st.station_id] = [st.dock[0], st.dock[1]];
        }
      }
    }
    return map;
  }

  let controlMap: MapController | undefined;

  function renderMap(state: ControlState = app.state || controlState()) {
    const docks = getDockCoords(state);
    const routes: Directions = {};
    for (const [id,dev] of Object.entries(state.devices)) {
      const target = (dev.station && docks[dev.station]) || (dev.destination && TOOL_GEOM[dev.destination]?.dock);
      if (dev.job_id && dev.phase !== "idle" && target) routes[id] = {target,color:dev.fault ? "#ef4444" : AMR_COLORS[id] || "#22d3ee"};
    }
    controlMap?.render(state,{
      demo:app.demoMode, routes, selectedSlots:app.selectedSlots,
      destinations:app.tripPick ? computeValidDestinations(app.tripPick.pod,state) : new Set(),
    });
  }

  function positionPopover() {
    $("map-popover").hidden = false;
  }

  function closePopover() {
    $("map-popover").hidden = true;
    controlMap?.select(null);
    app.focusedAmr = null;
    if (app.state) renderAmrCards(app.state);
  }

  function selectMapItem(id: string, event?: MouseEvent) {
    if (!controlMap) return;
    const facility = controlMap.layout.facilities.find(entry => entry.id === id);
    if (!facility) {
      if (app.state?.devices?.[id] || controlMap.robotPose(id)) {
        controlMap.select(id);
        app.focusedAmr = id;
        if (app.state) renderAmrCards(app.state);
        openAmrPopover(id);
      }
      return;
    }
    if (app.tripPick && computeValidDestinations(app.tripPick.pod,app.state).has(id)) {
      executeManualTrip(app.tripPick.pod,id);
      return;
    }
    controlMap.select(id);
    if (app.focusedAmr) {
      app.focusedAmr = null;
      if (app.state) renderAmrCards(app.state);
    }
    if (facility.kind === "tool") openToolPopover(id);
    else if (facility.slots) openShelfPopover(id);
    else {
      $("pop-title").textContent = id;
      $("pop-body").textContent = "충전 위치";
      positionPopover();
    }
  }

  function selectMapSlot(facility: string, port: string, event: MouseEvent) {
    if (!controlMap) return;
    const info = controlMap.layout.facilities.find(entry => entry.id === facility);
    const pods = app.state?.facility_status?.[facility]?.pods || {};
    const pod = Object.entries(pods).find(([,value]) => value === port)?.[0];
    if (app.tripPick && !pod && computeValidDestinations(app.tripPick.pod,app.state).has(facility)) {
      if (app.state?.facility_status[facility]?.drop_ports?.[port]) executeManualTrip(app.tripPick.pod,facility,port);
      else pushAlert("이 슬롯에는 선택한 Pod를 놓을 수 없습니다.","warn");
      return;
    }
    onSlotClick(facility,port,pod,info?.kind === "done",event);
  }

  function selectMapPod(id: string, event: MouseEvent) {
    const location = app.state?.pod_slots?.[id];
    if (location?.facility && location.port && /^(s|d)\d+$/.test(location.facility)) {
      controlMap?.select(location.facility);
      onSlotClick(location.facility,location.port,id,location.facility.startsWith("d"),event);
    } else if (location?.facility) selectMapItem(location.facility,event);
  }

  function nextPodName(usedSet: ReadonlySet<string>) {
    let n = 1;
    while (usedSet.has(`pod_${String(n).padStart(2, "0")}`)) n++;
    return `pod_${String(n).padStart(2, "0")}`;
  }

  function onSlotClick(facility: string, port: string, podId: string | undefined, isDone: boolean, e: MouseEvent) {
    // 다중 선택 모드이거나 Shift+클릭이고 빈 미완 선반 칸이면 즉시 담기 토글
    if (!podId && !isDone && (app.clickMode === "multi" || e.shiftKey)) {
      toggleBatchSlot(facility, port);
      return;
    }

    const fs = app.state?.facility_status?.[facility];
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
      positionPopover();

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
        ${!isDone ? '<button type="button" class="btn btn-sm btn-ghost" id="pop-add-batch">일괄 목록에 담기</button>' : ''}
      </div>
      ${!isDone ? `<div class="pop-row">
        <button type="button" class="btn btn-xs btn-ghost" id="pop-shelf-2">${facility} 빈 칸 2개 담기</button>
        <button type="button" class="btn btn-xs btn-ghost" id="pop-shelf-3">${facility} 빈 칸 3개 담기</button>
      </div>` : ''}
    `;
    positionPopover();

    $("pop-add-one").onclick = async () => {
      closePopover();
      await sendStockEdit("add", autoName, facility, port);
    };
    if (!isDone) {
      $("pop-add-batch").onclick = () => {
        toggleBatchSlot(facility, port, true);
        closePopover();
      };
      $("pop-shelf-2").onclick = () => { pickShelfEmptySlots(facility, 2); closePopover(); };
      $("pop-shelf-3").onclick = () => { pickShelfEmptySlots(facility, 3); closePopover(); };
    }
  }

  function openShelfPopover(sid: string) {
    const fs = app.state?.facility_status?.[sid];
    const occupied = new Set(Object.values(fs?.pods || {}));
    const addable = fs?.stock_add_ports || [];
    const isDone = sid.startsWith("d");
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

    $("pop-title").textContent = `${isDone ? "완료" : "미완"} 선반 ${sid}`;
    $("pop-body").innerHTML = `
      <div class="pop-meta">
        현재 적재: <b>${Object.keys(fs?.pods || {}).length} / 8칸</b><br>
        추천 빈 칸: <b>${nextPort || "없음"}</b> (${autoName})
      </div>
      ${blockReason ? `<div class="pop-warn">${escapeHtml(blockReason)}</div>` : ""}
      <div class="pop-row">
        <button type="button" class="btn btn-sm btn-cyan" id="pop-sh-add1" ${canAdd ? "" : "disabled"}>+1개 바로 추가</button>
        ${!isDone ? '<button type="button" class="btn btn-sm btn-ghost" id="pop-sh-q2">2개 담기</button><button type="button" class="btn btn-sm btn-ghost" id="pop-sh-q3">3개 담기</button>' : ''}
      </div>
    `;
    positionPopover();

    $("pop-sh-add1").onclick = async () => {
      closePopover();
      if (nextPort) await sendStockEdit("add", autoName, sid, nextPort);
    };
    if (!isDone) {
      $("pop-sh-q2").onclick = () => { pickShelfEmptySlots(sid, 2); closePopover(); };
      $("pop-sh-q3").onclick = () => { pickShelfEmptySlots(sid, 3); closePopover(); };
    }
  }

  function openToolPopover(tid: string) {
    const fs = app.state?.facility_status?.[tid];
    const pods = Object.entries(fs?.pods || {});
    const pStatus = fs?.process_status || "available";
    const demoPhases: Record<ToolPhase,string> = {available:"없음",awaiting_intake:"인수 대기",processing:"공정 중",awaiting_pickup:"회수 대기"};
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
        `<button type="button" class="btn btn-xs btn-ghost pop-tool-trip" data-pod="${p}" data-port="${port}" ${fs?.pickup_pods?.includes(p) ? "" : "disabled"}>${p} 수동 회수 지시</button>`
      ).join("")}</div>` : ""}
      ${app.demoMode ? `<div class="pop-row">${Object.entries(demoPhases).map(([phase,label]) =>
        `<button type="button" class="btn btn-xs btn-ghost pop-demo-phase" data-phase="${phase}" aria-pressed="${phase === pStatus}" ${controlMap?.isTransporting() ? "disabled" : ""}>${label}</button>`
      ).join("")}</div>` : ""}
    `;
    positionPopover();

    for (const btn of $("pop-body").querySelectorAll<HTMLButtonElement>(".pop-demo-phase")) {
      btn.onclick = () => {
        const phase = btn.dataset.phase;
        if (!phase || !Object.hasOwn(demoPhases,phase)) return;
        setDemoTool(tid,phase as ToolPhase,pods[0]?.[0] || autoName);
        renderAll(app.state);
        openToolPopover(tid);
      };
    }
    for (const btn of $("pop-body").querySelectorAll<HTMLButtonElement>(".pop-tool-reg")) {
      btn.onclick = async () => {
        const port = btn.dataset.port;
        if (!port) return;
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
    for (const btn of $("pop-body").querySelectorAll<HTMLButtonElement>(".pop-tool-trip")) {
      btn.onclick = () => {
        closePopover();
        const {pod,port} = btn.dataset;
        if (pod && port) startTripPick(pod,tid,port);
      };
    }
  }

  function openAmrPopover(id: string) {
    const dev = app.state?.devices?.[id];
    const measured = controlMap?.robotPose(id);
    if (!dev && !measured) return;
    const pose = measured ? [measured.x,measured.y] : app.state?.nav_pose?.[id];
    const carrying = (dev?.carrying || []).join(", ") || (dev?.pod || "없음");
    $("pop-title").textContent = `FABMOVER ${id.replace("amr_", "")} (${id})`;
    $("pop-body").innerHTML = `
      <div class="pop-meta">
        단계: <b>${escapeHtml(phaseLabelFor(dev, app.state))}</b><br>
        적재 Pod: <b>${escapeHtml(carrying)}</b><br>
        경로: <b>${dev?.job_id ? escapeHtml(`${dev.source || "—"} → ${dev.destination || "—"}`) : "대기 중"}</b><br>
        좌표: <b>${pose ? `X ${pose[0].toFixed(2)}, Y ${pose[1].toFixed(2)} m` : "—"}</b><br>
        <span id="map3d-cargo" hidden></span>
      </div>
      <div class="pop-row">
        <button type="button" class="btn btn-sm ${dev?.fault ? "btn-cyan" : "btn-danger-outline"}" id="pop-fault" ${!dev || (!app.demoMode && !app.serverConnected) ? "disabled" : ""}>
          ${dev?.fault ? "고장 해제" : "고장 시험 주입"}
        </button>
      </div>
    `;
    positionPopover();
    controlMap?.updateDetail?.();
    $("pop-fault").onclick = async () => {
      closePopover();
      await toggleDeviceFault(id, !dev?.fault);
    };
  }

  /* ── 일괄 추가 큐 관리 ── */
  function toggleBatchSlot(facility: string, port: string, forceAdd = false) {
    const key = `${facility}:${port}`;
    if (!forceAdd && app.selectedSlots.has(key)) app.selectedSlots.delete(key);
    else app.selectedSlots.set(key, {facility, port});
    renderBatchPanel();
    if (app.state) renderMap(app.state);
  }

  function pickShelfEmptySlots(facility: string, count: number) {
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
    if (app.state) renderMap(app.state);
  }

  function renderBatchPanel() {
    const list = [...app.selectedSlots.values()];
    $("batch-count").textContent = `${list.length}칸 선택`;
    const box = $("batch-chips");
    if (!list.length) {
      box.innerHTML = `<span class="empty-hint">지도에서 빈 칸을 클릭해 담아 보세요</span>`;
    } else {
      box.innerHTML = list.map(({facility, port}) => {
        return `<span class="slot-chip" title="빈 칸">
          ${facility}/${port}
          <button type="button" data-key="${facility}:${port}" aria-label="제거">✕</button>
        </span>`;
      }).join("");
      for (const btn of box.querySelectorAll("button")) {
        btn.onclick = () => {
          if (btn.dataset.key) app.selectedSlots.delete(btn.dataset.key);
          renderBatchPanel();
          if (app.state) renderMap(app.state);
        };
      }
    }
    const canRun = list.length > 0 && !app.batchRunning && (app.demoMode || (app.serverConnected && app.state?.stock_edit_online));
    $("btn-batch-run").disabled = !canRun;
  }

  // 7.2 규칙 처리: 일괄 추가 중 일시정지 -> 차례로 1개씩 보내고 Isaac 확인 대기 -> 완료 후 재개
  async function runBatchAdd() {
    const queue = [...app.selectedSlots.values()];
    if (!queue.length || app.batchRunning || !app.state) return;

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
    const failed: string[] = [];

    try {
      if (!wasPaused) {
        progText.textContent = "예약 충돌 방지를 위해 라인 일시정지 중...";
        await apiRequest("/api/control/line-paused", "PUT", {active: true});
      }

      const used = new Set(Object.keys((await apiRequest("/api/control/overview")).pods || {}));

      for (let i = 0; i < queue.length && !lifetime.signal.aborted; i++) {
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
          failed.push(`${facility}/${port}: ${errorMessage(err)}`);
          pushAlert(`추가 거부 (${facility}/${port}): ${errorMessage(err)}`, "err");
          continue;
        }

        // Isaac 확인 대기 (최대 20초)
        let confirmed = false;
        for (let t = 0; t < 40; t++) {
          await sleep(500);
          const snap = await apiRequest("/api/control/overview");
          app.state = controlState(snap);
          renderAll(app.state);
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
      later(() => { progBox.hidden = true; }, 1400);
      if (done) pushAlert(`일괄 추가 완료: ${done}개 추가됨` + (failed.length ? ` (실패 ${failed.length}건)` : ""), failed.length ? "warn" : "ok");
      else if (failed.length) pushAlert(`일괄 추가 실패 (${failed.length}건)`, "err");
    }
  }

  /* ── 수동 운반 지시 (지도에서 Pod 클릭 -> 도착 설비 클릭) ── */
  function startTripPick(pod: string, fromFacility: string, fromPort: string) {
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

  function computeValidDestinations(pod: string, state: ControlState | null) {
    const valid = new Set<string>();
    if (!state?.facility_status || !state?.pod_slots) return valid;
    const here = state.pod_slots[pod];
    if (!here) return valid;
    const readyAmr = Object.keys(state.devices || {}).find(id => state.devices[id].ready_for_trip);
    if (!readyAmr && !app.demoMode) return valid;

    const mirror = ["dual", "mirror_west"].includes(state.map_profile || "");
    for (const [id, info] of Object.entries(state.facility_status)) {
      if (id === here.facility) continue;
      if (info.reserved_by || (info.docked_by && info.docked_by !== readyAmr)) continue;
      if (mirror && state.facilities?.[here.facility]?.kind === "stocker" && info.kind === "done_stocker") continue;
      const drops = info.drop_ports || (info.kind === "process_tool" && !info.occupied ? {LP1: ["S3","S4"]} : {});
      if (Object.keys(drops).length) valid.add(id);
    }
    return valid;
  }

  async function executeManualTrip(pod: string, destination: string, preferredPort: string | null = null) {
    cancelTripPick();
    const state = app.state;
    if (!state) return;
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
  function renderAll(state: ControlState | null) {
    if (!state || lifetime.signal.aborted) return;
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

  function renderTopbar(state: ControlState) {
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
      Boolean(state.paused && state.stock_restore?.blocked);
  }

  function setPill(pillId: string, textId: string, state: string, label: string) {
    $(pillId).dataset.state = state;
    $(textId).textContent = label;
  }

  function renderKpis(state: ControlState) {
    const devs = Object.values(state.devices || {});
    const totalAmr = devs.length;
    const faultAmr = devs.filter(d => d.fault).length;
    const workAmr = devs.filter(d => !d.fault && d.online && (d.enabled || d.job_id)).length;
    const idleAmr = Math.max(0, totalAmr - workAmr - faultAmr);

    $("kpi-amr-active").textContent = `${workAmr}/${totalAmr}`;
    $("kpi-amr-work").textContent = String(workAmr);
    $("kpi-amr-idle").textContent = String(idleAmr);
    $("kpi-amr-fault").textContent = String(faultAmr);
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
    $("kpi-pod-done").textContent = String(done);
    $("kpi-pod-shelf").textContent = String(shelf);
    $("kpi-pod-amr").textContent = String(amr);
    $("kpi-pod-tool").textContent = String(tool);
    $("kpi-pod-total").textContent = String(totalPods);
    setGauge("gauge-done", totalPods ? done / totalPods : 0);

    const tools = Object.values(state.facility_status || {}).filter(f => f.kind === "process_tool");
    const busyTools = tools.filter(t => t.occupied || t.process_status === "processing").length;
    $("kpi-tools-busy").textContent = `${busyTools}/${tools.length || 8}`;
    $("kpi-dispatch-mode").textContent = state.dispatch_mode === "eta" ? "최단시간(ETA)" : (state.dispatch_mode || "자동");
  }

  function setGauge(id: string, ratio: number) {
    const C = 289;
    const clamped = Math.max(0, Math.min(1, ratio));
    $(id).setAttribute("stroke-dashoffset", String((C * (1 - clamped)).toFixed(1)));
  }

  function renderAmrCards(state: ControlState) {
    const wrap = $("amr-list");
    const entries = Object.entries(state.devices || {});
    $("amr-summary-hint").textContent = `${entries.length}대`;
    const cap = state.amr_capacity || 2;
    const STEP_LABELS = ["집기 이동", "싣기", "운반 이동", "내리기"];
    const STEP_INDEX: Record<string,number> = {to_stocker: 0, loading: 1, to_tool: 2, arrived_loaded: 2, unloading: 3};

    wrap.innerHTML = entries.map(([id, dev]) => {
      const color = dev.fault ? "#ef4444" : (!dev.online ? "#64748b" : (AMR_COLORS[id] || "#22d3ee"));
      const phaseLabel = phaseLabelFor(dev, state);
      const phaseClass = dev.fault ? "fault" : (!dev.online || dev.phase === "idle") ? "idle" : dev.phase?.includes("failed") ? "warn" : "";
      const carrying = getCarriedPods(dev);
      const route = dev.job_id ? `${dev.source || "—"} → ${dev.destination || "—"}` : (dev.docked_at ? `도킹 · ${dev.docked_at}` : "작업 대기 중");
      const pct = Math.round((dev.progress || 0) * 100);
      const hasProgress = Boolean(dev.job_id && pct > 0);
      const curStep = dev.job_id ? (STEP_INDEX[dev.phase || ""] ?? -1) : -1;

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

    for (const card of wrap.querySelectorAll<HTMLElement>(".amr-card")) {
      card.onclick = () => {
        app.focusedAmr = app.focusedAmr === card.dataset.amr ? null : card.dataset.amr ?? null;
        renderAmrCards(state);
        if (app.focusedAmr) selectMapItem(app.focusedAmr);
        else closePopover();
      };
    }
    for (const btn of wrap.querySelectorAll<HTMLButtonElement>(".amr-fault-btn")) {
      btn.onclick = e => {
        e.stopPropagation();
        const id = btn.dataset.amr;
        if (id) toggleDeviceFault(id, !state.devices[id].fault);
      };
    }
  }

  function renderDispatchLog(state: ControlState) {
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
        .map(([oid, ocost]): [string,number] => [oid, Number(ocost) < 0 ? Math.max(0.1, Number(ocost) + bonusOffset) : Number(ocost)])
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

  function recordTrend(state: ControlState) {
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

    const pts = (key: keyof TrendEntry) => data.map((d, i) => {
      const x = padL + (plotW * i) / Math.max(1, data.length - 1);
      const y = padT + plotH * (1 - d[key] / maxY);
      return [x, y];
    });

    const drawSeries = (key: keyof TrendEntry, stroke: string, fill: string) => {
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

  function renderRestoreAndWait(state: ControlState) {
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

  function inspectStockEditsForAlerts(state: ControlState) {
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
   * 관제 API 통신 & 런처 연동
   * ============================================================================ */
  const sleep = (ms: number) => new Promise<void>(resolve => setTimeout(resolve,ms));

  async function apiRequest(url: string, method = "GET", payload: Record<string,unknown> | null = null): Promise<Partial<ControlState>> {
    const opts: RequestInit = {method, signal: AbortSignal.timeout(2500)};
    if (payload !== null) {
      opts.headers = {"Content-Type": "application/json"};
      opts.body = JSON.stringify(payload);
    }
    const res = await fetch(url, opts);
    if (!res.ok) {
      const body = await res.json().catch(() => null);
      throw new ControlRequestError(res.status,typeof body?.detail === "string" ? body.detail : "");
    }
    return res.json();
  }

  async function mutateControl(url: string, method: string, payload: Record<string,unknown>, successMsg = "") {
    if (app.pending) return;
    app.controlRev++;
    app.pending = true;
    try {
      const next = await apiRequest(url, method, payload);
      if (next && typeof next === "object") {
        if (!next.facilities && app.state?.facilities) next.facilities = app.state.facilities;
        app.state = controlState(next);
        renderAll(app.state);
      }
      if (successMsg) pushAlert(successMsg, "ok");
    } catch (err) {
      pushAlert(`요청 실패 (${errorMessage(err)})`, "err");
    } finally {
      app.pending = false;
      if (app.state) renderTopbar(app.state);
    }
  }

  async function sendStockEdit(action: "add" | "remove", pod: string, facility: string, port: string) {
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

  async function toggleDeviceFault(id: string, active: boolean) {
    if (app.demoMode) {
      if (!app.state?.devices[id]) return;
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
        if (!lifetime.signal.aborted && !app.demoMode && !app.pending && rev === app.controlRev) {
          app.serverConnected = true;
          app.state = controlState(next);
          renderAll(app.state);
        }
      } catch {
        if (!lifetime.signal.aborted && !app.demoMode && rev === app.controlRev) {
          app.serverConnected = false;
          setPill("pill-server", "st-server", "err", "끊김");
          $("btn-pause").disabled = true;
          // 관제가 아직 꺼져 있어도(시작 전) 지도 자체는 보이게: 설비·선반·시작 자리만 빈 상태로 그림
          if (!app.state && !app.offlineMapDrawn) {
            try { renderMap(controlState()); app.offlineMapDrawn = true; } catch (e) { console.warn("offline map", e); }
          }
        }
      }
    }
    later(pollControl, 750);
  }

  // 런처 폴링 (미연결 시 시작/정지·설정 컨트롤 비활성화 + 이유 표시)
  function renderLauncher(status: LauncherStatus | null) {
    const bar = $("launcher-bar");
    const online = status !== null;
    const busy = app.launcherRequest || Boolean(status?.operation);
    const error = status?.config.error;
    const statusText = error || (busy
      ? (status?.operation === "stop" ? "운전 정지 중" : "운전 요청 처리 중")
      : status?.config.state === "run" ? `운전 중 (${status.config.amrs}대)`
      : online ? "런처 연결됨" : "런처 미연결");
    bar.dataset.online = String(online);
    bar.dataset.busy = String(busy);
    bar.dataset.error = String(Boolean(error));
    $("launcher-state").textContent = statusText;
    $("btn-launch-start").disabled = !online || busy || app.demoMode;
    $("btn-launch-stop").disabled = !online || busy || app.demoMode;
    $("cfg-amrs").disabled = !online || busy;
    $("cfg-cap").disabled = !online || busy;
    $("cfg-parked").disabled = !online || busy;
    $("cfg-workers").disabled = !online || busy;
    $("cfg-gui").disabled = !online || busy;
    bar.title = statusText;
  }

  async function pollLauncher() {
    try {
      const res = await fetch(`${app.launcherUrl}/status`, {signal: AbortSignal.timeout(1500)});
      if (!res.ok) throw new Error();
      const status: LauncherStatus = await res.json();
      if (lifetime.signal.aborted) return;
      renderLauncher(status);
    } catch {
      if (lifetime.signal.aborted) return;
      renderLauncher(null);
    }
    later(pollLauncher, 3000);
  }

  async function callLauncher(path: "/start" | "/stop", body: {amrs?: number; capacity?: number; parked?: number; workers?: number; gui?: boolean} = {}) {
    if (app.demoMode || app.launcherRequest) return;
    app.launcherRequest = true;
    $("btn-launch-start").disabled = true;
    $("btn-launch-stop").disabled = true;
    try {
      const res = await fetch(`${app.launcherUrl}${path}`, {
        method: "POST",
        headers: {"Content-Type": "application/json"},
        body: JSON.stringify(body),
        signal: AbortSignal.timeout(4000),
      });
      if (!res.ok) {
        const body: { detail?: string } = await res.json();
        throw new Error(body.detail || `HTTP ${res.status}`);
      }
      const status: LauncherStatus = await res.json();
      app.launcherRequest = false;
      renderLauncher(status);
      pushAlert(path === "/start"
        ? `운전 시작 요청: 로봇 ${body.amrs}대 · 적재 ${body.capacity}개${body.parked ? ` · 충전소 ${body.parked}대` : ""}${body.workers ? ` · 작업자 ${body.workers}명` : ""}`
        : "운전 정지 요청을 런처로 보냈습니다.", "ok");
    } catch (error) {
      pushAlert(`운전 요청 실패 · ${error instanceof Error ? error.message : "런처 응답 없음"}`, "warn");
    } finally {
      app.launcherRequest = false;
    }
  }

  /* ============================================================================
   * ?demo=1 가짜 실시간 시뮬레이션 모드
   * ============================================================================ */
  function createDemoState(): ControlState {
    const facilities: ControlState["facilities"] = {};
    const facility_status: ControlState["facility_status"] = {};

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
        stock_add_ports: [...ports],
        stock_remove_pods: [], register_ports: [...ports],
        occupied: false, reserved_by: null, docked_by: null, pickup_pods: [],
        drop_ports: s.kind === "done_stocker" ? Object.fromEntries(ports.map(p => [p, ["S3","S4"]])) : {},
        arm_configured: true, process_status: null, process: null,
      };
    }

    // 초기 데모 Pod 배치
    const pods = {
      pod_01: "amr_2", pod_02: "s2", pod_03: "s4", pod_04: "amr_2",
      pod_05: "s2", pod_06: "s3", pod_07: "s1", pod_08: "tool2",
      pod_09: "s3", pod_10: "tool6", pod_11: "d1", pod_12: "d2",
    };
    const pod_slots = {
      pod_01: {facility:"amr_2", port:""}, pod_02: {facility:"s2", port:"Slot_4"},
      pod_03: {facility:"s4", port:"Slot_4"}, pod_04: {facility:"amr_2", port:""},
      pod_05: {facility:"s2", port:"Slot_5"}, pod_06: {facility:"s3", port:"Slot_4"},
      pod_07: {facility:"s1", port:"Slot_5"}, pod_08: {facility:"tool2", port:"LP1"},
      pod_09: {facility:"s3", port:"Slot_5"}, pod_10: {facility:"tool6", port:"LP0"},
      pod_11: {facility:"d1", port:"Slot_4"}, pod_12: {facility:"d2", port:"Slot_4"},
    };

    facility_status.s1.pods = {pod_07: "Slot_5"};
    facility_status.s3.pods = {pod_06:"Slot_4",pod_09:"Slot_5"};
    facility_status.s3.pickup_pods = ["pod_06","pod_09"];
    facility_status.s3.stock_remove_pods = ["pod_06","pod_09"];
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
    facility_status.d1.stock_remove_pods = ["pod_11"];
    facility_status.d2.stock_remove_pods = ["pod_12"];

    return {
      fleet: true, auto_dispatch: true, paused: false, running: true,
      bridge_online: true, isaac_online: true, stock_edit_online: true,
      map_profile: "dual", dispatch_mode: "eta", amr_capacity: 2,
      dispatch_wait: null, stock_edits: [], stock_restore: {status: "idle"},
      facilities, facility_status, pods, pod_slots,
      devices: {
        amr_1: {online:true, bridge_online:true, fault:false, enabled:true, job_id:"demo1", phase:"to_tool", pod:"pod_06", source:"s4", destination:"tool3", station:"tool3_dock", progress:0.62, carrying:[], ready_for_trip:false},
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

  function demoAddPod(pod: string, facility: string, port: string, quiet = false) {
    if (!app.state) return;
    const fs = app.state.facility_status[facility];
    if (!fs || Object.values(fs.pods).includes(port)) return;
    fs.pods[pod] = port;
    fs.occupied = true;
    if (!fs.pickup_pods.includes(pod)) fs.pickup_pods.push(pod);
    if (!fs.stock_remove_pods.includes(pod)) fs.stock_remove_pods.push(pod);
    fs.stock_add_ports = fs.stock_add_ports.filter(p => p !== port);
    app.state.pods[pod] = facility;
    app.state.pod_slots[pod] = {facility, port};
    if (!quiet) pushAlert(`[데모] Pod 추가됨: ${pod} → ${facility}/${port}`, "ok");
  }

  function demoRemovePod(pod: string, facility: string, quiet = false) {
    if (!app.state) return;
    const fs = app.state.facility_status[facility];
    if (!fs) return;
    const port = fs.pods[pod];
    delete fs.pods[pod];
    fs.occupied = Boolean(Object.keys(fs.pods).length);
    fs.pickup_pods = fs.pickup_pods.filter(p => p !== pod);
    fs.stock_remove_pods = fs.stock_remove_pods.filter(p => p !== pod);
    if (port && !fs.stock_add_ports.includes(port)) fs.stock_add_ports.push(port);
    delete app.state.pods[pod];
    delete app.state.pod_slots[pod];
    if (!quiet) pushAlert(`[데모] Pod 제거됨: ${pod} (${facility})`, "info");
  }

  function setDemoTool(id: string, phase: ToolPhase, pod: string) {
    if (!app.state) return;
    const info = app.state.facility_status[id];
    const ports = app.state.facilities[id]?.process_ports;
    if (!info || !ports) return;
    for (const entry of Object.keys(info.pods)) demoRemovePod(entry,id,true);
    info.process_status = phase;
    info.process = phase === "available" ? null : {pod,phase};
    info.drop_ports = phase === "available" ? {[ports.input]:["S3","S4"]} : {};
    if (phase !== "available") {
      const port = phase === "awaiting_pickup" ? ports.output : ports.input;
      demoAddPod(pod,id,port,true);
      info.pickup_pods = phase === "awaiting_pickup" ? [pod] : [];
    }
  }

  function startDemoTransport({source,target}: TransportProgram) {
    if (!app.demoMode || !app.state || app.state.paused) {
      pushAlert("데모 모드에서 라인을 재개한 뒤 운반 시연을 시작하세요.","warn");
      return null;
    }
    const stock = app.state.facility_status[source.facility];
    const tool = app.state.facility_status[target.facility];
    let pod = Object.entries(stock.pods).find(([,port]) => port === source.port)?.[0];
    const last = app.lastDemoTransport;
    if (!pod && last && Object.keys(tool.pods).length === 1 && tool.pods[last] === target.port) {
      setDemoTool(target.facility,"available",last);
      demoAddPod(last,source.facility,source.port,true);
      pod = last;
    }
    if (!pod || Object.keys(tool.pods).length) {
      pushAlert(`운반 시연에는 ${source.facility}/${source.port}의 Pod와 빈 ${target.facility}가 필요합니다.`,"warn");
      return null;
    }
    return pod;
  }

  function showDemoTransportPhase({source,target}: TransportProgram, pod: string, frame: TransportFrame) {
    if (!app.state) return;
    const dev = app.state.devices.amr_1;
    const phase = ["loading","loading","to_tool","unloading"][frame.stage];
    const completed = frame.payload === "target";
    Object.assign(dev,{job_id:completed ? "" : "transport-demo",phase:completed ? "idle" : phase,
      pod:completed ? "" : pod,source:source.facility,destination:target.facility,station:`${target.facility}_dock`,
      ready_for_trip:completed,progress:0,carrying:frame.payload === "rack" ? [pod] : []});
    app.state.nav_pose.amr_1 = [...frame.pose];
    if (frame.payload === "pickup") {
      demoRemovePod(pod,source.facility,true);
      app.state.pods[pod] = "amr_1";
      app.state.pod_slots[pod] = {facility:"amr_1",port:"S4"};
    }
    if (completed) {
      setDemoTool(target.facility,"awaiting_intake",pod);
      app.lastDemoTransport = pod;
      pushAlert(`[데모] ${pod} 하역 완료 · ${target.facility}/${target.port}`,"ok");
    }
    renderAll(app.state);
  }

  function stepDemo() {
    if (!app.demoMode || !app.state || app.state.paused) return;
    const targets = {amr_1: [-2.78, 6.3], amr_2: [-2.98, 13.25], amr_4: [0.9, 16.0]};
    for (const [id, tgt] of Object.entries(targets)) {
      const dev = app.state.devices[id];
      if (!dev || dev.fault || (id === "amr_1" && controlMap?.isTransporting())) continue;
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
        const homes: Record<string,Point2> = {amr_1:[3.2,9.8],amr_2:[0.2,15.8],amr_4:[3.2,4.5]};
        const home = homes[id];
        p[0] = home[0]; p[1] = home[1];
        dev.progress = 0.08;
      }
    }
    renderAll(app.state);
  }

  function toggleDemoMode(force: boolean | null = null) {
    if (force === null && (app.pending || app.batchRunning)) {
      pushAlert("진행 중인 관제 요청이 끝난 뒤 모드를 전환하세요.","warn");
      return;
    }
    app.demoMode = force !== null ? force : !app.demoMode;
    app.controlRev++;
    cancelTripPick();
    closePopover();
    app.selectedSlots.clear();
    app.lastDemoTransport = null;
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
      app.state = null;
      app.serverConnected = false;
      renderAll(controlState());
      pushAlert("실제 관제 서버 모드로 전환했습니다.", "info");
    }
  }

  /* ============================================================================
   * 초기화 및 이벤트 바인딩
   * ============================================================================ */
  function init() {
    const loadMap = mapMode === "2d"
      ? import("./features/map-2d")
      : import("./features/viewer3d/control-map");
    loadMap.then(({mountControlMap}) => mountControlMap({
      selectItem:selectMapItem, selectSlot:selectMapSlot, selectPod:selectMapPod,
      direction:(x,y) => { $("coord-readout").textContent = `X ${x.toFixed(2)} · Y ${y.toFixed(2)} m`; },
      root,
      startTransport:startDemoTransport, transportPhase:showDemoTransportPhase,
      closeSelection: closePopover,
      selectHome: count => {
        const selector = $("cfg-amrs");
        if (selector.disabled) return;
        selector.value = String(count);
        const note = Object.keys(app.state?.devices ?? {}).length ? " · 재시작 후 적용됩니다." : "";
        pushAlert(`로봇 대수를 ${count}대로 설정했습니다.${note}`, "info");
      },
    })).then(map => {
      if (lifetime.signal.aborted) {
        map.dispose();
        return;
      }
      controlMap = map;
      renderMap();
    }).catch(error => {
      if (lifetime.signal.aborted) return;
      $("loading").textContent = "지도를 열지 못했습니다. " + errorMessage(error);
    });

    // 시계
    const tickClock = () => { $("sys-clock").textContent = nowTime(); };
    tickClock();
    clock = setInterval(tickClock, 1000);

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
    for (const btn of root.querySelectorAll<HTMLButtonElement>(".seg-btn")) {
      btn.onclick = () => {
        app.clickMode = btn.dataset.mode === "multi" ? "multi" : "single";
        for (const b of root.querySelectorAll<HTMLButtonElement>(".seg-btn")) b.classList.toggle("active", b === btn);
      };
    }

    // 팝오버 닫기 / 수동 운반 취소
    $("pop-close").onclick = closePopover;
    $("btn-cancel-trip").onclick = cancelTripPick;
    document.addEventListener("keydown", e => {
      if (e.key === "Escape") { closePopover(); cancelTripPick(); }
    },{signal:lifetime.signal});

    // 일괄 추가 프리셋 & 실행
    $("btn-pick-verified").onclick = () => {
      for (const fac of ["s1", "s2", "s3", "s4"]) {
        const occ = new Set(Object.values(app.state?.facility_status?.[fac]?.pods || {}));
        for (const port of ["Slot_4", "Slot_5", "Slot_6"]) {
          if (!occ.has(port)) app.selectedSlots.set(`${fac}:${port}`, {facility: fac, port});
        }
      }
      renderBatchPanel();
      if (app.state) renderMap(app.state);
    };
    $("btn-pick-s14").onclick = () => {
      for (const fac of ["s1", "s2", "s3", "s4"]) pickShelfEmptySlots(fac, 1);
    };
    $("btn-batch-clear").onclick = () => {
      app.selectedSlots.clear();
      renderBatchPanel();
      if (app.state) renderMap(app.state);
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
      parked: Number($("cfg-parked").value),
      workers: Number($("cfg-workers").value),
      gui: $("cfg-gui").checked,
    });
    $("btn-launch-stop").onclick = () => callLauncher("/stop", {});

    if (app.demoMode) toggleDemoMode(true);
    pollControl();
    pollLauncher();
  }

  init();
  return () => {
    lifetime.abort();
    for (const id of scheduled) clearTimeout(id);
    scheduled.clear();
    clearInterval(clock);
    if (app.demoSim !== null) clearInterval(app.demoSim);
    controlMap?.dispose();
  };
}
