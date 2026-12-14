"use strict";

// 서버 위치 ID를 한국어 표시 이름으로 바꿉니다. API 응답의 ID 자체는 그대로 유지합니다.
const locations = {stocker: "스토커 s3", tool_1: "장비 tool1"};
const phases = {
  to_stocker: "스토커 이동", loading: "적재", to_tool: "장비 이동",
  arrived_loaded: "장비 도착 · 랙 적재 유지", load_failed: "적재 실패 · 확인 필요",
  unloading: "하역", unload_failed: "하역 실패 · 확인 필요",
  blocked: "이전 작업 · 확인 필요",
};
const connection = document.querySelector("#connection");
const pause = document.querySelector("#pause");
const message = document.querySelector("#message");
const flow = new Map();
const devices = new Map();
let state;

function podLabel(id) {
  return id.startsWith("pod_test_") ? "T" + id.slice(9, 15) : "P" + id.slice(-2);
}
// 제어 요청 처리 중에 추가 입력과 상태 폴링이 화면을 덮어쓰는 것을 막습니다.
let pending = false;
let serverConnected = false;
let controlRevision = 0;

// 재고 카드와 장치 행을 먼저 만들고 이후 상태가 바뀔 때 기존 요소의 값만 갱신합니다.
for (const [id, label] of Object.entries(locations)) {
  const card = document.createElement("article");
  const heading = document.createElement("h3");
  const summary = document.createElement("strong");
  const list = document.createElement("span");
  heading.textContent = label;
  summary.textContent = "—";
  const edit = document.createElement("div");
  edit.className = "inventory-controls";
  const remove = document.createElement("button");
  const add = document.createElement("button");
  remove.textContent = "−1";
  add.textContent = "+1";
  remove.setAttribute("aria-label", label + " 테스트 Pod 한 개 제거");
  add.setAttribute("aria-label", label + " 테스트 Pod 한 개 추가");
  add.disabled = remove.disabled = true;
  const url = "/api/inventory/stages/" + id + "/adjustments";
  add.onclick = () => mutate(url, "POST", {delta: 1});
  remove.onclick = () => mutate(url, "POST", {delta: -1});
  edit.append(remove, add);
  card.append(heading, summary, list, edit);
  document.querySelector("#flow").append(card);
  flow.set(id, {summary, list, add, remove});
}

function addDevice(id) {
  const name = "FABMOVER " + id.replace(/^amr_/, "");
  const row = document.querySelector("#devices").insertRow();
  row.insertCell().textContent = name;
  const status = row.insertCell();
  const pod = row.insertCell();
  const route = row.insertCell();
  const meter = document.createElement("progress");
  const percent = document.createElement("span");
  meter.max = 100;
  meter.setAttribute("aria-label", name + " 진행률");
  row.insertCell().append(meter, percent);
  const button = document.createElement("button");
  button.textContent = "장애 주입";
  button.disabled = true;
  button.onclick = () => toggle("/api/control/devices/" + id + "/test-fault", !state.devices[id].fault);
  row.insertCell().append(button);
  devices.set(id, {status, pod, route, meter, percent, button});
}

// 서버 스냅샷을 화면 상태의 기준으로 사용합니다. 제어 버튼은 브리지 연결 여부와 요청 진행 상태를 반영합니다.
function render(next) {
  state = next;
  connection.textContent = next.bridge_online
    ? (next.paused ? "라인 보류 중" : "브리지 연결됨")
    : "브리지 연결 대기";
  connection.dataset.online = next.bridge_online;
  pause.textContent = next.paused ? "운전 재개" : "일시정지";
  pause.disabled = pending || !serverConnected || !next.bridge_online;
  renderOperations(next);
  for (const id of Object.keys(next.devices)) {
    if (!devices.has(id)) addDevice(id);
  }
  for (const [id, card] of next.fleet ? [] : flow) {
    const pods = Object.keys(next.pods).filter(pod => next.pods[pod] === id);
    const info = next.inventory[id];
    card.summary.textContent = pods.length + " / " + info.capacity;
    card.list.textContent = pods.length ? pods.map(podLabel).join(" · ") : "—";
    card.list.title = pods.join(", ");
    // 도착 예약은 실제 수량에 포함되지 않지만 새로 넣을 수 있는 자리를 차지합니다.
    card.add.disabled = pending || !serverConnected || pods.length + info.reserved >= info.capacity;
    card.remove.disabled = pending || !serverConnected || info.removable === 0;
  }
  for (const [id, row] of devices) {
    const device = next.devices[id];
    if (!device) continue;
    // 시험 장애, 연결 대기, 실행 허가, 작업 배정 순으로 확인해 장치 상태를 표시합니다.
    row.status.textContent = device.fault ? "시험 장애" : !device.online ? "연결 대기"
      : device.enabled ? "실행 중" : device.job_id ? "보류 중" : "대기";
    row.status.dataset.fault = device.fault;
    row.pod.textContent = device.pod ? podLabel(device.pod) : "—";
    // 진행 중인 적재 단계와 결과를 함께 표시해 실패 원인을 확인할 수 있습니다.
    const detail = device.load_feedback?.phase || device.load_result?.unload_result?.reasons?.join(", ") || device.load_result?.reasons?.join(", ") || "";
    const rack = device.load_result?.loaded_slots?.join(", ");
    row.route.textContent = [next.fleet && device.job_id && device.source + " → " + device.destination, phases[device.phase], detail, rack && "랙 " + rack].filter(Boolean).join(" · ") || "—";
    row.meter.value = Math.round(device.progress * 100);
    row.percent.textContent = device.job_id ? row.meter.value + "%" : "—";
    row.button.disabled = pending || !serverConnected || !next.bridge_online;
    row.button.textContent = device.fault ? "장애 해제" : "장애 주입";
  }
}

const registration = document.querySelector("#pod-register");
const trip = document.querySelector("#fleet-trip");
const facilityCards = new Map();

function setOptions(select, choices) {
  const previous = select.value;
  const signature = JSON.stringify(choices);
  if (select.dataset.options === signature) return;
  select.dataset.options = signature;
  select.replaceChildren(...choices.map(([value, label]) => new Option(label, value)));
  if (choices.some(([value]) => value === previous)) select.value = previous;
}

function renderOperations(next) {
  if (!next.fleet) return;
  document.querySelector("#mode").textContent = "ROS 2 · 다중 AMR 관제";
  document.querySelector("#legacy-help").hidden = true;
  document.querySelector("#fleet-operations").hidden = false;
  const facilities = Object.entries(next.facilities);
  if (!facilityCards.size) {
    document.querySelector("#flow").replaceChildren();
    for (const [id, item] of facilities) {
      const card = document.createElement("article");
      const heading = document.createElement("h3");
      const label = item.kind === "stocker" ? "스토커 " : "장비 ";
      heading.textContent = label + id;
      const contents = document.createElement("span");
      card.append(heading, contents);
      document.querySelector("#flow").append(card);
      facilityCards.set(id, contents);
    }
  }
  for (const [id, contents] of facilityCards) {
    const slots = Object.entries(next.pod_slots).filter(([, where]) => where.facility === id);
    contents.textContent = slots.map(([pod, where]) => pod + " · " + where.port).join(" / ") || "등록된 Pod 없음";
  }
  const ports = id => (next.facilities[id]?.stops || []).flatMap(stop => stop.picks);
  setOptions(registration.elements.facility, facilities.map(([id]) => [id, id]));
  setOptions(registration.elements.port, ports(registration.elements.facility.value).map(x => [x.team_port, x.team_port]));
  setOptions(trip.elements.device, Object.entries(next.devices).filter(([, d]) => d.online && d.unload_ready && !d.fault && !d.job_id).map(([id]) => [id, id]));
  const assigned = new Set(Object.values(next.devices).filter(d => d.job_id).map(d => d.pod));
  setOptions(trip.elements.pod, Object.entries(next.pod_slots).filter(([pod, where]) =>
    where.port && !assigned.has(pod)).map(([id, where]) => [id, id + " · " + where.facility + "/" + where.port]));
  const here = next.pod_slots[trip.elements.pod.value];
  // 현재 팔은 장비에서 집을 포트를 지정할 수 없어 Pod가 들어 있는 장비에는 추가 하역을 지시하지 않습니다.
  const occupied = new Set(Object.values(next.pod_slots).map(where => where.facility));
  setOptions(trip.elements.destination, facilities.filter(([id, f]) =>
    f.kind === "process_tool" && id !== here?.facility && !occupied.has(id)).map(([id]) => [id, id]));
  setOptions(trip.elements.port, ports(trip.elements.destination.value).map(p => [p.team_port, p.team_port]));
  const pick = here && ports(here.facility).find(p => p.team_port === here.port);
  setOptions(trip.elements.rack_slot, (pick?.rack_slots || []).map(slot => [slot, slot]));
  registration.querySelector("button").disabled = pending || !serverConnected;
  trip.querySelector("button").disabled = pending || !serverConnected || next.paused || !next.bridge_online ||
    [...trip.querySelectorAll("select")].some(select => !select.value);
}

for (const [form, path] of [[registration, "pods"], [trip, "trips"]]) {
  form.addEventListener("change", () => { if (state) renderOperations(state); });
  form.addEventListener("submit", async event => {
    event.preventDefault();
    await mutate("/api/control/fleet/" + path, "POST", Object.fromEntries(new FormData(form)));
  });
}

// 서버가 응답하지 않을 때 화면 갱신이 무한히 기다리지 않도록 개별 요청 시간을 제한합니다.
async function request(url, options) {
  const response = await fetch(url, {...options, signal: AbortSignal.timeout(2500)});
  if (!response.ok) {
    const body = await response.json().catch(() => null);
    const error = new Error("HTTP " + response.status);
    error.detail = typeof body?.detail === "string" ? body.detail : "";
    throw error;
  }
  return response.json();
}

function toggle(url, active) {
  return mutate(url, "PUT", {active});
}

async function mutate(url, method, payload) {
  if (pending || !serverConnected) return;
  ++controlRevision;
  pending = true;
  render(state);
  try {
    render(await request(url, {
      method, headers: {"Content-Type":"application/json"},
      body: JSON.stringify(payload),
    }));
    message.textContent = "";
  // 제어 요청의 응답이 끊겨도 서버에서 이미 적용되었을 수 있습니다. 같은 요청을 자동 재전송하지 않고 다음 상태 조회를 기다립니다.
  } catch (error) {
    message.textContent = error.detail || "제어 요청의 응답을 받지 못했습니다. 화면에서 적용 상태를 확인하세요.";
  } finally {
    pending = false;
    render(state);
  }
}

pause.onclick = () => toggle("/api/control/line-paused", !state.paused);

// 직전 상태 조회가 끝난 뒤 다음 조회를 예약해 서버가 느릴 때 요청이 계속 쌓이지 않게 합니다.
async function poll() {
  const revision = controlRevision;
  try {
    if (!pending) {
      const next = await request("/api/control/overview");
      if (!pending && revision === controlRevision) {
        serverConnected = true;
        render(next);
      }
    }
  } catch {
    if (revision !== controlRevision) return;
    serverConnected = false;
    connection.textContent = "서버 연결 끊김";
    connection.dataset.online = false;
    pause.disabled = true;
    for (const row of devices.values()) row.button.disabled = true;
    trip.querySelector("button").disabled = true;
    registration.querySelector("button").disabled = true;
    for (const card of flow.values()) card.add.disabled = card.remove.disabled = true;
  } finally {
    setTimeout(poll, 750);
  }
}
poll();
