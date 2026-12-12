"use strict";

// 서버 위치 ID를 한국어 표시 이름으로 바꿉니다. API 응답의 ID 자체는 그대로 유지합니다.
const locations = {
  stocker: "스토커", tool_1: "Tool 1", tool_2: "Tool 2",
  tool_3: "Tool 3", shipping: "출하 버퍼",
};
const names = {tool_1: "Tool 1", tool_2: "Tool 2", tool_3: "Tool 3", amr_1: "AMR 1", amr_2: "AMR 2", oht_1: "OHT 1"};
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

for (const [id, name] of Object.entries(names)) {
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
  pause.disabled = pending || !next.bridge_online;
  for (const [id, card] of flow) {
    const pods = Object.keys(next.pods).filter(pod => next.pods[pod] === id);
    const info = next.inventory[id];
    card.summary.textContent = pods.length + " / " + info.capacity;
    card.list.textContent = pods.length ? pods.map(podLabel).join(" · ") : "—";
    card.list.title = pods.join(", ");
    // 도착 예약은 실제 수량에 포함되지 않지만 새로 넣을 수 있는 자리를 차지합니다.
    card.add.disabled = pending || pods.length + info.reserved >= info.capacity;
    card.remove.disabled = pending || info.removable === 0;
  }
  for (const [id, row] of devices) {
    const device = next.devices[id];
    // 시험 장애, 연결 대기, 실행 허가, 작업 배정 순으로 확인해 장치 상태를 표시합니다.
    row.status.textContent = device.fault ? "시험 장애" : !device.online ? "연결 대기"
      : device.enabled ? "실행 중" : device.job_id ? "보류 중" : "대기";
    row.status.dataset.fault = device.fault;
    row.pod.textContent = device.pod ? podLabel(device.pod) : "—";
    row.route.textContent = device.source === device.destination
      ? (device.source ? locations[device.source] + " 가공" : "—")
      : locations[device.source] + " → " + locations[device.destination];
    // 일반 반송과 부족 공정 보충을 장치 표에서 구분합니다.
    if (device.job_id && device.transport_policy) {
      row.status.textContent += device.transport_policy === "regular" ? " · 일반 반송" : " · 보충";
    }
    row.meter.value = Math.round(device.progress * 100);
    row.percent.textContent = device.job_id ? row.meter.value + "%" : "—";
    row.button.disabled = pending || !next.bridge_online;
    row.button.textContent = device.fault ? "장애 해제" : "장애 주입";
  }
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
  if (pending) return;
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
  try {
    if (!pending) {
      const next = await request("/api/control/overview");
      if (!pending) render(next);
    }
  } catch {
    connection.textContent = "서버 연결 끊김";
    connection.dataset.online = false;
    pause.disabled = true;
    for (const row of devices.values()) row.button.disabled = true;
    for (const card of flow.values()) card.add.disabled = card.remove.disabled = true;
  } finally {
    setTimeout(poll, 750);
  }
}
poll();
