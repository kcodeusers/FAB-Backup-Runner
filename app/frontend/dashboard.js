"use strict";

// 서버 위치 ID를 한국어 표시 이름으로 바꿉니다. API 응답의 ID 자체는 그대로 유지합니다.
const locations = {stocker: "스토커 s3", tool_1: "장비 tool1"};
const phases = {
  to_stocker: "스토커 이동", loading: "적재", to_tool: "도착 설비 이동",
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
  // 전체 조회에 들어 있는 설비 목록을 제어 버튼의 단축 응답에서도 유지합니다.
  const compact = !next.facilities;
  if (compact && state?.facilities) next.facilities = state.facilities;
  if (!next.map_profile) next.map_profile = compact ? (state?.map_profile || "legacy") : "legacy";
  state = next;
  const connected = Object.values(next.devices).filter(d => d.bridge_online).length;
  connection.textContent = next.paused ? "라인 보류 중" : next.fleet
    ? "브리지 " + connected + " / " + Object.keys(next.devices).length + " 연결"
    : next.bridge_online ? "브리지 연결됨" : "브리지 연결 대기";
  if (!serverConnected) connection.textContent = "서버 상태 재확인 중";
  connection.dataset.online = serverConnected && next.bridge_online;
  pause.textContent = next.paused ? "운전 재개" : "일시정지";
  const restoreState = next.stock_restore?.status;
  pause.disabled = pending || !serverConnected ||
    (!next.bridge_online && restoreState !== "awaiting_operator") ||
    (next.paused && Boolean(next.stock_restore?.blocked));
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
    row.status.textContent = device.fault ? "시험 장애"
      : next.fleet && !device.bridge_online ? "브리지 연결 대기"
      : !device.online ? "이동·적재 서버 대기"
      : device.enabled ? "실행 중" : device.job_id ? "보류 중"
      : next.fleet && !device.unload_ready ? "하역 서버 대기"
      : next.fleet && device.docked_at ? "도킹 · " + device.docked_at : "대기";
    row.status.dataset.fault = device.fault;
    row.pod.textContent = device.pod ? (next.fleet ? device.pod : podLabel(device.pod)) : "—";
    // 진행 중인 적재 단계와 결과를 함께 표시해 실패 원인을 확인할 수 있습니다.
    const detail = device.load_feedback?.phase || device.load_result?.unload_result?.reasons?.join(", ") || device.load_result?.reasons?.join(", ") || "";
    const rack = device.load_result?.loaded_slots?.join(", ");
    row.route.textContent = [next.fleet && device.job_id && device.source + " → " + device.destination, phases[device.phase], detail, rack && "랙 " + rack].filter(Boolean).join(" · ") || "—";
    row.meter.value = Math.round(device.progress * 100);
    row.percent.textContent = device.job_id ? row.meter.value + "%" : "—";
    row.button.disabled = pending || !serverConnected || !(next.fleet ? device.bridge_online : next.bridge_online);
    row.button.textContent = device.fault ? "장애 해제" : "장애 주입";
  }
}

const registration = document.querySelector("#pod-register");
const trip = document.querySelector("#fleet-trip");
const stockAdd = document.querySelector("#stock-add");
const stockRemove = document.querySelector("#stock-remove");
const stockOperations = document.querySelector("#stock-operations");
const stockRestore = document.querySelector("#stock-restore");
const facilityCards = new Map();
const processLabels = {
  available: "투입 가능", awaiting_intake: "인수 대기", processing: "작업 중",
  awaiting_pickup: "회수 대기", recovering: "회수 중", needs_confirmation: "공정 상태 확인 필요",
  not_configured: "공정 미연동",
};
const facilityLabels = {stocker: "미완 스토커", process_tool: "공정 장비", done_stocker: "완료 스토커", charger: "충전 구역"};

function setOptions(select, choices) {
  const previous = select.value;
  const signature = JSON.stringify(choices);
  if (select.dataset.options === signature) return;
  select.dataset.options = signature;
  // 상태가 변해 선택이 무효가 되면 다른 AMR·Pod·목적지가 자동 선택되지 않게 합니다.
  select.replaceChildren(new Option("선택", ""), ...choices.map(([value, label]) => new Option(label, value)));
  if (choices.some(([value]) => value === previous)) select.value = previous;
}

function supportsFleetOperations(next) {
  const object = value => value !== null && typeof value === "object" && !Array.isArray(value);
  return object(next.facility_status) && object(next.pod_slots) &&
    Object.keys(next.facilities).every(id => {
      const info = next.facility_status[id];
      return object(info) && Array.isArray(info.ports) && Array.isArray(info.register_ports) &&
        Array.isArray(info.pickup_pods) && object(info.pods) && typeof info.occupied === "boolean";
    }) && Object.values(next.devices).every(device => typeof device.ready_for_trip === "boolean");
}

function renderStockEdits(next) {
  const compatible = next.facility_status && Object.values(next.facility_status).every(info =>
    Array.isArray(info.stock_add_ports) && Array.isArray(info.stock_remove_pods));
  stockOperations.hidden = !next.fleet || !Array.isArray(next.stock_edits) ||
    !["dual", "mirror_west"].includes(next.map_profile) || !compatible;
  if (stockOperations.hidden) {
    stockAdd.querySelector("button").disabled = stockRemove.querySelector("button").disabled = true;
    stockRestore.hidden = stockRestore.disabled = true;
    return;
  }

  const facilities = Object.entries(next.facility_status);
  setOptions(stockAdd.elements.facility, facilities.filter(([, info]) => info.stock_add_ports.length)
    .map(([id, info]) => [id, facilityLabels[info.kind] + " " + id]));
  const target = next.facility_status[stockAdd.elements.facility.value];
  setOptions(stockAdd.elements.port, (target?.stock_add_ports || []).map(port =>
    [port, target.storage_only_ports?.includes(port) ? port + " · 보관 전용" : port]));
  setOptions(stockRemove.elements.pod, facilities.flatMap(([id, info]) =>
    info.stock_remove_pods.map(pod => [pod, pod + " · " + id + "/" + info.pods[pod]])));
  const disabled = pending || !serverConnected || !next.stock_edit_online;
  stockAdd.querySelector("button").disabled = disabled || !stockAdd.elements.port.value;
  stockRemove.querySelector("button").disabled = disabled || !stockRemove.elements.pod.value;

  const status = document.querySelector("#stock-status");
  const latest = next.stock_edits[0];
  const label = latest && (latest.pod + " · " + latest.facility + "/" + latest.port + " · "
    + ({add: "추가", remove: "제거", register: "기존 위치 확인"}[latest.action]));
  status.textContent = latest?.binding_changed && latest.status === "pending"
    ? label + " · 정차표 변경: 장면 대조 후 복구가 필요합니다."
    : latest ? label + " " + ({
    pending: "확인 대기", applied: "완료", rejected: "거부 · " + latest.reason,
  })[latest.status] + (next.stock_edit_online ? "" : " · Isaac 재고 편집 연결 대기")
    : next.stock_edit_online ? "" : "Isaac 재고 편집 연결 대기";
  const restore = next.stock_restore;
  stockRestore.hidden = restore?.status !== "awaiting_operator";
  stockRestore.disabled = pending || !serverConnected || !restore?.can_start;
  const restoreText = {
    awaiting_operator: "새 Isaac 장면 대기 · 라인 보류 후 이전 장면 종료와 저장 재고 복원을 승인하세요.",
    pending: "Isaac 재고 복원 및 칸별 확인 대기",
    applied: next.paused ? "저장 재고와 Isaac 장면 일치 · 운전 재개 가능" : "저장 재고와 Isaac 장면 일치",
    mismatch: "DB·장면 불일치 · 배차 보류",
  }[restore?.status];
  document.querySelector("#stock-restore-status").textContent = [restoreText, restore?.reason].filter(Boolean).join(" · ");
}

stockRestore.onclick = () => {
  if (stockRestore.disabled) return;
  const {previous_scene_id, scene_id} = state.stock_restore;
  return mutate("/api/control/fleet/scene-restoration", "POST",
    {previous_scene_id, scene_id, previous_scene_stopped: true});
};

function renderOperations(next) {
  if (!next.facilities) return;
  renderStockEdits(next);
  document.querySelector("#mode").textContent = next.auto_dispatch ? "ROS 2 · 자동 공급·회수"
    : next.fleet ? "ROS 2 · 다중 AMR 관제" : "ROS 2 · 모사 운전";
  document.querySelector("#legacy-help").hidden = Boolean(next.fleet);
  document.querySelector("#flow").hidden = Boolean(next.fleet);
  document.querySelector("#fleet-operations").hidden = false;
  const mirror = ["dual", "mirror_west"].includes(next.map_profile);
  const mapImage = document.querySelector("#facility-map-image");
  const mapSource = mirror ? "/fab_dual_ports.png" : "/fab_station_labels_v1.png";
  if (mapImage.getAttribute("src") !== mapSource) {
    mapImage.src = mapSource;
    mapImage.alt = mirror ? "두 섹터 실습맵의 공정 장비와 투입·배출 포트" : "기존 실습맵의 스토커 및 장비 배치";
    mapImage.width = mirror ? 1935 : 1530;
    mapImage.height = mirror ? 954 : 2040;
  }
  mapImage.dataset.mapProfile = next.map_profile || "legacy";
  const compatible = Boolean(next.fleet && supportsFleetOperations(next));
  const order = {stocker: 0, process_tool: 1, done_stocker: 2, charger: 3};
  const facilities = Object.entries(compatible ? next.facility_status : next.facilities).sort(([a, itemA], [b, itemB]) =>
    (order[itemA.kind] ?? 4) - (order[itemB.kind] ?? 4) || a.localeCompare(b));
  const catalog = document.querySelector("#facility-catalog");
  const layout = JSON.stringify(facilities.map(([id, info]) => [id, info.kind]));
  if (catalog.dataset.layout !== layout) {
    catalog.dataset.layout = layout;
    catalog.replaceChildren();
    facilityCards.clear();
    for (const [id, item] of facilities) {
      const card = document.createElement("article");
      const heading = document.createElement("h3");
      heading.textContent = (facilityLabels[item.kind] || "설비") + " " + id;
      const availability = document.createElement("p");
      availability.className = "facility-status";
      const contents = document.createElement("span");
      const ports = next.facilities[id].process_ports;
      if (ports) {
        const directions = document.createElement("p");
        directions.textContent = `투입 ${ports.input} · 배출·회수 ${ports.output}`;
        card.append(heading, directions, availability, contents);
      } else {
        card.append(heading, availability, contents);
      }
      catalog.append(card);
      facilityCards.set(id, {availability, contents});
    }
  }
  for (const [id, {availability, contents}] of facilityCards) {
    const info = compatible ? next.facility_status[id] : null;
    if (next.facilities[id].kind === "charger") {
      availability.textContent = "충전 위치";
      contents.textContent = "자동 충전 미연동";
      continue;
    }
    if (!info || info.arm_configured === false) {
      availability.textContent = "설비 등록됨";
      contents.textContent = mirror && !next.facilities[id].stops.length ? "작업 칸 미연결" : "물리 칸 상태 미연동";
      continue;
    }
    const reservation = info.reserved_by && (info.inventory_status === "pickup_reserved"
      ? "픽업 예약됨 · " + info.reserved_by : "예약 " + info.reserved_by);
    const holds = [reservation, info.docked_by && "도킹 " + info.docked_by,
      ({pending: "Isaac 확인 대기", mismatch: "DB·장면 불일치", no_pickup: "픽업 가능 재고 0"}[info.inventory_status]
        || (info.stock_edit_pending && "재고 변경 확인 대기"))].filter(Boolean);
    const process = processLabels[info.process_status];
    availability.textContent = [process, ...holds].filter(Boolean).join(" · ") ||
      (info.occupied ? "Pod 있음" : "비어 있음");
    contents.dataset.podStage = info.process_status === "awaiting_pickup" || info.kind === "done_stocker" ? "done"
      : info.process_status === "awaiting_intake" || info.kind === "stocker" ? "raw" : "";
    contents.textContent = info.process_status === "processing" && info.process
      ? info.process.pod + " · 가공 중"
      : Object.entries(info.pods).map(([pod, port]) => pod + " · " + port).join(" / ") ||
        (info.occupied ? "이동 중 또는 위치 확인 필요" : "등록된 Pod 없음");
  }
  const choices = values => values.map(value => [value, value]);
  if (!next.fleet) {
    setOptions(trip.elements.device, choices(Object.keys(next.devices)));
    registration.querySelector("button").disabled = true;
    trip.querySelector("button").disabled = true;
    document.querySelector("#fleet-trip-hint").textContent =
      "현재는 모사 운전입니다. 물리 칸 등록과 직접 배차는 다중 AMR 모드에서 사용할 수 있습니다.";
    return;
  }
  // 이전 fleet 서버로 돌아가도 공통 제어는 유지하고 새 운반 계약이 필요한 폼만 차단합니다.
  if (!compatible) {
    for (const form of [registration, trip]) {
      for (const select of form.querySelectorAll("select")) setOptions(select, []);
      form.querySelector("button").disabled = true;
    }
    document.querySelector("#fleet-trip-hint").textContent =
      "서버의 운반 응답 형식이 호환되지 않습니다. 서버에 맞는 화면을 다시 열어 주세요.";
    return;
  }
  const dropPorts = id => {
    const info = next.facility_status[id];
    if (!info) return {};
    return info.drop_ports ?? (info.kind === "process_tool" && !info.occupied
      ? Object.fromEntries(info.ports.map(port => [port, ["S1", "S2", "S3", "S4"]])) : {});
  };
  const registerPorts = id => next.facility_status[id]?.register_ports || [];
  setOptions(registration.elements.facility, choices(facilities.filter(([, info]) => info.register_ports.length).map(([id]) => id)));
  setOptions(registration.elements.port, choices(registerPorts(registration.elements.facility.value)));

  setOptions(trip.elements.device, choices(Object.keys(next.devices).filter(id => next.devices[id].ready_for_trip)));
  const amr = trip.elements.device.value;
  const available = ([, info]) => !info.reserved_by && (!info.docked_by || info.docked_by === amr);
  const podChoices = amr ? facilities.filter(available).flatMap(([id, info]) =>
    info.pickup_pods.map(pod => [pod, pod + " · " + id + "/" + info.pods[pod]])) : [];
  setOptions(trip.elements.pod, podChoices);
  const here = next.pod_slots[trip.elements.pod.value];
  const pick = here && next.facilities[here.facility].stops.flatMap(stop => stop.picks)
    .find(p => p.team_port === here.port);
  const pickupRacks = pick?.rack_slots || [];
  const allowedPorts = id => Object.entries(dropPorts(id)).filter(([, racks]) =>
    racks.some(rack => pickupRacks.includes(rack)));
  const destinations = here ? facilities.filter(available).filter(([id]) =>
    id !== here.facility && !(mirror && next.facilities[here.facility].kind === "stocker" && next.facilities[id].kind === "done_stocker") && allowedPorts(id).length).map(([id]) => id) : [];
  setOptions(trip.elements.destination, choices(destinations));
  setOptions(trip.elements.port, choices(allowedPorts(trip.elements.destination.value).map(([port]) => port)));
  const deliveryRacks = dropPorts(trip.elements.destination.value)[trip.elements.port.value] || [];
  setOptions(trip.elements.rack_slot, choices(pickupRacks.filter(rack => deliveryRacks.includes(rack))));
  const formHint = document.querySelector("#fleet-trip-hint");
  const automaticWait = {
    stock_restore: "자동 배차 대기 · Isaac 재고 복원 확인이 필요합니다.",
    amr: "자동 배차 대기 · 이동·적재·하역이 준비된 AMR이 없습니다.",
    stock: "자동 배차 대기 · 픽업 가능한 확정 재고가 없습니다.",
    destination: "자동 배차 대기 · 연결된 장비 또는 호환되는 빈 도착 칸이 없습니다.",
  }[next.dispatch_wait];
  formHint.textContent = automaticWait || (mirror && !facilities.some(([, info]) => info.arm_configured)
    ? "팀 팔 정차표를 등록하면 이 지도에서 물류 작업을 지시할 수 있습니다."
    : next.paused ? "라인이 보류 중입니다."
    : !Object.values(next.devices).some(d => d.ready_for_trip) ? "운반 가능한 AMR이 없습니다."
    : !amr ? "작업을 맡길 AMR을 선택하세요."
    : !podChoices.length ? "이 AMR이 집을 수 있는 등록 Pod가 없습니다."
    : here && !destinations.length ? "현재 배정할 수 있는 도착 설비가 없습니다." : "");
  registration.querySelector("button").disabled = pending || !serverConnected || !registration.elements.port.value;
  trip.querySelector("button").disabled = pending || !serverConnected || next.paused || !next.bridge_online ||
    [...trip.querySelectorAll("select")].some(select => !select.value);
}

for (const [form, path] of [[registration, "pods"], [trip, "trips"]]) {
  form.addEventListener("change", () => { if (state) renderOperations(state); });
  form.addEventListener("submit", async event => {
    event.preventDefault();
    if (form.querySelector("button").disabled || !form.reportValidity()) return;
    await mutate("/api/control/fleet/" + path, "POST", Object.fromEntries(new FormData(form)));
  });
}

for (const [form, action] of [[stockAdd, "add"], [stockRemove, "remove"]]) {
  form.addEventListener("change", () => { if (state) renderStockEdits(state); });
  form.addEventListener("submit", async event => {
    event.preventDefault();
    if (form.querySelector("button").disabled || !form.reportValidity()) return;
    const fields = Object.fromEntries(new FormData(form));
    const location = action === "add" ? fields : state.pod_slots[fields.pod];
    if (!location) return;
    await mutate("/api/control/fleet/stock-edits", "POST", {
      action, pod: fields.pod, facility: location.facility, port: location.port,
    });
  });
}

// 서버가 응답하지 않을 때 화면 갱신이 무한히 기다리지 않도록 개별 요청 시간을 제한합니다.
async function request(url, options) {
  const response = await fetch(url, {...options, signal: AbortSignal.timeout(2500)});
  if (!response.ok) {
    const body = await response.json().catch(() => null);
    const error = new Error("HTTP " + response.status);
    error.httpStatus = response.status;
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
    if (!error.httpStatus || error.httpStatus >= 500 || error.httpStatus === 401 || error.httpStatus === 403) {
      serverConnected = false;
    }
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
    stockAdd.querySelector("button").disabled = true;
    stockRemove.querySelector("button").disabled = true;
    stockRestore.disabled = true;
    for (const card of flow.values()) card.add.disabled = card.remove.disabled = true;
  } finally {
    setTimeout(poll, 750);
  }
}
poll();
