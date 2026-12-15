// 의존성 없이 실제 dashboard.js의 폴링·렌더링을 실행하는 서버 전환 회귀 검사입니다.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const {test} = require('node:test');

class Element {
  constructor() {
    this.children = []; this.dataset = {}; this.value = ''; this.disabled = false;
    this.textContent = ''; this.hidden = false; this.elements = {};
  }
  append(...items) { this.children.push(...items); }
  setAttribute(name, value) { this[name] = value; }
  getAttribute(name) { return this[name] ?? null; }
  addEventListener() {}
  insertRow() { const row = new Element(); this.append(row); return row; }
  insertCell() { const cell = new Element(); this.append(cell); return cell; }
  replaceChildren(...items) { this.children = items; this.value = items[0]?.value ?? ''; }
  querySelector(selector) {
    if (selector === 'button') return this.button ??= new Element();
    throw new Error('Unexpected selector: ' + selector);
  }
  querySelectorAll(selector) { assert.equal(selector, 'select'); return Object.values(this.elements); }
}

const facilities = {
  s3: {kind: 'stocker', stops: [{picks: [{team_port: 'Slot_4', rack_slots: ['S4']}]}]},
  d1: {kind: 'done_stocker', stops: [{picks: [{team_port: 'D0', rack_slots: ['S4']}]}]},
  tool1: {kind: 'process_tool', stops: [{picks: [{team_port: 'LP0'}]}]},
};
function snapshot() {
  return {fleet: true, map_profile: "dual", stock_edits: [], stock_edit_online: true, paused: false, bridge_online: true, facilities,
    inventory: {}, pods: {p1: 's3'}, pod_slots: {p1: {facility: 's3', port: 'Slot_4'}},
    devices: {amr_1: {online: true, bridge_online: true, unload_ready: true,
      ready_for_trip: true, fault: false, job_id: '', progress: 0}},
    facility_status: {
      d1: {kind: 'done_stocker', ports: ['D0'], register_ports: ['D0'], pickup_pods: [], pods: {}, occupied: false,
        drop_ports: {D0: ['S4']}, stock_add_ports: [], stock_remove_pods: [], arm_configured: true},
      s3: {kind: 'stocker', ports: ['Slot_4'], register_ports: [], pickup_pods: ['p1'], pods: {p1: 'Slot_4'}, occupied: true, stock_add_ports: [], stock_remove_pods: [], arm_configured: true},
      tool1: {kind: 'process_tool', ports: ['LP0'], register_ports: ['LP0'], pickup_pods: [], pods: {}, occupied: false, stock_add_ports: [], stock_remove_pods: [], arm_configured: true},
    }};
}

test('new → old/incomplete → new server keeps common controls and recovers fleet forms', async () => {
  const nodes = new Map();
  const get = id => { if (!nodes.has(id)) nodes.set(id, new Element()); return nodes.get(id); };
  for (const [id, fields] of [['#pod-register', ['facility', 'port']],
    ['#stock-add', ['facility', 'port']], ['#stock-remove', ['pod']],
    ['#fleet-trip', ['device', 'pod', 'destination', 'port', 'rack_slot']]]) {
    for (const field of fields) get(id).elements[field] = new Element();
  }
  let response = snapshot();
  const context = vm.createContext({
    document: {querySelector: get, createElement: () => new Element()},
    Option: class {constructor(text, value) {this.textContent = text; this.value = value;}},
    fetch: async () => ({ok: true, json: async () => structuredClone(response)}),
    AbortSignal, setTimeout: () => {},
  });
  vm.runInContext(fs.readFileSync(path.join(__dirname, '../dashboard.js'), 'utf8'), context);
  await new Promise(resolve => setImmediate(resolve));
  const refresh = async () => { await vm.runInContext('poll()', context); };
  const commonControlsWork = () => {
    assert.equal(get('#pause').disabled, false);
    assert.equal(get('#devices').children[0].children[5].children[0].disabled, false);
    assert.notEqual(get('#connection').textContent, '서버 연결 끊김');
  };
  const chooseTrip = () => {
    for (const [field, value] of [['device', 'amr_1'], ['pod', 'p1'], ['destination', 'tool1'], ['port', 'LP0'], ['rack_slot', 'S4']]) {
      get('#fleet-trip').elements[field].value = value;
      vm.runInContext('renderOperations(state)', context);
    }
  };
  chooseTrip();
  assert.equal(get('#fleet-trip').button.disabled, false);
  commonControlsWork();
  assert.equal(get('#facility-map-image').src, '/fab_dual_ports.png');
  assert.equal(get('#stock-operations').hidden, false);
  assert.equal(get('#fleet-trip').elements.destination.children.some(x => x.value === 'd1'), false);
  response.facility_status.s3.kind = 'process_tool';
  response.facilities.s3.kind = 'process_tool';
  await refresh();
  chooseTrip();
  assert.equal(get('#fleet-trip').elements.destination.children.some(x => x.value === 'd1'), true);
  response.facilities.s3.kind = 'stocker';
  response = snapshot();
  await refresh();

  const old = snapshot();
  delete old.map_profile;
  delete old.facility_status;
  delete old.stock_edits;
  delete old.devices.amr_1.ready_for_trip;
  const incomplete = snapshot();
  delete incomplete.facility_status.s3.register_ports;
  for (const legacy of [old, incomplete]) {
    response = legacy;
    await refresh();
    commonControlsWork();
    if (!legacy.map_profile) assert.equal(get('#facility-map-image').src, '/fab_station_labels_v1.png');
    assert.equal(get('#fleet-trip').button.disabled, true);
    assert.equal(get('#pod-register').button.disabled, true);
    assert.equal(get('#fleet-trip').elements.device.value, '');
    assert.match(get('#fleet-trip-hint').textContent, /호환/);
    response.devices.amr_1.fault = true;
    response.paused = true;
    await refresh();
    assert.equal(get('#devices').children[0].children[1].textContent, '시험 장애');
    assert.equal(get('#pause').textContent, '운전 재개');
    commonControlsWork();
  }
  response = snapshot();
  await refresh();
  chooseTrip();
  commonControlsWork();
  assert.equal(get('#fleet-trip').button.disabled, false);
  get('#pod-register').elements.facility.value = 'tool1';
  vm.runInContext('renderOperations(state)', context);
  get('#pod-register').elements.port.value = 'LP0';
  vm.runInContext('renderOperations(state)', context);
  assert.equal(get('#pod-register').button.disabled, false);
});
