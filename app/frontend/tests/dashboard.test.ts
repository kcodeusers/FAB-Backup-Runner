import assert from "node:assert/strict";
import {readFileSync} from "node:fs";
import {test} from "node:test";
import vm from "node:vm";
import ts from "typescript";

class TestElement {
  children: TestElement[] = [];
  dataset: Record<string, string | boolean | undefined> = {};
  value = "";
  disabled = false;
  textContent = "";
  hidden = false;
  src = "";
  attributes = new Map<string, string>();
  inputs: Record<string, TestElement> = {};
  elements = {namedItem: (name: string) => this.inputs[name]};
  button?: TestElement;
  handlers = new Map<string, () => void>();

  append(...items: TestElement[]) { this.children.push(...items); }
  setAttribute(name: string, value: string) { this.attributes.set(name, value); }
  getAttribute(name: string) { return this.attributes.get(name) ?? null; }
  addEventListener(name: string, listener: () => void) { this.handlers.set(name, listener); }
  insertRow() { const row = new TestElement(); this.append(row); return row; }
  insertCell() { const cell = new TestElement(); this.append(cell); return cell; }
  replaceChildren(...items: TestElement[]) { this.children = items; this.value = items[0]?.value ?? ""; }
  querySelector(selector: string) {
    assert.equal(selector, "button");
    return this.button ??= new TestElement();
  }
  querySelectorAll(selector: string) {
    assert.equal(selector, "select");
    return Object.values(this.inputs);
  }
}

function snapshot() {
  return {
    fleet: true, map_profile: "dual", stock_edits: [], stock_edit_online: true, paused: false, bridge_online: true,
    facilities: {
      s3: {kind: "stocker", stops: [{picks: [{team_port: "Slot_4", rack_slots: ["S4"]}]}]},
      d1: {kind: "done_stocker", stops: [{picks: [{team_port: "D0", rack_slots: ["S4"]}]}]},
      tool1: {kind: "process_tool", stops: [{picks: [{team_port: "LP0"}]}]},
    },
    inventory: {}, pods: {p1: "s3"}, pod_slots: {p1: {facility: "s3", port: "Slot_4"}},
    devices: {amr_1: {online: true, bridge_online: true, unload_ready: true,
      ready_for_trip: true, fault: false, job_id: "", progress: 0}},
    facility_status: {
      d1: {kind: "done_stocker", ports: ["D0"], register_ports: ["D0"], pickup_pods: [], pods: {}, occupied: false,
        drop_ports: {D0: ["S4"]}, stock_add_ports: [], stock_remove_pods: [], arm_configured: true},
      s3: {kind: "stocker", ports: ["Slot_4"], register_ports: [], pickup_pods: ["p1"], pods: {p1: "Slot_4"}, occupied: true,
        stock_add_ports: [], stock_remove_pods: [], arm_configured: true},
      tool1: {kind: "process_tool", ports: ["LP0"], register_ports: ["LP0"], pickup_pods: [], pods: {}, occupied: false,
        stock_add_ports: [], stock_remove_pods: [], arm_configured: true},
    },
  };
}

function loadController(context: vm.Context) {
  function load(path: string, resolve?: (name: string) => unknown) {
    const source = readFileSync(new URL(path, import.meta.url), "utf8");
    const {outputText} = ts.transpileModule(source, {
      compilerOptions: {target: ts.ScriptTarget.ES2022, module: ts.ModuleKind.CommonJS},
    });
    const exports = {};
    vm.runInContext("(function(exports, require) {" + outputText + "})", context)(exports, resolve);
    return exports;
  }
  const dom = load("../src/types/dom.ts");
  return load("../src/features/classic/dashboard.ts", name => {
    assert.equal(name, "../../types/dom");
    return dom;
  }) as {startClassicDashboard: (root: {querySelector: (id: string) => TestElement}) => () => void};
}

test("classic keeps common controls across new, old and incomplete server responses", async () => {
  const nodes = new Map<string, TestElement>();
  function get(id: string) {
    const found = nodes.get(id);
    if (found) return found;
    const node = new TestElement();
    nodes.set(id, node);
    return node;
  }
  for (const [id, fields] of [
    ["#pod-register", ["facility", "port"]],
    ["#stock-add", ["facility", "port"]],
    ["#stock-remove", ["pod"]],
    ["#fleet-trip", ["device", "pod", "destination", "port", "rack_slot"]],
  ] as const) {
    for (const field of fields) get(id).inputs[field] = new TestElement();
  }
  let response: unknown = snapshot();
  let scheduled: (() => Promise<void>) | undefined;
  const context = vm.createContext({
    document: {createElement: () => new TestElement()},
    Option: class {
      value: string;
      textContent: string;
      constructor(label: string, value: string) {
        this.textContent = label;
        this.value = value;
      }
    },
    fetch: async () => ({ok: true, json: async () => structuredClone(response)}),
    AbortController, AbortSignal, HTMLElement: TestElement, clearTimeout() {},
    setTimeout: (callback: () => Promise<void>) => { scheduled = callback; },
  });
  const dispose = loadController(context).startClassicDashboard({querySelector: get});
  await new Promise(resolve => setImmediate(resolve));
  const refresh = async () => { assert.ok(scheduled); await scheduled(); };
  const commonControlsWork = () => {
    assert.equal(get("#pause").disabled, false);
    assert.equal(get("#devices").children[0].children[5].children[0].disabled, false);
    assert.notEqual(get("#connection").textContent, "서버 연결 끊김");
  };
  const chooseTrip = () => {
    for (const [key, value] of [["device", "amr_1"], ["pod", "p1"], ["destination", "tool1"], ["port", "LP0"], ["rack_slot", "S4"]]) {
      get("#fleet-trip").inputs[key].value = value;
      get("#fleet-trip").handlers.get("change")?.();
    }
  };

  try {
    chooseTrip();
    assert.equal(get("#fleet-trip").button?.disabled, false);
    commonControlsWork();
    assert.equal(get("#facility-map-image").src, "/fab_dual_ports.png");
    assert.equal(get("#stock-operations").hidden, false);
    assert.equal(get("#fleet-trip").inputs.destination.children.some(option => option.value === "d1"), false);
    const toolPickup = snapshot();
    toolPickup.facility_status.s3.kind = toolPickup.facilities.s3.kind = "process_tool";
    response = toolPickup;
    await refresh();
    chooseTrip();
    assert.equal(get("#fleet-trip").inputs.destination.children.some(option => option.value === "d1"), true);

    const {map_profile, facility_status, stock_edits, ...old} = snapshot();
    const {ready_for_trip, ...oldDevice} = old.devices.amr_1;
    const legacy = {...old, devices: {amr_1: oldDevice}};
    const {register_ports, ...incompleteShelf} = facility_status.s3;
    const incomplete = {...snapshot(), facility_status: {...facility_status, s3: incompleteShelf}};
    for (const fallback of [legacy, incomplete]) {
      response = fallback;
      await refresh();
      commonControlsWork();
      if (fallback === legacy) assert.equal(get("#facility-map-image").src, "/fab_station_labels_v1.png");
      assert.equal(get("#fleet-trip").button?.disabled, true);
      assert.equal(get("#pod-register").button?.disabled, true);
      assert.equal(get("#fleet-trip").inputs.device.value, "");
      assert.match(get("#fleet-trip-hint").textContent, /호환/);
      fallback.devices.amr_1.fault = true;
      fallback.paused = true;
      await refresh();
      assert.equal(get("#devices").children[0].children[1].textContent, "시험 장애");
      assert.equal(get("#pause").textContent, "운전 재개");
      commonControlsWork();
    }
    response = snapshot();
    await refresh();
    chooseTrip();
    commonControlsWork();
    assert.equal(get("#fleet-trip").button?.disabled, false);
    const registration = get("#pod-register");
    registration.inputs.facility.value = "tool1";
    registration.handlers.get("change")?.();
    registration.inputs.port.value = "LP0";
    registration.handlers.get("change")?.();
    assert.equal(registration.button?.disabled, false);
  } finally {
    dispose();
  }
});
