import type {MapCallbacks, MapOptions} from "../map-controller";
import {openScene} from './scene';
import {getTelemetry} from '../../services/control-api';
import {controlState, type ControlState, type Telemetry} from '../../types/control';
import {requiredElement} from '../../types/dom';
import type {ColoredPod, PodTone, PortRole, RobotPose, ShelfInventory, ToolPod, TransportFrame, TransportProgram} from './types';

interface TransportActivity {
  pod: string;
  elapsed: number;
  frame?: TransportFrame;
  phase?: string;
}


export async function mountControlMap({root,selectItem,selectSlot,selectPod,direction,startTransport,transportPhase}: MapCallbacks) {
  const $ = <T extends Element = HTMLElement>(id: string) => requiredElement<T>(root,id);
  const lifetime = new AbortController();
  const workerStatus = $('worker-status');
  const workerMessages = {
    idle:'대기 중', walking:'보행 중', yielding:'AMR 통과 대기', resumed:'보행 재개',
    loading:'모델 로딩 중', unavailable:'모델을 불러올 수 없음',
  };
  const scene = await openScene($('viewport'),$('markers'),{select:selectItem,selectPod,direction}, phase => {
    if ((phase ?? '') === (workerStatus.dataset.phase ?? '')) return;
    workerStatus.dataset.phase = phase ?? '';
    workerStatus.textContent = phase ? '작업자 · ' + workerMessages[phase] : '';
    workerStatus.hidden = phase === null;
  });
  const panel = $('camera-panel');
  const preview = $<HTMLCanvasElement>('robot-camera');
  const waiting = $('camera-status');
  const status = $('map3d-status');
  const play = $<HTMLButtonElement>('play');
  const follow = $<HTMLButtonElement>('follow');
  const cameraButtons = new Map<string,HTMLButtonElement>();
  const slotButtons = new Map<string,{button:HTMLButtonElement; inventory:HTMLElement}>();
  const slotGrid = $("map-slot-grid");
  let slotShelf: string | undefined;
  const facilityById = new Map(scene.layout.facilities.map(facility => [facility.id,facility]));
  const demoArm = scene.transport.sample(0).arm;
  let state = controlState();
  let options: MapOptions = {demo:false,selectedSlots:new Map(),destinations:new Set(),routes:{}};
  let selected: string | null = null;
  let following = false;
  let cameraView = scene.layout.cameras[0];
  let telemetry: Telemetry = {};
  let telemetryEpoch = 0;
  let demoStatus = "";
  let displayedPoses: RobotPose[] = [];
  let podScene: string | null | undefined;
  let podTones = new Map<string,PodTone>();
  let robotSignature: string | undefined;
  let podSignature: string | undefined;
  let parkedSignature: string | undefined;
  let livePods: ColoredPod[] = [];
  let activity: TransportActivity | null = null;
  let animation: number | undefined;
  let previousFrame = 0;
  let telemetryTimer: ReturnType<typeof setTimeout> | undefined;

  function updateDetail() {
    const field = root.querySelector<HTMLElement>('#map3d-cargo');
    if (!field) return;
    const samples = options.demo && activity?.frame && selected === 'amr_1'
      ? [{id:activity.pod,holder:selected,visible:true,where:activity.frame.payload === 'rack' ? 'rack'
        : ['pickup','unload'].includes(activity.frame.payload) ? 'hand' : 'scene'}]
      : livePods;
    const text = samples.filter(pod => pod.holder === selected && pod.visible && pod.where !== 'scene')
      .map(pod => (pod.where === 'hand' ? '그리퍼' : '적재 랙') + ' · ' + pod.id).join(' / ');
    field.hidden = !text;
    if (field.textContent !== text) field.textContent = text;
  }

  function renderCamera() {
    const id = selected;
    const robot = isRobot(id);
    panel.hidden = !robot;
    if (!robot) {
      scene.setCameraPreview(null);
      return;
    }
    for (const [id,button] of cameraButtons) button.setAttribute('aria-pressed',String(id === cameraView.id));
    const pose = robotPose(id);
    let message = '';
    if (!pose) message = 'AMR 위치 데이터 대기 중';
    else if (cameraView.parent !== 'base_link' && !pose.arm) message = '손목 시점에 필요한 팔 관절 데이터 대기 중';
    if (waiting.textContent !== message) waiting.textContent = message;
    waiting.hidden = !message;
    preview.hidden = Boolean(message);
    preview.setAttribute('aria-label',id.toUpperCase() + ' 가상 ' + cameraView.label + ' 시점');
    scene.setCameraPreview(message ? null : preview,cameraView.id);
  }

  function isRobot(id: string | null): id is string {
    return typeof id === 'string' && /^amr_\d+$/.test(id);
  }

  function robotPose(id: string | null) {
    return displayedPoses.find(pose => pose.id === id);
  }

  function renderSlots() {
    const shelf = selected ? facilityById.get(selected) : undefined;
    slotGrid.hidden = !shelf?.slots;
    if (!shelf?.slots) return;
    if (slotShelf !== shelf.id) {
      slotShelf = shelf.id;
      slotButtons.clear();
      slotGrid.replaceChildren();
      for (const port of ['Slot_4','Slot_5','Slot_6','Slot_7','Slot_0','Slot_1','Slot_2','Slot_3']) {
        if (!shelf.slots[port]) continue;
        const button = document.createElement('button');
        button.type = 'button';
        button.className = 'btn btn-xs btn-ghost';
        const label = document.createElement('strong');
        label.textContent = port;
        const inventory = document.createElement('small');
        button.append(label,inventory);
        button.addEventListener('click',event => selectSlot(shelf.id,port,event),{signal:lifetime.signal});
        slotButtons.set(port,{button,inventory});
        slotGrid.append(button);
      }
    }
    const pods = state.facility_status?.[shelf.id]?.pods || {};
    for (const [port,{button,inventory}] of slotButtons) {
      const pod = Object.entries(pods).find(([,value]) => value === port)?.[0];
      inventory.textContent = pod || '빈 칸';
      button.dataset.tone = pod ? shelf.kind === 'done' ? 'complete' : 'raw' : '';
      button.setAttribute('aria-label',shelf.id + ' / ' + port + (pod ? ' · ' + pod : ''));
      button.setAttribute('aria-pressed',String(options.selectedSlots.has(shelf.id + ':' + port)));
    }
  }

  function select(id: string | null) {
    if (selected !== id) {
      selected = id;
      scene.setSelection(id);
      if (following) changeFollow(Boolean(robotPose(id)));
    }
    scene.setIndicators(options.destinations);
    renderSlots();
    follow.disabled = !robotPose(selected);
    renderCamera();
  }

  function changeFollow(enabled: boolean) {
    following = Boolean(enabled && robotPose(selected));
    follow.setAttribute('aria-pressed',String(following));
    scene.followRobot(following ? selected : null);
    $('view-iso').setAttribute('aria-pressed','true');
    $('view-top').setAttribute('aria-pressed','false');
  }

  function applyRobots() {
    const devices = state.devices;
    const dual = !state.map_profile || state.map_profile === 'dual';
    const poses = (telemetry.poses || []).filter(pose => !devices || devices[pose.id]);
    if (options.demo) {
      displayedPoses = Object.entries(state.nav_pose || {}).map(([id,[x,y,yaw]]) => ({id,x,y,yaw,arm:demoArm}));
      if (activity?.frame) {
        const {frame,pod} = activity;
        const [x,y,yaw] = frame.pose;
        displayedPoses = displayedPoses.map(pose => pose.id === 'amr_1'
          ? {id:pose.id,x,y,yaw,arm:frame.arm,cargo:frame.payload,podId:pod} : pose);
      }
    } else displayedPoses = dual ? poses : [];

    const signature = JSON.stringify([displayedPoses,options.routes]);
    if (signature !== robotSignature) {
      robotSignature = signature;
      scene.setRobots(displayedPoses);
      scene.setDirections(options.routes);
    }
    const parkedFrame = telemetry.parked_frame;
    const owner = state.scene_owner?.scene_id;
    const parked = !options.demo && dual && parkedFrame?.frame_id === 'world'
      && (!owner || parkedFrame.scene_id === owner) ? parkedFrame.robots : [];
    const nextParkedSignature = JSON.stringify(parked);
    if (nextParkedSignature !== parkedSignature) {
      parkedSignature = nextParkedSignature;
      scene.setParkedRobots(parked);
    }
    follow.disabled = !robotPose(selected);
    if (following && follow.disabled) changeFollow(false);
    renderCamera();
  }

  function applyInventory() {
    const stock: ShelfInventory = {};
    const tools: Record<string,ToolPod> = {};
    const knownTones = new Map<string,PodTone>();
    for (const [id,info] of Object.entries(state.facility_status || {})) {
      const facility = facilityById.get(id);
      if (facility?.slots) {
        stock[id] = Object.fromEntries(Object.entries(info.pods || {}).map(([pod,port]) => [port,pod]));
        for (const pod of Object.keys(info.pods || {})) knownTones.set(pod,facility.kind === 'done' ? 'complete' : 'raw');
      } else if (facility?.kind === 'tool') {
        for (const [pod,port] of Object.entries(info.pods || {})) {
          const role: PortRole = facility.ports?.output?.id === port ? 'output' : 'input';
          const tone = role === 'output' || ['awaiting_pickup','recovering'].includes(info.process_status ?? "") ? 'complete' : 'raw';
          knownTones.set(pod,tone);
          if (info.process_status !== 'processing') tools[id] = {pod,role,tone};
        }
        if (info.process?.pod) knownTones.set(info.process.pod,
          ['awaiting_pickup','recovering'].includes(info.process_status ?? "") ? 'complete' : 'raw');
      }
    }
    for (const device of Object.values(state.devices || {})) {
      if (!device.destination || facilityById.get(device.destination)?.kind !== 'done') continue;
      for (const pod of device.carrying || []) knownTones.set(pod,'complete');
      if (device.pod) knownTones.set(device.pod,'complete');
    }
    if (options.demo) {
      livePods = [];
      updateDetail();
      const signature = JSON.stringify([stock,tools]);
      if (signature !== podSignature) {
        podSignature = signature;
        scene.setInventory(stock,tools);
      }
      return;
    }
    const frame = telemetry.pod_frame;
    const owner = state.scene_owner?.scene_id;
    const valid = (!state.map_profile || state.map_profile === 'dual') && frame && (!owner || frame.scene_id === owner);
    if (valid && frame.scene_id !== podScene) {
      podScene = frame.scene_id;
      podTones.clear();
    }
    const pods: ColoredPod[] = valid ? frame.pods.map(pod => ({
      ...pod,tone:knownTones.get(pod.id) || podTones.get(pod.id) || 'unknown'
    })) : [];
    if (valid) podTones = new Map(pods.filter(pod => pod.tone !== 'unknown').map(pod => [pod.id,pod.tone]));
    livePods = pods;
    updateDetail();
    const signature = JSON.stringify(pods);
    if (signature !== podSignature) {
      podSignature = signature;
      scene.setLivePods(pods);
    }
  }

  function renderStatus() {
    let text;
    if (options.demo) text = activity?.frame?.label || demoStatus || '3D 데모';
    else if (state.map_profile && state.map_profile !== 'dual') text = '3D 지도는 dual 프로필을 사용합니다.';
    else {
      const arm = displayedPoses.some(pose => pose.arm);
      const motion = arm ? '위치·팔 수신' : displayedPoses.length ? '팔 대기' : '위치 대기';
      const frame = telemetry.pod_frame;
      const owner = state.scene_owner?.scene_id;
      const pod = !frame ? 'Pod 대기' : owner && frame.scene_id !== owner ? 'Pod 장면 불일치' : 'Pod 수신';
      text = motion + ' · ' + pod;
    }
    if (status.textContent !== text) status.textContent = text;
  }

  function render(nextState: ControlState,nextOptions: MapOptions) {
    const modeChanged = options.demo !== nextOptions.demo;
    state = nextState;
    options = nextOptions;
    if (modeChanged) {
      stopTransport();
      if (options.demo) scene.setLiveWorkers(null);
      scene.setWorkerActive(options.demo);
      if (options.demo) {
        previousFrame = performance.now();
        animation = requestAnimationFrame(stepDemoFrame);
      } else if (animation !== undefined) {
        cancelAnimationFrame(animation);
        animation = undefined;
      }
      telemetryEpoch++;
      telemetry = {};
      demoStatus = "";
      podTones.clear();
      robotSignature = undefined;
      podSignature = undefined;
    }
    play.hidden = !options.demo;
    applyRobots();
    applyInventory();
    scene.setIndicators(options.destinations);
    renderSlots();
    renderStatus();
  }

  function stopTransport() {
    activity = null;
    play.disabled = false;
  }

  function stepDemoFrame(now: number) {
    if (!options.demo) return;
    const seconds = state.paused ? 0 : Math.min(100,Math.max(0,now - previousFrame)) * .001;
    previousFrame = now;
    if (activity) activity.elapsed += seconds * 3;
    scene.stepWorker(seconds, activity?.elapsed ?? null);
    if (activity) stepTransport(activity);
    if (options.demo) animation = requestAnimationFrame(stepDemoFrame);
  }

  function stepTransport(activity: TransportActivity) {
    const frame = scene.transport.sample(Math.min(activity.elapsed,scene.transport.duration));
    activity.frame = frame;
    const phase = frame.stage + ':' + frame.payload;
    if (activity.phase !== phase) {
      activity.phase = phase;
      transportPhase(scene.program,activity.pod,frame);
    }
    applyRobots();
    updateDetail();
    renderStatus();
    if (activity.elapsed >= scene.transport.duration) {
      demoStatus = '하역 완료 · ' + scene.program.target.facility + ' / ' + scene.program.target.port;
      stopTransport();
      applyRobots();
      renderStatus();
    }
  }

  play.addEventListener('click',() => {
    const pod = startTransport(scene.program);
    if (!pod) return;
    demoStatus = "";
    activity = {pod,elapsed:0};
    play.disabled = true;
    selectItem('amr_1');
    changeFollow(true);
  },{signal:lifetime.signal});

  for (const view of scene.layout.cameras) {
    const button = document.createElement('button');
    button.type = 'button';
    button.className = 'btn btn-xs btn-ghost';
    button.textContent = view.label;
    button.addEventListener('click',() => { cameraView = view; renderCamera(); },{signal:lifetime.signal});
    cameraButtons.set(view.id,button);
    $('camera-views').append(button);
  }
  follow.addEventListener('click',() => changeFollow(!following),{signal:lifetime.signal});
  for (const [id,mode] of [['view-iso','iso'],['view-top','top']] as const) {
    $(id).addEventListener('click',() => {
      following = false;
      follow.setAttribute('aria-pressed','false');
      $('view-iso').setAttribute('aria-pressed',String(mode === 'iso'));
      $('view-top').setAttribute('aria-pressed',String(mode === 'top'));
      scene.resetCamera(mode);
    },{signal:lifetime.signal});
  }

  async function pollTelemetry() {
    if (!options.demo) {
      const epoch = telemetryEpoch;
      let packet: Telemetry = {};
      try {
        packet = await getTelemetry();
      } catch {
        // Expired telemetry clears live meshes until measured data is available again.
      }
      if (!lifetime.signal.aborted && !options.demo && epoch === telemetryEpoch) {
        telemetry = packet;
        scene.setLiveWorkers((packet.worker_frame?.workers ?? []).map(worker => (
          {x:worker.position[0], y:worker.position[1], yaw:worker.yaw, state:worker.state})));
        applyRobots();
        applyInventory();
        renderStatus();
      }
    }
    if (!lifetime.signal.aborted) telemetryTimer = setTimeout(pollTelemetry,100);
  }

  $('loading').hidden = true;
  pollTelemetry();
  function dispose() {
    lifetime.abort();
    clearTimeout(telemetryTimer);
    if (animation !== undefined) cancelAnimationFrame(animation);
    stopTransport();
    $('camera-views').replaceChildren();
    slotGrid.replaceChildren();
    scene.dispose();
  }

  return {layout:scene.layout,select,robotPose,render,updateDetail,dispose,isTransporting:() => play.disabled};
}
