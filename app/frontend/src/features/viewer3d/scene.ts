import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { createTransport } from './transport';
import { createDemoWorker, type WorkerDemo, type WorkerState } from './worker';
import type {ParkedRobotPose, Point2, Point3, Point4} from '../../types/control';
import type {
  CameraSpec, ColoredPod, Directions, JointSpec, Layout, PodTone, RobotPose, SceneCallbacks,
  ShelfInventory, ToolPod, TransportProgram,
} from './types';

type Frames = Map<string,THREE.Matrix4>;
type CameraView = CameraSpec & {position: THREE.Vector3; direction: THREE.Vector3; up: THREE.Vector3};
interface RobotModel {
  root: THREE.Group;
  links: {joint: {child: string; bind: THREE.Matrix4}; node: THREE.Object3D}[];
  armFrames?: Frames;
  posed?: boolean;
  pod?: THREE.Object3D | null;
}
type ScenePod = {key: string; id: string; tone: PodTone; position: Point3}
  & ({orientation: Point4} | {yaw: number});

function armFrame(frames: Frames, link: string) {
  const frame = frames.get(link);
  if (!frame) throw new Error('로봇 관절 기준 좌표가 없습니다: ' + link);
  return frame;
}


const assetURL = (path: string) => '/' + path;

const vector = ([x, y, z]: Point3) => new THREE.Vector3(x, z, -y);
const basis = new THREE.Matrix4().makeRotationX(-Math.PI / 2);
const inverseBasis = basis.clone().invert();
const basisRotation = new THREE.Quaternion().setFromRotationMatrix(basis);
const inverseBasisRotation = basisRotation.clone().invert();
const stageMatrix = (flat: number[]) => basis.clone().multiply(new THREE.Matrix4().fromArray(flat)).multiply(inverseBasis);
const poseMatrix = (point: Point3, yaw: number) => new THREE.Matrix4().makeRotationY(yaw).setPosition(vector(point));
const dockMatrix = ([x,y,yaw]: Point3) => poseMatrix([x,y,.003],yaw);
async function fetchJSON<T>(path: string): Promise<T> {
  const response = await fetch(path);
  if (!response.ok) throw new Error(path + ' HTTP ' + response.status);
  return response.json();
}

function createArmRig(contract: JointSpec[]) {
  const axes = {X:vector([1,0,0]),Y:vector([0,1,0]),Z:vector([0,0,1])};
  const joints = contract.map(joint => ({...joint, a:stageMatrix(joint.a),
    b:stageMatrix(joint.b_inverse), bind:stageMatrix(joint.bind_inverse), direction:axes[joint.axis]}));
  function forward(values: number[]) {
    const frames = new Map([['base_link',new THREE.Matrix4()]]);
    for (const joint of joints) {
      const motion = new THREE.Matrix4();
      const channel = joint.channel;
      if (channel !== null) {
        if (joint.type === 'rotation') motion.makeRotationAxis(joint.direction,values[channel]);
        if (joint.type === 'translation') {
          const offset = joint.direction.clone().multiplyScalar(values[channel]);
          motion.makeTranslation(offset.x,offset.y,offset.z);
        }
      }
      frames.set(joint.child,armFrame(frames,joint.parent).clone().multiply(joint.a).multiply(motion).multiply(joint.b));
    }
    return frames;
  }
  return {joints,forward};
}

type WorkerStatus = WorkerState | 'loading' | 'unavailable' | null;

export async function openScene(viewport: HTMLElement, markerLayer: HTMLElement,
  {select,selectPod,direction}: SceneCallbacks, reportWorker: (state: WorkerStatus) => void) {
  const loader = new GLTFLoader();
  const [layout, demo, program, rigData, mapAsset, robotAsset, rawPod, completePod, unknownPod] = await Promise.all([
    fetchJSON<Layout>(assetURL('scene/layout.json')),
    fetchJSON<Array<{id: string; destination: string; path: Point2[]}>>(assetURL('scene/demo.json')),
    fetchJSON<TransportProgram>(assetURL('scene/transport-demo.json')),
    fetchJSON<JointSpec[]>(assetURL('scene/arm-rig.json')),
    loader.loadAsync(assetURL('models/fab-dual.glb')), loader.loadAsync(assetURL('models/fabmover.glb')),
    loader.loadAsync(assetURL('models/pod-raw.glb')),
    loader.loadAsync(assetURL('models/pod-complete.glb')),
    loader.loadAsync(assetURL('models/pod.glb')),
  ]);
  const transport = createTransport(program);
  const rig = createArmRig(rigData);
  const source = layout.facilities.find(item => item.id === program.source.facility);
  const port = program.source.port;
  const sourcePosition = source?.slots?.[port];
  const sourceYaw = source?.slot_yaws?.[port];
  if (!sourcePosition || sourceYaw === undefined) throw new Error('시연 스토커 슬롯 좌표가 없습니다: ' + port);
  const sourceLocal = dockMatrix(program.source.dock).invert().multiply(poseMatrix(sourcePosition,sourceYaw));
  const [rackX,rackY,rackZ,rackYaw] = program.rack;
  const rackLocal = poseMatrix([rackX,rackY,rackZ],rackYaw);
  const hand = 'arm_wrist_3_link';
  const cargoMount = {
    pickup:armFrame(rig.forward(transport.pickupHold),hand).invert().multiply(sourceLocal),
    unload:armFrame(rig.forward(transport.unloadHold),hand).invert().multiply(rackLocal)
  };

  const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'low-power' });
  renderer.setPixelRatio(Math.min(devicePixelRatio || 1, 1.45));
  renderer.setClearColor(0x111e2e);
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.15;
  viewport.append(renderer.domElement);
  const world = new THREE.Scene();
  world.add(mapAsset.scene, new THREE.HemisphereLight(0xe6f5ff, 0x73839e, 1.75));
  const daylight = new THREE.DirectionalLight(0xf5f0e6, 1.8);
  daylight.position.set(-14, 28, -23);
  world.add(daylight);

  const camera = new THREE.OrthographicCamera(-1, 1, 1, -1, .1, 180);
  const previewCamera = new THREE.PerspectiveCamera(50,16/9,.045,95);
  const previewMount = new THREE.Matrix4();
  const previewTarget = new THREE.Vector3();
  const cameraViews = new Map<string,CameraView>(layout.cameras.map(view => {
    const [x,y,z] = view.transform;
    return [view.id,{...view, position:vector([x[3],y[3],z[3]]),
      direction:vector([x[2],y[2],z[2]]),
      up:vector([-x[1],-y[1],-z[1]])}];
  }));
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.minZoom = .65;
  controls.maxZoom = 7;
  controls.maxPolarAngle = Math.PI / 2 - .06;
  const [low, high] = layout.floor;
  const center = vector([(low[0] + high[0]) / 2, (low[1] + high[1]) / 2, .35]);
  const floorCorners: THREE.Vector3[] = [];
  for (const x of [low[0], high[0]]) {
    for (const y of [low[1], high[1]]) floorCorners.push(vector([x,y,.6]).sub(center));
  }
  const walls = new Set<THREE.Material>();
  mapAsset.scene.getObjectByName('map-enclosure')?.traverse(part => {
    if (!(part instanceof THREE.Mesh) || !(part.material instanceof THREE.Material)) return;
    part.material = part.material.clone();
    walls.add(part.material);
  });

  const markers = new Map<string,{button: HTMLButtonElement; point: THREE.Vector3}>();
  const arrows = new Map<string,THREE.ArrowHelper>();
  const routeLayer = new THREE.Group();
  world.add(routeLayer);
  const robots = new Map<string,RobotModel>();
  const parkedRobots = new Map<string,{root: THREE.Group; label: HTMLSpanElement}>();
  const pods = new Map<string,{model: THREE.Group; tone?: PodTone}>();
  const podTemplates: Record<PodTone,THREE.Group> = {
    raw:rawPod.scene, complete:completePod.scene, unknown:unknownPod.scene,
  };
  podTemplates.unknown.traverse(part => {
    if (!(part instanceof THREE.Mesh) || !(part.material instanceof THREE.MeshStandardMaterial)) return;
    part.material = part.material.clone();
    const color = part.material.color;
    const lightness = (color.r + color.g + color.b) / 3;
    color.setHex(0xaab8c9).multiplyScalar(.72 + .42 * lightness);
  });
  let width = 1;
  let height = 1;
  let selection: string | null = null;
  let followedRobot: string | null = null;
  let cameraCanvas: HTMLCanvasElement | null = null;
  let cameraView: CameraView | undefined;
  let scheduled = false;
  let drawFrame: number | undefined;
  let disposed = false;
  let workerActive = false;
  let worker: ReturnType<typeof createDemoWorker> | undefined;
  let workerLoading = false;
  let workerUnavailable = false;
  const workerLabel = document.createElement('span');
  workerLabel.textContent = '작업자';
  workerLabel.className = 'absolute -translate-x-1/2 -translate-y-1/2 whitespace-nowrap rounded border border-amber-300/60 bg-slate-950/90 px-1.5 py-0.5 text-[11px] font-semibold text-amber-100';
  workerLabel.hidden = true;
  markerLayer.append(workerLabel);

  function setWorkerActive(active: boolean) {
    if (disposed || workerActive === active) return;
    workerActive = active;
    if (active) worker?.reset();
    showWorker();
  }

  function stepWorker(seconds: number, transportTime: number | null) {
    if (!workerActive || !worker || disposed) return;
    const {state, moved} = worker.advance(seconds, transportTime);
    reportWorker(state);
    if (moved) requestDraw();
  }

  // 실제 운전: Isaac 이 보내는 작업자 자세로 같은 모델을 놓음 (데모의 녹화 경로 대신). 둘째부터는 모델 사본
  type LiveWorker = {x: number; y: number; yaw: number; state: WorkerState};
  let liveWorkers: LiveWorker[] | null = null;
  const liveCopies: THREE.Object3D[] = [];

  function setLiveWorkers(list: LiveWorker[] | null) {
    if (disposed) return;
    const next = list && list.length ? list : null;
    if (!next && !liveWorkers) return;
    liveWorkers = next;
    if (!workerActive) showWorker();
  }

  function placeLiveWorkers() {
    if (!worker) return;
    const list = liveWorkers ?? [];
    list.forEach((item, index) => {
      let root: THREE.Object3D | undefined = index === 0 ? worker!.root : liveCopies[index - 1];
      if (!root) {
        root = worker!.root.clone(true);
        world.add(root);
        liveCopies[index - 1] = root;
      }
      root.position.set(item.x, .006, -item.y);
      root.rotation.y = item.yaw;
      root.visible = true;
    });
    liveCopies.forEach((root, index) => { if (index + 1 >= list.length) root.visible = false; });
    reportWorker(list.some(item => item.state === 'yielding') ? 'yielding' : list[0].state);
  }

  function showWorker() {
    if (!workerActive && liveWorkers) {
      if (worker) placeLiveWorkers();
      else {
        if (!workerLoading && !workerUnavailable) void loadWorker();
        reportWorker(workerUnavailable ? 'unavailable' : 'loading');
      }
      requestDraw();
      return;
    }
    for (const root of liveCopies) root.visible = false;
    if (!workerActive) {
      if (worker) worker.root.visible = false;
      workerLabel.hidden = true;
      reportWorker(null);
    } else if (worker) {
      worker.root.visible = true;
      reportWorker('idle');
    } else {
      if (!workerLoading && !workerUnavailable) void loadWorker();
      reportWorker(workerUnavailable ? 'unavailable' : 'loading');
    }
    requestDraw();
  }

  async function loadWorker() {
    workerLoading = true;
    try {
      const track = await fetchJSON<WorkerDemo>(assetURL('scene/worker-demo.json'));
      if (disposed) return;
      const asset = await loader.loadAsync(assetURL('models/worker.glb'));
      if (disposed) {
        disposeMeshes([asset.scene]);
        return;
      }
      worker = createDemoWorker(asset, track, .006);
      world.add(worker.root);
    } catch (error) {
      console.error('작업자 데모를 불러오지 못했습니다.', error);
      workerUnavailable = true;
    } finally {
      workerLoading = false;
      if (!disposed) showWorker();
    }
  }

  function addMarker(id: string, label: string, kind: string, point: THREE.Vector3, choose: (event: MouseEvent) => void) {
    const button = document.createElement('button');
    button.className = 'marker';
    button.type = 'button';
    button.dataset.kind = kind;
    button.textContent = label;
    button.setAttribute('aria-label',label);
    button.setAttribute('aria-pressed', 'false');
    button.addEventListener('click', event => choose(event));
    markerLayer.append(button);
    markers.set(id, { button, point });
    return button;
  }

  for (const item of layout.facilities) {
    addMarker(item.id, item.id, item.kind, vector(item.anchor), event => select(item.id,event));
  }

  function requestDraw() {
    if (scheduled || disposed) return;
    scheduled = true;
    drawFrame = requestAnimationFrame(draw);
  }

  function resetCamera(next: 'iso' | 'top') {
    followedRobot = null;
    controls.target.copy(center);
    camera.position.copy(center).add(next === 'top'
      ? new THREE.Vector3(0, 45, .01) : new THREE.Vector3(22, 33, 25));
    camera.zoom = 1;
    controls.enableRotate = next === 'iso';
    controls.update();
    resize();
  }

  function updateFollow() {
    const actor = followedRobot ? robots.get(followedRobot) : undefined;
    if (!actor) return;
    const next = actor.root.position.clone();
    next.y += .63;
    camera.position.add(next.clone().sub(controls.target));
    controls.target.copy(next);
    controls.update();
  }

  function followRobot(id: string | null) {
    resetCamera('iso');
    if (id) {
      followedRobot = id;
      camera.zoom = 4.2;
      camera.updateProjectionMatrix();
      updateFollow();
    }
    requestDraw();
  }

  function resize() {
    width = Math.max(viewport.clientWidth, 1);
    height = Math.max(viewport.clientHeight, 1);
    const aspect = width / height;
    camera.updateMatrixWorld();
    const right = new THREE.Vector3().setFromMatrixColumn(camera.matrixWorld,0);
    const up = new THREE.Vector3().setFromMatrixColumn(camera.matrixWorld,1);
    const extent = floorCorners.map(point => Math.max(Math.abs(point.dot(right)) / aspect, Math.abs(point.dot(up))));
    const half = Math.max(...extent) * 1.12 + .75;
    camera.top = half;
    camera.bottom = -half;
    camera.left = -half * aspect;
    camera.right = half * aspect;
    camera.updateProjectionMatrix();
    renderer.setSize(width, height, false);
    requestDraw();
  }

  function drawCameraPreview() {
    const target = selection ? robots.get(selection) : undefined;
    if (!target || !cameraView || !cameraCanvas?.clientWidth || !cameraCanvas.clientHeight) return;
    previewMount.copy(target.root.matrixWorld);
    if (cameraView.parent !== 'base_link') {
      const link = target.armFrames?.get(cameraView.parent);
      if (!link) return;
      previewMount.multiply(link);
    }
    const w = Math.min(350, Math.trunc(width), cameraCanvas.clientWidth);
    const h = Math.min(200, Math.trunc(height), cameraCanvas.clientHeight);
    if (w < 1 || h < 1) return;
    const scale = renderer.getPixelRatio();
    const bw = Math.floor(w * scale);
    const bh = Math.floor(h * scale);
    if (cameraCanvas.width !== bw || cameraCanvas.height !== bh) {
      cameraCanvas.width = bw;
      cameraCanvas.height = bh;
    }
    previewCamera.aspect = w / h;
    previewCamera.fov = cameraView.vfov;
    previewCamera.near = cameraView.near;
    previewCamera.updateProjectionMatrix();
    previewCamera.position.copy(cameraView.position).applyMatrix4(previewMount);
    previewCamera.up.copy(cameraView.up).transformDirection(previewMount);
    previewTarget.copy(cameraView.position).add(cameraView.direction).applyMatrix4(previewMount);
    previewCamera.lookAt(previewTarget);
    renderer.setViewport(0, 0, w, h);
    renderer.setScissor(0, 0, w, h);
    renderer.setScissorTest(true);
    for (const material of walls) {
      material.transparent = false;
      material.opacity = 1;
      material.depthWrite = true;
    }
    routeLayer.visible = false;
    renderer.render(world, previewCamera);
    routeLayer.visible = true;
    cameraCanvas.getContext('2d')?.drawImage(renderer.domElement, 0, renderer.domElement.height - bh, bw, bh, 0, 0, bw, bh);
    renderer.setScissorTest(false);
  }

  function draw() {
    scheduled = false;
    world.updateMatrixWorld();
    drawCameraPreview();
    for (const material of walls) {
      material.transparent = true;
      material.opacity = .26;
      material.depthWrite = false;
    }
    renderer.setViewport(0, 0, width, height);
    renderer.render(world, camera);
    const projected = new THREE.Vector3();
    function placeLabel(label: HTMLElement, point: THREE.Vector3, heightOffset = 0) {
      projected.copy(point).y += heightOffset;
      projected.project(camera);
      label.hidden = !(Math.abs(projected.x) < 1 && Math.abs(projected.y) < 1 && Math.abs(projected.z) < 1);
      if (!label.hidden) {
        label.style.left = (projected.x * .5 + .5) * width + 'px';
        label.style.top = (-projected.y * .5 + .5) * height + 'px';
      }
    }
    for (const [key, {button, point}] of markers) {
      placeLabel(button, point);
      button.setAttribute('aria-pressed',String(selection === key));
    }
    for (const {root, label} of parkedRobots.values()) placeLabel(label, root.position, 1.6);
    if (worker?.root.visible) placeLabel(workerLabel, worker.root.position, 1.95);
  }

  const ray = new THREE.Raycaster();
  const pointer = new THREE.Vector2();
  const floor = new THREE.Plane(new THREE.Vector3(0,1,0),0);
  const floorPoint = new THREE.Vector3();
  let pointerDown: Point2 | undefined;

  function pointRay(event: MouseEvent) {
    const box = renderer.domElement.getBoundingClientRect();
    pointer.set((event.clientX - box.left) / box.width * 2 - 1,
      1 - (event.clientY - box.top) / box.height * 2);
    ray.setFromCamera(pointer,camera);
  }

  renderer.domElement.addEventListener('pointermove',event => {
    pointRay(event);
    if (ray.ray.intersectPlane(floor,floorPoint)) direction(floorPoint.x,-floorPoint.z);
  });
  renderer.domElement.addEventListener('pointerdown',event => { pointerDown = [event.clientX,event.clientY]; });
  renderer.domElement.addEventListener('click',event => {
    if (!pointerDown || Math.hypot(pointerDown[0] - event.clientX,pointerDown[1] - event.clientY) > 6) return;
    pointRay(event);
    const targets = [mapAsset.scene,...[...robots.values()].map(item => item.root),
      ...[...pods.values()].map(item => item.model)];
    for (const hit of ray.intersectObjects(targets,true)) {
      for (let node: THREE.Object3D | null = hit.object; node; node = node.parent) {
        if (node.userData.podId) {
          selectPod(node.userData.podId,event);
          return;
        }
        const id = node.userData.robotId || node.userData.assetId;
        if (id && markers.has(id)) {
          select(id,event);
          return;
        }
      }
    }
  });

  function setRobots(poses: RobotPose[]) {
    const active = new Set();
    for (const pose of poses) {
      if (![pose.x, pose.y, pose.yaw].every(Number.isFinite)) continue;
      active.add(pose.id);
      let robot = robots.get(pose.id);
      if (!robot) {
        const root = robotAsset.scene.clone();
        root.userData.robotId = pose.id;
        world.add(root);
        addMarker(pose.id, pose.id.toUpperCase(), 'amr', new THREE.Vector3(), event => select(pose.id,event));
        const links = rig.joints.map(joint => ({joint, node:root.getObjectByName(joint.child)}))
          .filter((link): link is typeof link & {node: THREE.Object3D} => Boolean(link.node));
        for (const {node} of links) node.matrixAutoUpdate = false;
        robot = {root,links};
        robots.set(pose.id,robot);
      }
      const {root} = robot;
      root.position.copy(vector([pose.x, pose.y,pose.z ?? .003]));
      if (pose.quaternion) {
        const [w,x,y,z] = pose.quaternion;
        worldRotation(root.quaternion, [x,y,z,w]);
      } else root.rotation.set(0,pose.yaw,0);
      const frames = pose.arm && rig.forward(pose.arm);
      robot.armFrames = frames;
      if (frames || robot.posed && !pose.quaternion) {
        for (const {joint,node} of robot.links) {
          if (frames) node.matrix.copy(armFrame(frames,joint.child)).multiply(joint.bind);
          else node.matrix.identity();
          node.matrixWorldNeedsUpdate = true;
        }
      }
      robot.posed = Boolean(frames) || Boolean(pose.quaternion && robot.posed);
      const cargo = pose.cargo;
      const mount = cargo === 'rack' ? rackLocal : frames && (cargo === 'pickup' || cargo === 'unload')
        ? armFrame(frames,hand).clone().multiply(cargoMount[cargo]) : null;
      if (mount) {
        if (!robot.pod) {
          robot.pod = podTemplates.raw.clone();
          robot.pod.matrixAutoUpdate = false;
          root.add(robot.pod);
        }
        robot.pod.userData.podId = pose.podId;
        robot.pod.matrix.copy(mount);
        robot.pod.matrixWorldNeedsUpdate = true;
      } else if (robot.pod) {
        root.remove(robot.pod);
        robot.pod = null;
      }
      const marker = markers.get(pose.id);
      if (marker) {
        marker.point.copy(root.position).y += 1.6;
        marker.button.dataset.cargo = cargo || '';
        marker.button.dataset.armStream = frames && pose.quaternion ? 'live' : '';
      }
    }
    for (const [id, robot] of robots) {
      if (active.has(id)) continue;
      world.remove(robot.root);
      robots.delete(id);
      markers.get(id)?.button.remove();
      markers.delete(id);
    }
    updateFollow();
    requestDraw();
  }

  function setParkedRobots(poses: ParkedRobotPose[]) {
    const visible = new Set<string>();
    for (const pose of poses) {
      visible.add(pose.id);
      let robot = parkedRobots.get(pose.id);
      if (!robot) {
        const root = robotAsset.scene.clone();
        const label = document.createElement('span');
        label.className = 'marker';
        label.dataset.kind = 'parked';
        label.dataset.robotId = pose.id;
        label.hidden = true;
        markerLayer.append(label);
        world.add(root);
        robot = {root, label};
        parkedRobots.set(pose.id, robot);
      }
      robot.root.position.copy(vector(pose.position));
      robot.root.rotation.y = pose.yaw;
      robot.label.textContent = pose.charger ? pose.charger.toUpperCase() + ' · 주차' : '주차 로봇';
    }
    for (const [id, robot] of parkedRobots) {
      if (visible.has(id)) continue;
      world.remove(robot.root);
      robot.label.remove();
      parkedRobots.delete(id);
    }
    requestDraw();
  }

  function worldRotation(target: THREE.Quaternion, [x,y,z,w]: Point4) {
    return target.set(x,y,z,w).premultiply(basisRotation).multiply(inverseBasisRotation);
  }

  function setPods(samples: ScenePod[]) {
    const current = new Set();
    for (const pod of samples) {
      current.add(pod.key);
      let item = pods.get(pod.key);
      if (!item) {
        const model = new THREE.Group();
        world.add(model);
        item = {model};
        pods.set(pod.key,item);
      }
      if (item.tone !== pod.tone) {
        item.model.clear();
        item.model.add(podTemplates[pod.tone].clone());
        item.tone = pod.tone;
      }
      item.model.position.copy(vector(pod.position));
      if ('orientation' in pod) worldRotation(item.model.quaternion, pod.orientation);
      else item.model.rotation.set(0,pod.yaw,0);
      item.model.userData.podId = pod.id;
    }
    for (const [key, item] of pods) {
      if (current.has(key)) continue;
      world.remove(item.model);
      pods.delete(key);
    }
    requestDraw();
  }

  function setInventory(stock: ShelfInventory, processingTools: Record<string,ToolPod | undefined>) {
    const samples: ScenePod[] = [];
    for (const facility of layout.facilities) {
      for (const [slot, id] of Object.entries(stock[facility.id] || {})) {
        const position = facility.slots?.[slot];
        const yaw = facility.slot_yaws?.[slot];
        if (!position || yaw === undefined) continue;
        samples.push({key:facility.id + '/' + slot, id, position, yaw,
          tone:facility.kind === 'done' ? 'complete' : 'raw'});
      }
      const tool = processingTools[facility.id];
      const port = tool && facility.ports?.[tool.role];
      if (tool?.pod && port) {
        samples.push({key:facility.id + '/' + port.id, id:tool.pod, tone:tool.tone,
          position:tool.point || port.point, yaw:tool.yaw ?? port.yaw});
      }
    }
    setPods(samples);
  }

  function setLivePods(samples: ColoredPod[]) {
    setPods(samples.filter(pod => pod.visible).map(pod => ({...pod, key:pod.asset})));
  }

  function setCameraPreview(canvas: HTMLCanvasElement | null, id?: string) {
    const view = id ? cameraViews.get(id) : undefined;
    if (cameraCanvas === canvas && cameraView === view) return;
    cameraCanvas = canvas;
    cameraView = view;
    requestDraw();
  }

  function setSelection(id: string | null) {
    selection = id;
    requestDraw();
  }

  function setIndicators(destinations: ReadonlySet<string>) {
    for (const [id,{button}] of markers) button.dataset.destination = String(destinations.has(id));
    requestDraw();
  }

  function setDirections(directions: Directions) {
    const active = new Set();
    for (const [id, {target,color}] of Object.entries(directions)) {
      const actor = robots.get(id);
      if (!actor) continue;
      const origin = actor.root.position.clone();
      origin.y = .08;
      const delta = vector([target[0],target[1],.08]).sub(origin);
      const length = delta.length();
      if (length < .35) continue;
      active.add(id);
      let arrow = arrows.get(id);
      if (!arrow) {
        arrow = new THREE.ArrowHelper(delta.clone().normalize(),origin,length,color,.27,.17);
        const line = arrow.line.material;
        if (!Array.isArray(line)) {
          line.transparent = true;
          line.opacity = .55;
        }
        routeLayer.add(arrow);
        arrows.set(id,arrow);
      }
      arrow.position.copy(origin);
      arrow.setColor(color);
      arrow.setDirection(delta.normalize());
      arrow.setLength(length,.27,.17);
    }
    for (const [id,arrow] of arrows) {
      if (active.has(id)) continue;
      routeLayer.remove(arrow);
      for (const material of [arrow.line.material,arrow.cone.material].flat()) material.dispose();
      arrows.delete(id);
    }
    requestDraw();
  }

  function dispose() {
    disposed = true;
    if (drawFrame !== undefined) cancelAnimationFrame(drawFrame);
    viewportObserver.disconnect();
    controls.dispose();
    disposeMeshes([world,robotAsset.scene,...Object.values(podTemplates)]);
    renderer.dispose();
    renderer.forceContextLoss();
    renderer.domElement.remove();
    markerLayer.replaceChildren();
  }

  controls.addEventListener('change', requestDraw);
  const viewportObserver = new ResizeObserver(resize);
  viewportObserver.observe(viewport);
  resetCamera('iso');
  return {layout, demo, program, transport, resetCamera, followRobot, setRobots, setParkedRobots, setInventory, setLivePods,
    setWorkerActive, setLiveWorkers, stepWorker, setCameraPreview, setSelection, setIndicators, setDirections, dispose};
}

function disposeMeshes(roots: THREE.Object3D[]) {
  const resources = new Set<THREE.BufferGeometry | THREE.Material | THREE.Texture | THREE.Skeleton>();
  for (const root of roots) {
    root.traverse(node => {
      if (node instanceof THREE.SkinnedMesh) resources.add(node.skeleton);
      if (!(node instanceof THREE.Mesh || node instanceof THREE.Line)) return;
      resources.add(node.geometry);
      for (const material of [node.material].flat()) {
        resources.add(material);
        if (material instanceof THREE.MeshStandardMaterial) {
          for (const texture of [material.map,material.normalMap,material.roughnessMap,material.metalnessMap]) {
            if (texture) resources.add(texture);
          }
        }
      }
    });
  }
  for (const resource of resources) resource.dispose();
}
