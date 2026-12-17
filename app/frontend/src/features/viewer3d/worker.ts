import {MathUtils} from 'three';
import type {GLTF} from 'three/addons/loaders/GLTFLoader.js';

export type WorkerState = 'idle' | 'walking' | 'yielding' | 'resumed';
type WorkerFrame = [x: number, y: number, yaw: number, state: WorkerState];

export interface WorkerDemo {
  step: number;
  crossingStart: number;
  crossing: WorkerFrame[];
  patrols: WorkerFrame[][];
  returnWalk: WorkerFrame[];
}

export function createDemoWorker(asset: GLTF, demo: WorkerDemo, floor: number) {
  const root = asset.scene;
  let walk: {frames: WorkerFrame[]; elapsed: number} | undefined;
  let lastPatrol: WorkerFrame[] | undefined;
  let rest = 0;
  let crossed = false;

  function sample(frames: WorkerFrame[], elapsed: number) {
    const index = MathUtils.clamp(elapsed / demo.step, 0, frames.length - 1);
    const lower = Math.floor(index);
    const current = frames[lower];
    const next = frames[Math.min(lower + 1, frames.length - 1)];
    const fraction = index - lower;
    const turn = next[2] - current[2];
    const x = MathUtils.lerp(current[0], next[0], fraction);
    const z = -MathUtils.lerp(current[1], next[1], fraction);
    const yaw = current[2] + Math.atan2(Math.sin(turn), Math.cos(turn)) * fraction;
    const moved = x !== root.position.x || z !== root.position.z || yaw !== root.rotation.y;
    root.position.set(x, floor, z);
    root.rotation.y = yaw;
    return {state:current[3], moved};
  }

  function reset() {
    walk = undefined;
    rest = 0;
    crossed = false;
    sample(demo.crossing, 0);
  }

  function advance(seconds: number, transportTime: number | null): {state: WorkerState; moved: boolean} {
    if (!walk && transportTime !== null && transportTime >= demo.crossingStart) {
      crossed = true;
      return sample(demo.crossing, transportTime - demo.crossingStart);
    }
    if (crossed && transportTime === null) {
      crossed = false;
      walk = {frames:demo.returnWalk, elapsed:0};
    }
    if (!walk && transportTime === null && seconds > 0) {
      rest -= seconds;
      if (rest <= 0) {
        const routes = demo.patrols.filter(route => route !== lastPatrol);
        lastPatrol = routes[Math.floor(Math.random() * routes.length)];
        walk = {frames:lastPatrol, elapsed:0};
      }
    }
    if (!walk) return {state:'idle', moved:false};

    // Every patrol ends at the crossing start, so a pending transport can take over there.
    walk.elapsed += seconds * (transportTime === null ? 1.65 : 3);
    const frame = sample(walk.frames, walk.elapsed);
    if (walk.elapsed >= (walk.frames.length - 1) * demo.step) {
      walk = undefined;
      rest = .65 + Math.random() * 1.3;
    }
    return frame;
  }

  reset();
  return {root, reset, advance};
}
