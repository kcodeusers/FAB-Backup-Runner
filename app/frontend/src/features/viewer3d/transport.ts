import type {Point3} from '../../types/control';
import type {ArmSegment, DriveProgram, TransportFrame, TransportProgram} from './types';

const clamp = (value: number) => Math.max(0, Math.min(1, value));
const ease = (t: number) => t * t * t * (10 + t * (-15 + 6 * t));
const mix = (a: number, b: number, t: number) => a + (b - a) * t;

function sampleRows(rows: number[][], progress: number) {
  const index = progress * (rows.length - 1);
  const low = Math.floor(index);
  const high = Math.min(low + 1,rows.length - 1);
  const a = rows[Math.max(0,low - 1)];
  const b = rows[low];
  const c = rows[high];
  const d = rows[Math.min(high + 1,rows.length - 1)];
  const t = index - low;
  return b.map((value,i) => .5 * (2 * value + (-a[i] + c[i]) * t +
    (2 * a[i] - 5 * value + 4 * c[i] - d[i]) * t*t + (-a[i] + 3 * value - 3 * c[i] + d[i]) * t*t*t));
}

function armTrack(segments: ArmSegment[]) {
  let duration = 0;
  const events: Partial<Record<'attach' | 'detach', {time: number; arm: number[]}>> = {};
  const timeline = segments.map(segment => {
    const start = duration;
    duration += segment.duration;
    if (segment.event) {
      const arm = segment.values.at(-1);
      if (!arm) throw new Error("시연 이벤트의 관절값이 없습니다: " + segment.event);
      events[segment.event] = {time:duration,arm};
    }
    return {...segment,start,end:duration};
  });
  return {
    duration,events,
    sample(time: number) {
      const segment = timeline.find(item => time < item.end) || timeline.at(-1);
      if (!segment) throw new Error("팔 시연 구간이 비어 있습니다.");
      return {label:segment.label,arm:sampleRows(segment.values,ease(clamp((time-segment.start) / segment.duration)))};
    }
  };
}

function driveTrack(route: DriveProgram, startYaw: number, endYaw: number) {
  let total = 0;
  const distances = route.points.map(([x,y],index) => {
    if (index) total += Math.hypot(x-route.points[index-1][0],y-route.points[index-1][1]);
    return total;
  });
  const headings = route.points.map((point,index) => {
    if (index <= 1) return startYaw;
    if (index >= route.points.length-2) return endYaw;
    const previous = route.points[index-1];
    const next = route.points[index+1];
    return Math.atan2(next[1]-previous[1],next[0]-previous[0]);
  });
  return (time: number): Point3 => {
    const distance = clamp(time / route.duration) * total;
    const nextIndex = distances.findIndex(value => value > distance);
    if (nextIndex < 1) {
      const last = route.points.at(-1);
      if (!last) throw new Error("시연 주행 경로가 비어 있습니다.");
      return [...last,endYaw];
    }
    const prevIndex = nextIndex-1;
    const t = (distance-distances[prevIndex]) / (distances[nextIndex]-distances[prevIndex]);
    const from = route.points[prevIndex], to = route.points[nextIndex];
    const turn = headings[nextIndex]-headings[prevIndex];
    return [mix(from[0],to[0],t),mix(from[1],to[1],t),
      headings[prevIndex] + Math.atan2(Math.sin(turn),Math.cos(turn))*ease(t)];
  };
}

export function createTransport(program: TransportProgram) {
  const pickup = armTrack(program.pickup);
  const unload = armTrack(program.unload);
  const drive = driveTrack(program.drive,program.source.dock[2],program.target.dock[2]);
  const unloadStart = pickup.duration + program.drive.duration;
  const duration = unloadStart + unload.duration;
  const travelArm = pickup.sample(0).arm;
  const {attach: pickupAttach, detach: pickupDetach} = pickup.events;
  const {attach: unloadAttach, detach: unloadDetach} = unload.events;
  if (!pickupAttach || !pickupDetach || !unloadAttach || !unloadDetach) {
    throw new Error("시연 경로에 집기 또는 하역 이벤트가 없습니다.");
  }
  return {
    duration,
    pickupHold:pickupAttach.arm, unloadHold:unloadAttach.arm,
    sample(time: number): TransportFrame {
      if (time < pickup.duration) {
        const payload = time < pickupAttach.time ? 'source'
          : time < pickupDetach.time ? 'pickup' : 'rack';
        const stage = payload === 'source' ? 0 : 1;
        return { ...pickup.sample(time), stage, pose:program.source.dock, payload };
      }
      if (time < unloadStart) {
        return {label:'적재한 Pod를 운반 중',arm:travelArm,stage:2,pose:drive(time-pickup.duration),payload:'rack'};
      }
      const elapsed = time - unloadStart;
      const payload = elapsed < unloadAttach.time ? 'rack'
        : elapsed < unloadDetach.time ? 'unload' : 'target';
      return { ...unload.sample(elapsed), stage:3, pose:program.target.dock, payload };
    }
  };
}
