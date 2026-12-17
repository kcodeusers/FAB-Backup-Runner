import type {ControlState, DeviceStatus, Point2} from "../types/control";

export const TOOL_GEOM: Record<string,{sub: string; min: Point2; max: Point2; dock: Point2; inPort: Point2; outPort: Point2}> = {
  tool1: {sub:"EPR10", min:[-6.529,12.497], max:[-4.0,14.003], dock:[-2.98,13.25], inPort:[-4.1,13.6], outPort:[-4.1,12.9]},
  tool2: {sub:"EOX10", min:[-6.531,8.595], max:[-3.2,11.105], dock:[-2.18,9.85], inPort:[-3.3,10.2], outPort:[-3.3,9.5]},
  tool3: {sub:"LST10", min:[-6.529,5.397], max:[-3.8,7.204], dock:[-2.78,6.3], inPort:[-3.9,6.65], outPort:[-3.9,5.95]},
  tool4: {sub:"DOX10", min:[2.0,-1.527], max:[6.541,-0.023], dock:[0.98,-0.78], inPort:[2.1,-1.1], outPort:[2.1,-0.4]},
  tool5: {sub:"장비 · IO", min:[5.325,13.4], max:[6.525,15.8], dock:[3.78,14.6], inPort:[5.02,15.1], outPort:[5.02,14.1]},
  tool6: {sub:"EPR10_B", min:[-10.0,12.497], max:[-7.471,14.003], dock:[-11.03,13.25], inPort:[-9.9,12.9], outPort:[-9.9,13.6]},
  tool7: {sub:"EOX10_B", min:[-10.8,8.595], max:[-7.469,11.105], dock:[-11.83,9.85], inPort:[-10.7,9.5], outPort:[-10.7,10.2]},
  tool8: {sub:"LST10_B", min:[-10.2,5.396], max:[-7.471,7.203], dock:[-11.23,6.3], inPort:[-10.1,5.95], outPort:[-10.1,6.65]},
};

// 선반 (미완 스토커 s1~s8, 완료 스토커 d1~d5)
export const SHELF_GEOM: Record<string,{kind: string; min: Point2; max: Point2; dir: string}> = {
  s1: {kind:"stocker", dir:"N", min:[-2.02,17.105], max:[-0.38,17.545]},
  s2: {kind:"stocker", dir:"N", min:[0.08,17.105], max:[1.72,17.545]},
  s3: {kind:"stocker", dir:"N", min:[2.18,17.105], max:[3.82,17.545]},
  s4: {kind:"stocker", dir:"E", min:[6.105,10.08], max:[6.545,11.72]},
  s5: {kind:"stocker", dir:"E", min:[6.105,7.98], max:[6.545,9.62]},
  s6: {kind:"stocker", dir:"E", min:[6.105,5.88], max:[6.545,7.52]},
  s7: {kind:"stocker", dir:"E", min:[6.105,3.78], max:[6.545,5.42]},
  s8: {kind:"stocker", dir:"E", min:[6.105,1.68], max:[6.545,3.32]},
  d1: {kind:"done_stocker", dir:"W", min:[-20.545,10.08], max:[-20.105,11.72]},
  d2: {kind:"done_stocker", dir:"W", min:[-20.545,7.98], max:[-20.105,9.62]},
  d3: {kind:"done_stocker", dir:"W", min:[-20.545,5.88], max:[-20.105,7.52]},
  d4: {kind:"done_stocker", dir:"W", min:[-20.545,3.78], max:[-20.105,5.42]},
  d5: {kind:"done_stocker", dir:"W", min:[-20.545,1.68], max:[-20.105,3.32]},
};

export const PROCESS_KR: Record<string,string> = {
  available: "투입 가능",
  awaiting_intake: "인수 대기",
  processing: "가공 중",
  awaiting_pickup: "회수 대기",
  recovering: "회수 중",
  needs_confirmation: "상태 확인 필요",
  not_configured: "미연동",
};

export const AMR_COLORS: Record<string,string> = {
  amr_1: "#22d3ee",
  amr_2: "#38bdf8",
  amr_3: "#a78bfa",
  amr_4: "#34d399",
};

export function getCarriedPods(dev: DeviceStatus) {
  const list = Array.isArray(dev?.carrying) ? [...dev.carrying] : [];
  if (dev?.pod && ["to_tool", "arrived_loaded", "unloading"].includes(dev.phase || "") && !list.includes(dev.pod)) {
    list.unshift(dev.pod);
  }
  return list;
}

export function getPodStage(podId: string, state: ControlState | null) {
  const slot = state?.pod_slots?.[podId];
  if (!slot) return "raw";
  const facId = slot.facility;
  const fs = state?.facility_status?.[facId];
  if (fs?.kind === "done_stocker") return "done";
  if (fs?.kind === "process_tool") {
    if (fs.process_status === "awaiting_pickup" || fs.process_status === "recovering") return "done";
    const outPort = state?.facilities?.[facId]?.process_ports?.output;
    if (outPort && slot.port === outPort) return "done";
  }
  // AMR에 실려 있는 경우: 목적지가 d1~d5면 완성 Pod
  const dev = state?.devices?.[facId];
  if (dev && dev.destination && state?.facilities?.[dev.destination]?.kind === "done_stocker") {
    return "done";
  }
  return "raw";
}
