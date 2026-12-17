import type {AmrPose, ControlState, SlotRef} from "../types/control";
import type {Directions, TransportFrame, TransportProgram} from "./viewer3d/types";

export interface MapOptions {
  demo: boolean;
  selectedSlots: ReadonlyMap<string, SlotRef>;
  destinations: ReadonlySet<string>;
  routes: Directions;
}

export interface MapCallbacks {
  root: HTMLElement;
  selectItem: (id: string, event?: MouseEvent) => void;
  selectSlot: (facility: string, port: string, event: MouseEvent) => void;
  selectPod: (id: string, event: MouseEvent) => void;
  direction: (x: number, y: number) => void;
  closeSelection: () => void;
  selectHome: (count: number) => void;
  startTransport: (program: TransportProgram) => string | null;
  transportPhase: (program: TransportProgram, pod: string, frame: TransportFrame) => void;
}

export interface MapController {
  layout: {facilities: Array<{id: string; kind: string; slots?: Record<string, unknown>}>};
  render: (state: ControlState, options: MapOptions) => void;
  select: (id: string | null) => void;
  robotPose: (id: string | null) => AmrPose | undefined;
  updateDetail?: () => void;
  isTransporting: () => boolean;
  dispose: () => void;
}
