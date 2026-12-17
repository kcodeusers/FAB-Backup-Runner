import type {AmrPose, Point2, Point3, Point4, PodPose, SlotRef} from '../../types/control';

export interface CameraSpec {
  id: string;
  label: string;
  parent: string;
  transform: [Point4, Point4, Point4, Point4];
  vfov: number;
  near: number;
}

interface PortSpec {
  id: string;
  point: Point3;
  yaw: number;
}

export interface Layout {
  floor: [Point3, Point3];
  facilities: Array<{
    id: string;
    kind: string;
    anchor: Point3;
    slots?: Record<string,Point3>;
    slot_yaws?: Record<string,number>;
    ports?: Record<PortRole,PortSpec>;
  }>;
  cameras: CameraSpec[];
}

export interface JointSpec {
  parent: string;
  child: string;
  a: number[];
  b_inverse: number[];
  bind_inverse: number[];
  axis: 'X' | 'Y' | 'Z';
  channel: number | null;
  type: 'fixed' | 'rotation' | 'translation';
}

export interface ArmSegment {
  label: string;
  duration: number;
  event: 'attach' | 'detach' | null;
  values: number[][];
}

export interface DriveProgram {
  points: Point2[];
  duration: number;
}

export interface TransportProgram {
  source: SlotRef & {dock: Point3};
  target: SlotRef & {dock: Point3; point: Point3; yaw: number};
  rack: Point4;
  pickup: ArmSegment[];
  unload: ArmSegment[];
  drive: DriveProgram;
}

export type PayloadStage = 'source' | 'pickup' | 'rack' | 'unload' | 'target';

export interface TransportFrame {
  label: string;
  arm: number[];
  pose: Point3;
  stage: 0 | 1 | 2 | 3;
  payload: PayloadStage;
}

export type RobotPose = AmrPose & {cargo?: PayloadStage; podId?: string};
export type PodTone = 'raw' | 'complete' | 'unknown';
export type ColoredPod = PodPose & {tone: PodTone};
export type ShelfInventory = Record<string,Record<string,string>>;
export type PortRole = 'input' | 'output';

export interface ToolPod {
  pod: string;
  role: PortRole;
  tone: PodTone;
  point?: Point3;
  yaw?: number;
}

export type Directions = Record<string,{target: Point2; color: string}>;

export interface SceneCallbacks {
  select: (id:string,event:MouseEvent) => void;
  selectPod: (id:string,event:MouseEvent) => void;
  direction: (x:number,y:number) => void;
}
