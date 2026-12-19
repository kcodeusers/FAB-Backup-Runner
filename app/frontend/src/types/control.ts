export type Point2 = [number, number];
export type Point3 = [number, number, number];
export type Point4 = [number, number, number, number];

export interface SlotRef {
  facility: string;
  port: string;
}

export interface DeviceStatus {
  phase?: string;
  online?: boolean;
  bridge_online?: boolean;
  enabled?: boolean;
  fault?: boolean;
  ready_for_trip?: boolean;
  unload_ready?: boolean;
  load_feedback?: {phase?: string} | null;
  load_result?: {loaded_slots?: string[]; reasons?: string[]; unload_result?: {reasons?: string[]}} | null;
  docked_at?: string | null;
  job_id?: string | null;
  pod?: string | null;
  carrying?: string[];
  source?: string | null;
  destination?: string | null;
  station?: string | null;
  progress?: number;
}

export interface FacilityConfig {
  kind: string;
  stops?: Array<{
    station_id: string;
    dock: Point3;
    picks?: Array<{team_port: string; rack_slots?: string[]}>;
  }>;
  process_ports?: {input: string; output: string} | null;
}

export interface FacilityStatus {
  kind: string;
  ports?: string[];
  pods: Record<string,string>;
  occupied?: boolean;
  reserved_by?: string | null;
  docked_by?: string | null;
  stock_edit_pending?: boolean | string;
  stock_add_ports: string[];
  stock_remove_pods: string[];
  pickup_pods: string[];
  register_ports?: string[];
  storage_only_ports?: string[];
  inventory_status?: string;
  drop_ports: Record<string,string[]>;
  arm_configured?: boolean;
  process_status?: string | null;
  process?: {pod: string; phase?: string} | null;
}

export interface StockEdit extends SlotRef {
  id: string;
  pod: string;
  action: string;
  status: string;
  reason?: string;
  binding_changed?: boolean;
}

export interface DispatchEntry {
  amr: string;
  pod: string;
  from: string;
  to: string;
  cost: number;
  go?: number;
  leg?: number;
  crowd?: number;
  how?: string;
  others?: Record<string,number>;
}

export interface ControlState {
  devices: Record<string,DeviceStatus>;
  facilities: Record<string,FacilityConfig>;
  facility_status: Record<string,FacilityStatus>;
  pods: Record<string,string>;
  pod_slots: Record<string,SlotRef>;
  nav_pose: Record<string,Point3>;
  map_profile?: string;
  fleet?: boolean;
  auto_dispatch?: boolean;
  paused?: boolean;
  running?: boolean;
  isaac_online?: boolean;
  bridge_online?: boolean;
  stock_edit_online?: boolean;
  amr_capacity?: number;
  dispatch_mode?: string;
  dispatch_wait?: string | null;
  dispatch_log?: DispatchEntry[];
  stock_edits?: StockEdit[];
  stock_restore?: {
    status: string;
    can_start?: boolean;
    blocked?: boolean;
    recovered_jobs?: number;
    scene_id?: string;
    previous_scene_id?: string | null;
    reason?: string;
  } | null;
  scene_owner?: {scene_id: string} | null;
}

export function controlState(snapshot: Partial<ControlState> = {}): ControlState {
  return {
    ...snapshot,
    devices:snapshot.devices ?? {},
    facilities:snapshot.facilities ?? {},
    facility_status:snapshot.facility_status ?? {},
    pods:snapshot.pods ?? {},
    pod_slots:snapshot.pod_slots ?? {},
    nav_pose:snapshot.nav_pose ?? {},
  };
}

export interface AmrPose {
  id: string;
  x: number;
  y: number;
  z?: number;
  yaw: number;
  /** ROS odometry is relayed in w,x,y,z order. */
  quaternion?: Point4;
  arm?: number[];
}

export interface PodPose {
  id: string;
  asset: string;
  position: Point3;
  /** The Isaac Pod topic uses x,y,z,w order. */
  orientation: Point4;
  where: 'hand' | 'rack' | 'scene';
  holder: string | null;
  visible: boolean;
}

export interface ParkedRobotPose {
  id: string;
  charger: 'c1' | 'c2' | 'c3' | 'c4' | null;
  position: Point3;
  yaw: number;
}

export interface Telemetry {
  poses?: AmrPose[];
  pod_frame?: {
    stamp: number;
    frame_id: 'world';
    scene_id: string | null;
    pods: PodPose[];
  } | null;
  /** Isaac 작업자 자세 (/fabflow/workers/poses). position 은 발밑 [x, y, z] m, yaw 는 월드 Z축 rad */
  worker_frame?: {
    stamp: number;
    frame_id: 'world';
    scene_id: string | null;
    workers: {id: string; position: [number, number, number]; yaw: number; state: 'walking' | 'yielding' | 'idle'}[];
  } | null;
  parked_frame?: {
    stamp: number;
    frame_id: 'world';
    scene_id: string | null;
    robots: ParkedRobotPose[];
  } | null;
}
