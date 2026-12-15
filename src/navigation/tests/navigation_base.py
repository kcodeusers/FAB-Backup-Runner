"""Real FABMOVER practice-scene trial; original asset and baseline untouched.

L6: Task observations -> Controller wheel action -> main applies action.
Only wheel DOFs are commanded. Arm/gripper retain authored USD drive targets.
Ground-truth observations are control-development evidence, not localization.
"""
import argparse
import json
import math
import os
from pathlib import Path
import sys
import time
p = argparse.ArgumentParser()
p.add_argument('--run-dir', type=Path, required=True)
p.add_argument('--ros', action='store_true')
p.add_argument('--scene', type=Path, help='Optional combined scene wrapper')
p.add_argument('--runtime-candidate',type=Path)
p.add_argument('--config-only',action='store_true')
p.add_argument('--startup-smoke-steps',type=int,default=0)
p.add_argument('--control-profile',type=Path)
p.add_argument('--follow-camera',action='store_true')
p.add_argument('--gui', action='store_true')
p.add_argument('--stationary-only', action='store_true')
p.add_argument('--contacts', action='store_true')
p.add_argument('--duration', type=float, default=34.0)
p.add_argument('--physics-candidate', choices=['cylinder_mesh_d500'])
p.add_argument('--team-root', type=Path, default=Path(__file__).resolve().parents[3])
pass
a, _ = p.parse_known_args()
TEAM = a.team_root.resolve() / 'isaacpjt'
trial_profile=json.loads((a.run_dir.parent/'profile/config/smoke.json').read_text()) if a.ros else {}
sensor_sync_step=trial_profile.get('lidar',{}).get('synchronized_step',False)
ASSET = TEAM / 'amr_arm'
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from drive_contract import effective_configuration,load_runtime
from scene_contract import resolve_scene, compose_scene
control_profile=json.loads(a.control_profile.read_text()) if a.control_profile else {}
candidate=a.runtime_candidate or (trial_profile.get('asset_runtime',{}).get('root') if (trial_profile.get('asset_runtime',{}).get('candidate') or trial_profile.get('asset_runtime',{}).get('source_snapshot')) else None)
cfg,trial_profile=effective_configuration(ASSET,trial_profile,candidate)
if a.scene:
    trial_profile.setdefault('scene',{}).update(composition='wrapper',wrapper=str(a.scene.resolve(strict=True)))
SCENE=resolve_scene(a.team_root,trial_profile);trial_profile['scene']=SCENE
ROBOT_PRIM=SCENE['robot_prim'];trial_profile['floor_prim']=SCENE['floor_prim']
MECANUM=cfg['base']['drive']=='mecanum_4wd'
PHYSICS_DT=cfg['runtime']['physics_dt_s'] if MECANUM else 1/120
PUBLISH_STRIDE=max(1,round((1/60)/PHYSICS_DT))
if not MECANUM:
    cfg['base']['command_smoothing'].update(control_profile.get('command_smoothing',{}))
    cfg['base']['cmd_vel_limits_proposal'].update(control_profile.get('cmd_vel_limits',{}))
if a.config_only:
    print(json.dumps(dict(drive=cfg['base']['drive'],runtime=trial_profile.get('asset_runtime'),physics_dt_s=PHYSICS_DT,scope='configuration only;no Isaac/ROS process started'),indent=2));sys.exit(0)
if MECANUM:load_runtime(trial_profile['asset_runtime']['root'])  # fail before GPU startup if reviewed external API is unavailable
from motion_limiter import MotionLimiter
from wheel_angle_hold import WheelAngleHold
from mecanum_runtime_adapter import MecanumRuntimeAdapter
from isaacsim import SimulationApp
app = SimulationApp({'enable_motion_bvh': trial_profile.get('lidar',{}).get('motion_bvh',False), 'headless': not a.gui, 'width': 1280, 'height': 900,'extra_args':(['--/exts/isaacsim.core.throttling/enable_async=false'] if trial_profile.get('lidar',{}).get('disable_async_rendering',False) else [])+(['--/app/sensors/nv/lidar/outputBufferOnGPU=false'] if trial_profile.get('lidar',{}).get('cpu_lidar_buffer',False) else [])})
import carb
render_settings=carb.settings.get_settings()
if trial_profile.get('lidar',{}).get('cpu_lidar_buffer',False):render_settings.set('/app/sensors/nv/lidar/outputBufferOnGPU',False)
render_timing_before={key:render_settings.get(key) for key in ['/app/asyncRendering','/app/asyncRenderingLowLatency','/omni/replicator/asyncRendering','/app/sensors/nv/lidar/outputBufferOnGPU']}
if trial_profile.get('lidar',{}).get('disable_async_rendering',False):
    for key in render_timing_before:render_settings.set(key,False)
import numpy as np
import omni.usd
from pxr import Sdf, UsdPhysics, PhysxSchema, PhysicsSchemaTools
from isaacsim.core.api import World
from isaacsim.core.api.tasks import BaseTask
from isaacsim.core.api.controllers import BaseController
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.utils.viewports import set_camera_view

class PracticeTask(BaseTask):

    def __init__(self):
        super().__init__('practice_task')

    @staticmethod
    def prepare_stage():
        ctx = omni.usd.get_context()
        ctx.new_stage()
        stage = ctx.get_stage()
        compose_scene(stage, SCENE)
        for key in ('robot_prim','floor_prim'):
            if not stage.GetPrimAtPath(SCENE[key]).IsValid():raise ValueError('Scene prim missing: '+key+' '+SCENE[key])
        stage.SetEditTarget(stage.GetRootLayer())
        from pxr import UsdGeom
        arm_prim=stage.GetPrimAtPath(ROBOT_PRIM+'/Manipulator/links/arm_base_link_inertia')
        base_prim=stage.GetPrimAtPath(ROBOT_PRIM+'/links/base_link')
        cache=UsdGeom.XformCache()
        transform=cache.GetLocalToWorldTransform(arm_prim)*cache.GetLocalToWorldTransform(base_prim).GetInverse()  # sibling frames, row-vector USD matrices
        scene_readback=dict(scene_contract=SCENE,meters_per_unit=UsdGeom.GetStageMetersPerUnit(stage),up_axis=str(UsdGeom.GetStageUpAxis(stage)),floor_collision=stage.GetPrimAtPath(SCENE['floor_prim']).HasAPI(UsdPhysics.CollisionAPI),arm_mount_body_T_arm_row_matrix=[[float(v)for v in row]for row in transform],arm_mount_source='authored fixed USD transform before physics;not current-pose capture',team_root_Z_approved=False)
        (a.run_dir/'scene_preflight.json').write_text(json.dumps(scene_readback,indent=2))
        if a.ros:
            trial=json.loads((a.run_dir.parent/'profile/config/smoke.json').read_text())
            if trial.get('lidar',{}).get('gmo_audit',False):
                for label in ['front','rear']:
                    sensor=stage.GetPrimAtPath(ROBOT_PRIM+'/links/base_link/sensors/lidar_'+label+'/microScan3/sensor')
                    sensor.GetAttribute('omni:sensor:Core:auxOutputType').Set('BASIC')
            if trial.get('lidar',{}).get('author_tick_hz'):
                for label in ['front','rear']:
                    sensor=stage.GetPrimAtPath(ROBOT_PRIM+'/links/base_link/sensors/lidar_'+label+'/microScan3/sensor')
                    sensor.GetAttribute('omni:sensor:tickRate').Set(float(trial['lidar']['author_tick_hz']))
            if trial.get('initial_pose'):
                from pxr import UsdGeom,Gf
                x,y,yaw=trial['initial_pose'];xf=UsdGeom.Xformable(stage.GetPrimAtPath(ROBOT_PRIM))
                ops={op.GetOpName():op for op in xf.GetOrderedXformOps()}
                ops['xformOp:translate'].Set(Gf.Vec3d(x,y,.003));ops['xformOp:orient'].Set(Gf.Quatf(__import__('math').cos(yaw/2),0.,0.,__import__('math').sin(yaw/2)))
            if trial.get('test_fixtures'):
                from pxr import UsdGeom,Gf
                for item in trial['test_fixtures']:
                    prim=UsdGeom.Cube.Define(stage,'/World/LidarTest/'+item['id']);prim.CreateSizeAttr(1.)
                    prim.AddTranslateOp().Set(Gf.Vec3d(*item['position']));prim.AddScaleOp().Set(Gf.Vec3f(*item['size']));prim.CreateDisplayColorAttr([Gf.Vec3f(1.,.12,.08)])
                    UsdPhysics.CollisionAPI.Apply(prim.GetPrim())
                    if a.contacts and trial.get('fixture_contacts_only',False):PhysxSchema.PhysxContactReportAPI.Apply(prim.GetPrim()).CreateThresholdAttr(0.)
                    if item.get('activate_at_sim_s',0)>0 or 'activate_when_speed_mps' in item:prim.GetPrim().SetActive(False)
        for peer in trial_profile.get('test_robot_peers',[]):
            from pxr import UsdGeom,Gf,Sdf
            prim=UsdGeom.Xform.Define(stage,peer['robot_prim']).GetPrim();prim.GetReferences().AddReference(str(ASSET/'robot.usda'),'/FABMOVER')
            x,y,yaw=peer['initial_pose']
            prim.CreateAttribute('xformOp:translate',Sdf.ValueTypeNames.Double3).Set(Gf.Vec3d(x,y,.003))
            prim.CreateAttribute('xformOp:orient',Sdf.ValueTypeNames.Quatf).Set(Gf.Quatf(math.cos(yaw/2),0.,0.,math.sin(yaw/2)))
            prim.CreateAttribute('xformOpOrder',Sdf.ValueTypeNames.TokenArray).Set(['xformOp:translate','xformOp:orient'])
            if trial_profile.get('lidar',{}).get('gmo_audit',False):
                for label in ['front','rear']:stage.GetPrimAtPath(peer['robot_prim']+'/links/base_link/sensors/lidar_'+label+'/microScan3/sensor').GetAttribute('omni:sensor:Core:auxOutputType').Set('BASIC')
        if a.physics_candidate and MECANUM:raise ValueError('Differential contact candidate cannot be applied to mecanum asset')
        if a.physics_candidate:
            from cylinder_contact_candidate import apply
            apply(stage)
            for peer in trial_profile.get('test_robot_peers',[]):apply(stage,peer['robot_prim'],floor_override=False)
        if a.contacts and not trial_profile.get('fixture_contacts_only',False):
            roots=[ROBOT_PRIM]+[p['robot_prim'] for p in trial_profile.get('test_robot_peers',[])]
            actors={root:[p for p in stage.Traverse() if str(p.GetPath()).startswith(root+'/') and p.HasAPI(UsdPhysics.RigidBodyAPI)] for root in roots}
            setup=[]
            for root,parts in actors.items():
                for prim in parts:
                    api=PhysxSchema.PhysxContactReportAPI.Apply(prim);api.CreateThresholdAttr(0.0)
                    targets=[p.GetPath() for r,body in actors.items() if r!=root for p in body]
                    if trial_profile.get('robot_pair_contacts_only',False):
                        assert targets,'Expected live peer rigid bodies for contact measurement'
                        api.CreateReportPairsRel().SetTargets(targets)
                    setup.append(dict(actor=str(prim.GetPath()),targets=[str(x) for x in targets] if trial_profile.get('robot_pair_contacts_only',False) else 'all'))
            (a.run_dir/'contact_setup.json').write_text(json.dumps(setup,indent=2))
        if a.ros:
            trial=json.loads((a.run_dir.parent/'profile/config/smoke.json').read_text())
            if trial.get('station_catalog'):
                from station_catalog import inspect_catalog
                definition=json.loads((a.run_dir.parent/'profile/config'/trial['station_catalog']).read_text())
                inspection=inspect_catalog(stage,definition,trial['stations'])
                (a.run_dir/'station_preflight.json').write_text(json.dumps(inspection,indent=2))
        for _ in range(12):
            app.update()
        return stage

    def set_up_scene(self, scene):
        super().set_up_scene(scene)
        self.robot = scene.add(SingleArticulation(ROBOT_PRIM, name='fabmover'))
        self._task_objects[self.robot.name] = self.robot
        self.peer_robots={}
        for spec in trial_profile.get('test_robot_peers',[]):
            robot=scene.add(SingleArticulation(spec['robot_prim'],name=spec['robot_id']));self.peer_robots[spec['robot_id']]=robot;self._task_objects[robot.name]=robot

        self.contacts={}
        if MECANUM:
            from isaacsim.core.prims import RigidPrim
            paths={self.robot.name:ROBOT_PRIM}
            paths.update({spec['robot_id']:spec['robot_prim'] for spec in trial_profile.get('test_robot_peers',[])})
            for name,path in paths.items():
                self.contacts[name]=scene.add(RigidPrim(path+'/links/.*_roller_.*',name=name+'_ground_contacts',track_contact_forces=True,contact_filter_prim_paths_expr=[trial_profile['floor_prim']],max_contact_count=4096,reset_xform_properties=False,disable_stablization=False))

    def post_reset(self):
        stage=omni.usd.get_context().get_stage()
        for item in trial_profile.get('test_fixtures',[]):stage.GetPrimAtPath('/World/LidarTest/'+item['id']).SetActive(item.get('activate_at_sim_s',0)<=0 and 'activate_when_speed_mps' not in item)

    @staticmethod
    def read_robot(robot,wi):
        pos, q = robot.get_world_pose()
        vel = robot.get_linear_velocity()
        yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
        return dict(position=pos, orientation=q, linear_velocity=vel, body_v=float(math.cos(yaw) * vel[0] + math.sin(yaw) * vel[1]), body_y=float(-math.sin(yaw)*vel[0]+math.cos(yaw)*vel[1]), angular_velocity=robot.get_angular_velocity(), wheel_velocity=robot.get_joint_velocities()[wi], wheel_position=robot.get_joint_positions()[wi], source_world_position=pos)

    def get_observations(self):
        return {'fabmover':self.read_robot(self.robot,self.wi)}

class PracticeController(BaseController):

    def __init__(self, indices):
        super().__init__('asset_wheel_controller')
        self.indices = indices
        self.reset()

    def reset(self):
        self.runtime_adapter=None
        self.limiter = None if MECANUM else MotionLimiter(cfg['base'])
        self.applied_command = [0.0, 0.0, 0.0] if MECANUM else [0.0, 0.0]
        options = trial_profile.get('parking_hold',{})
        self.parking = WheelAngleHold(options,cfg['base']['wheel_radius_assumption_m'],cfg['base']['wheel_track_assumption_m']) if options.get('enabled',False) and not MECANUM else None

    def bind_runtime(self,robot,stage,path,profile,contact):
        import omni.timeline
        self.runtime_adapter=MecanumRuntimeAdapter(robot,stage,path,cfg,profile,contact,omni.timeline.get_timeline_interface())

    def enforce_work_pose(self,bridge):
        if self.runtime_adapter is not None:return self.runtime_adapter.enforce_work_pose(bridge)

    def forward(self, request, valid=True, measured_w=0.0, measured_v=0.0, mode=None, wheel_positions=None, parking_permitted=False, now=None, bridge=None):
        if MECANUM:
            if self.runtime_adapter is None or now is None or bridge is None:raise RuntimeError('Bind one asset runtime and supply current physics time/Bridge before applying mecanum action')
            action=self.runtime_adapter.forward(request,now,valid,bridge);self.applied_command=self.runtime_adapter.applied_command[:];return action
        request = list(request)
        intentional = (self.parking is not None and parking_permitted
                       and (not valid or mode == 'DOCKING')
                       and mode in ('DOCKING','DOCKED','ARM_HOLD','WAIT_DEPARTURE','COMPLETE')
                       and all(abs(x) < 1e-9 for x in request)
                       and wheel_positions is not None)
        settled = abs(measured_v) <= .003 and abs(measured_w) <= .005
        if intentional and (self.parking.anchor is not None or settled):
            if self.parking.anchor is None:
                self.limiter.fault_zero_request()  # preserve zero at handover
            request = self.parking.command(wheel_positions)
            self.applied_command = list(self.limiter.step(*request))
        else:
            if self.parking is not None:self.parking.reset()
            self.applied_command = list(self.limiter.step(*request) if valid else self.limiter.fault_zero_request())
        v, w = self.applied_command
        r = cfg['base']['wheel_radius_assumption_m']
        b = cfg['base']['wheel_track_assumption_m']
        return ArticulationAction(joint_velocities=np.array([(v - w * b / 2) / r, (v + w * b / 2) / r]), joint_indices=self.indices)

def probe_request(t):
    if t < 3:
        return ('stationary', (0.0, 0.0))
    if t < 9:
        return ('forward', (0.1, 0.0))
    if t < 13:
        return ('stop', (0.0, 0.0))
    if t < 19:
        return ('reverse', (-0.1, 0.0))
    if t < 23:
        return ('stop', (0.0, 0.0))
    if t < 29:
        return ('turn', (0.0, 0.1))
    return ('final_stop', (0.0, 0.0))

def run(step_hook=None):
    a.run_dir.mkdir(parents=True, exist_ok=True)
    if MECANUM and step_hook is not None and not (getattr(step_hook,'supports_mecanum_work_permit',False) and getattr(step_hook,'supports_station_work_fixture',False) and getattr(step_hook,'supports_work_cycle_v5',False)):
        raise RuntimeError('Legacy arm step_hook is not authorised for mecanum: remove hold_base pose/velocity writes and connect fresh work permit and station fixture contract before enabling this hook')
    stage = PracticeTask.prepare_stage()
    world = World(stage_units_in_meters=1.0, physics_dt=PHYSICS_DT, rendering_dt=PHYSICS_DT if sensor_sync_step else 1/60, physics_prim_path='/World/PhysicsScene')
    task = PracticeTask()
    world.add_task(task)
    world.reset()
    robot = task.robot
    names = list(robot.dof_names)
    task.wi = np.array([names.index(n) for n in cfg['base']['drive_joint_names']])
    controller = PracticeController(task.wi)
    if MECANUM:controller.bind_runtime(robot,stage,ROBOT_PRIM,trial_profile,task.contacts[robot.name])
    set_camera_view(eye=[0., 6., 16.], target=[0., 7., 0.]) if trial_profile.get('test_mode')=='sensor_view' else set_camera_view(eye=[4.0, 5.0, 5.0], target=[0.0, 0.0, 0.6])
    # Display-only viewpoint; never a camera sensor or control input.
    if trial_profile.get('viewport_view'):
        view=trial_profile['viewport_view']
        set_camera_view(eye=view['eye'],target=view['target'])
    metadata = dict(asset=str(ASSET / 'robot.usda'), scene=SCENE['environment'],wrapper=SCENE['wrapper'],scene_contract=SCENE, dof_names=names, wheel_indices=task.wi.tolist(), position_source='simulator_ground_truth', commanded_dofs=cfg['base']['drive_joint_names'], arm_gripper='authored USD drive targets unchanged', wheel_damping_sim_profile=500 if a.physics_candidate else None, runtime_wheel_damping=robot._articulation_view._physics_view.get_dof_dampings()[0][task.wi].tolist(), actual_asset_trial=True, sensors_localization_validated=False)
    metadata['render_timing_before']=render_timing_before
    metadata['render_timing_effective']={key:render_settings.get(key) for key in render_timing_before}
    metadata['sensor_synchronized_step']=sensor_sync_step
    metadata['physics_hz']=round(1/PHYSICS_DT)
    metadata['asset_runtime']=trial_profile.get('asset_runtime')
    metadata['render_hz']=round(1/PHYSICS_DT) if sensor_sync_step else 60
    metadata['body_velocity_feedback'] = False
    metadata['parking_hold'] = trial_profile.get('parking_hold',{'enabled':False})
    metadata['wheel_position_feedback'] = bool(controller.parking)
    metadata['control_profile']=control_profile
    metadata['physics_candidate'] = a.physics_candidate
    metadata['test_overrides'] = {k: v for k, v in vars(a).items() if k.startswith('diagnostic_')}
    metadata['tires'] = {}
    for side in ([] if MECANUM else ['left','right']):
        prim = stage.GetPrimAtPath(f"{ROBOT_PRIM}/links/{side}_wheel/collision/{'diagnostic_tire' if a.physics_candidate else 'tire'}")
        api = PhysxSchema.PhysxCollisionAPI(prim)
        metadata['tires'][side] = dict(path=str(prim.GetPath()), active=prim.IsActive(), shape=prim.GetTypeName(), contact_offset=api.GetContactOffsetAttr().Get(), rest_offset=api.GetRestOffsetAttr().Get())
    pc = world.get_physics_context()
    metadata['physics'] = dict(solver=str(pc.get_solver_type()), gpu_dynamics=bool(pc.is_gpu_dynamics_enabled()), position_iterations=int(robot.get_solver_position_iteration_count()), velocity_iterations=int(robot.get_solver_velocity_iteration_count()), runtime_max_force=robot._articulation_view._physics_view.get_dof_max_forces()[0][task.wi].tolist())
    (a.run_dir / 'metadata.json').write_text(json.dumps(metadata, indent=2))
    from types import SimpleNamespace
    local_bridge=SimpleNamespace(requested_mode=lambda:'travel',current_payload_feedback=lambda:None,travel_posture=None,drive_status=None,current_work_reference=lambda:None)
    bridge = None
    native_sensors = None
    peers=[]
    wall_budget=150.
    if a.ros:
        from isaacsim.core.utils.extensions import enable_extension
        enable_extension('isaacsim.ros2.bridge')
        app.update()
        import rclpy
        from navigation_bridge import AmrBridge
        rclpy.init()
        profile = json.loads((a.run_dir.parent / 'profile/config/smoke.json').read_text())
        bridge = AmrBridge(profile, a.run_dir)
        if profile.get('lidar',{}).get('enabled',False):
            from native_lidar import NativeLidar
            import omni.timeline
            timeline=omni.timeline.get_timeline_interface()
            def timing_snapshot():
                return dict(physics_dt=world.get_physics_dt(),rendering_dt=world.get_rendering_dt(),stage_time_codes_per_second=stage.GetTimeCodesPerSecond(),timeline_time_codes_per_second=timeline.get_time_codes_per_seconds(),target_fps=timeline.get_target_framerate(),block_on_render=world.get_block_on_render())
            timing=dict(before_sensor_attach=timing_snapshot())
            native_sensors=NativeLidar(stage,ROBOT_PRIM,bridge,ASSET,a.run_dir,profile['lidar'])
            timing['after_sensor_attach']=timing_snapshot()
            if profile['lidar'].get('restore_world_timing_after_attach',False):
                world.set_simulation_dt(physics_dt=PHYSICS_DT,rendering_dt=PHYSICS_DT if sensor_sync_step else 1/60)
                timeline.set_target_framerate(float(1/PHYSICS_DT if sensor_sync_step else 60))
            if profile['lidar'].get('block_on_render',False):world.set_block_on_render(True)
            timing['effective']=timing_snapshot()
            (a.run_dir/'sensor_timing_setup.json').write_text(json.dumps(timing,indent=2)+'\n')
        wall_budget=profile.get('wall_watchdog_s',260)+20
        from std_msgs.msg import String
        bridge.external_mode = 'STARTING'

        def state_received(message):
            bridge.receive_state(message)
        bridge.node.create_subscription(String, 'state', state_received, 10)
        if profile.get('test_robot_peers'):
            from peer_robot_io import PeerRobotIO
            for spec in profile['test_robot_peers']:
                peer_out=a.run_dir.parent/'peers'/spec['robot_id']/'run'
                peers.append(PeerRobotIO(task,spec,stage,ASSET,peer_out,PracticeController,cfg['base']['drive_joint_names']))
    # 같은 물리 루프에서 각 팔에 해당 AMR의 컨트롤러와 ROS 입출력을 전달합니다.
    task.peer_io = {peer.cfg['robot_id']: peer for peer in peers}
    envelope_logger=None
    if trial_profile.get('measure_runtime_envelope',False):
        from runtime_envelope import RuntimeEnvelope
        targets={trial_profile['robot_id']:(ROBOT_PRIM,task.robot,task.wi)}
        targets.update({p.cfg['robot_id']:(spec['robot_prim'],p.robot,p.wi) for p,spec in zip(peers,trial_profile.get('test_robot_peers',[]))})
        envelope_logger=RuntimeEnvelope(stage,targets,task,a.run_dir)
    log = (a.run_dir / 'asset_physics.jsonl').open('w')
    command_log=(a.run_dir/'commands.jsonl').open('w')
    contact_log = (a.run_dir / 'contacts.jsonl').open('w') if a.contacts else None
    if a.contacts:
        from omni.physx import get_physx_simulation_interface
    reset_needed = False
    captured_mode = None
    capture_count = 0
    frame = 0
    all_finished_since=None
    activated_fixtures=set()
    fixture_speed_since={}
    fixture_events=(a.run_dir/'fixture_events.jsonl').open('w')
    start = time.monotonic()
    runtime_failed=False
    try:
        while app.is_running() and time.monotonic() - start < wall_budget:
            tick = time.monotonic()
            if not MECANUM:
                if step_hook and step_hook(world, task, controller, bridge) is False:break
                world.step(render=sensor_sync_step)
                if not sensor_sync_step and frame % PUBLISH_STRIDE == 0:
                    if trial_profile.get('lidar',{}).get('render_backend')=='replicator_sync':
                        import omni.replicator.core as rep
                        rep.orchestrator.step(delta_time=0.,pause_timeline=False,wait_for_render=True)
                    else:world.render()
            if bridge:
                rclpy.spin_once(bridge.node, timeout_sec=0.0)
                if bridge.finished and all(p.bridge.finished or p.cfg.get('test_role')=='stationary' for p in peers):
                    if all_finished_since is None:
                        all_finished_since=float(world.current_time)
                        (a.run_dir/'post_completion_observation_start.json').write_text(json.dumps(dict(sim=all_finished_since,duration_sim_s=trial_profile.get('post_completion_observe_sim_s',0.))))
                    if float(world.current_time)-all_finished_since >= trial_profile.get('post_completion_observe_sim_s',0.):
                        (a.run_dir/'post_completion_observation_done.json').write_text(json.dumps(dict(start_sim=all_finished_since,end_sim=float(world.current_time))))
                        break
            if world.is_stopped() and (not reset_needed):
                reset_needed = True
                controller.reset()
                if bridge:
                    bridge.invalidate('stop')
                for peer in peers:peer.reset('stop')
                if native_sensors:native_sensors.reset()
            if not world.is_playing():
                time.sleep(0.005)
                continue
            if reset_needed:
                world.reset()
                activated_fixtures.clear()
                fixture_speed_since.clear()
                controller.reset()
                if MECANUM:controller.bind_runtime(robot,stage,ROBOT_PRIM,trial_profile,task.contacts[robot.name])
                if bridge:
                    bridge.invalidate('reset')
                for peer in peers:peer.reset('reset')
                if envelope_logger:envelope_logger.reset()
                if native_sensors:native_sensors.reset()
                frame = 0
                all_finished_since=None
                reset_needed = False
                continue
            if MECANUM:
                if step_hook:step_hook.prepare_frame(world,task,controller,bridge)  # I/O even while permission is absent
                controller.enforce_work_pose(bridge if bridge else local_bridge)
                for peer in peers:peer.controller.enforce_work_pose(peer.bridge)
            o = world.get_observations()['fabmover']
            t = float(world.current_time)
            for item in trial_profile.get('test_fixtures',[]):
                if item['id'] in activated_fixtures:continue
                if 'activate_when_speed_mps' in item:
                    # Observation-based scenario timing only. Obstacle input still
                    # comes from the physical USD object and real native LiDAR.
                    if bridge and bridge.external_mode=='NAVIGATING' and o['body_v']>=item['activate_when_speed_mps'] and controller.applied_command[0]>=item['activate_when_speed_mps']:
                        fixture_speed_since.setdefault(item['id'],t)
                    else:fixture_speed_since.pop(item['id'],None)
                    since=fixture_speed_since.get(item['id'])
                    ready=since is not None and t-since>=item.get('speed_hold_s',1.)
                else:ready=item.get('activate_at_sim_s',0)>0 and t>=item['activate_at_sim_s']
                # Test-stimulus boundary: never insert a box too late on the
                # finite commissioning runway. This does not control the robot.
                if item.get('activate_before_y_m') is not None:
                    ready=ready and o['position'][1]<=item['activate_before_y_m']
                if ready:
                    stage.GetPrimAtPath('/World/LidarTest/'+item['id']).SetActive(True);activated_fixtures.add(item['id'])
                    fixture_events.write(json.dumps(dict(event='normal_obstacle_activated',id=item['id'],sim=t,wall=time.monotonic(),position=item['position'],size=item['size'],robot_pose_at_activation=o['position'].tolist(),actual_body_v_mps=o['body_v'],shaped_command_at_activation=controller.applied_command,actual_yaw_rate_rps=float(o['angular_velocity'][2]),speed_hold_since_sim=fixture_speed_since.get(item['id']),obstacle_input='actual USD geometry rendered by native LiDAR; no GT costmap injection'))+'\n');fixture_events.flush()
            if bridge:
                valid = not bridge.finished and not bridge.reset_inhibit and 0 <= time.monotonic() - bridge.latest[-1] <= 0.3
                valid = valid and bridge.external_mode in ('NAVIGATING', 'DOCKING', 'UNDOCKING', 'CANCELING')
                if a.startup_smoke_steps:valid=False
                phase, requested = ('external', bridge.latest[:-1])
            else:
                phase, requested = ('stationary', (0.0, 0.0)) if a.stationary_only else probe_request(t)
                valid = True
                if t >= a.duration:
                    break
            action = controller.forward(requested, valid, o['angular_velocity'][2], o['body_v'], bridge.external_mode if bridge else None, o['wheel_position'], bridge.parking_permitted() if bridge else False,now=t,bridge=bridge if bridge else local_bridge)
            robot.apply_action(action)
            peer_frame_inputs=[]
            for peer in peers:
                po,pvalid,prequest=peer.observe_inputs()
                peer_action=peer.controller.forward(prequest,pvalid,po['angular_velocity'][2],po['body_v'],peer.bridge.external_mode, po['wheel_position'], peer.bridge.parking_permitted(),now=t,bridge=peer.bridge)
                peer.robot.apply_action(peer_action)
                if not MECANUM:peer.record(t,frame,po,pvalid,prequest)
                else:peer_frame_inputs.append((peer,pvalid,prequest))
            if MECANUM:
                controller.enforce_work_pose(bridge if bridge else local_bridge)
                for peer in peers:peer.controller.enforce_work_pose(peer.bridge)
                keep_running=True
                try:
                    if step_hook and bridge:
                        keep_running=step_hook.step_frame(world,task,controller,bridge,t) is not False
                finally:
                    controller.enforce_work_pose(bridge if bridge else local_bridge)
                    for peer in peers:peer.controller.enforce_work_pose(peer.bridge)
                if not keep_running:break
                world.step(render=False)
                controller.enforce_work_pose(bridge if bridge else local_bridge)
                for peer in peers:peer.controller.enforce_work_pose(peer.bridge)
                if step_hook:step_hook.post_physics(world,task,controller,bridge)
                if sensor_sync_step or frame%PUBLISH_STRIDE==0:
                    if trial_profile.get('lidar',{}).get('render_backend')=='replicator_sync':
                        import omni.replicator.core as rep
                        rep.orchestrator.step(delta_time=0.,pause_timeline=False,wait_for_render=True)
                    else:world.render()
                o=world.get_observations()['fabmover'];t=float(world.current_time)
                for peer,pvalid,prequest in peer_frame_inputs:peer.record(t,frame,task.read_robot(peer.robot,peer.wi),pvalid,prequest)
            if envelope_logger:envelope_logger.update(t,frame)
            command_log.write(json.dumps(dict(t=t,valid=valid,requested=list(requested),shaped=controller.applied_command,mode=bridge.external_mode if bridge else phase,parking=controller.parking.snapshot() if controller.parking else None))+'\n')
            if a.follow_camera and not trial_profile.get('viewport_view') and frame%120==0:
                pos=o['position'];q=o['orientation']
                yaw=math.atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]**2+q[3]**2))
                set_camera_view(eye=pos+np.array([3*math.cos(yaw),-3.,4.]),target=pos+np.array([0.,0.,.6]))
            if frame % trial_profile.get('physics_log_stride',12) == 0:
                pos, q = (o['position'], o['orientation'])
                yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
                row = dict(t=t, phase=phase, requested=list(requested), shaped=controller.applied_command, position=pos.tolist(), orientation=q.tolist(), yaw=yaw, velocity=o['linear_velocity'].tolist(), angular=o['angular_velocity'].tolist(), joint_positions=robot.get_joint_positions().tolist(), joint_velocities=robot.get_joint_velocities().tolist())
                row['applied_velocity_targets'] = robot.get_applied_action().joint_velocities.tolist()
                row['measured_efforts'] = robot.get_measured_joint_efforts().tolist()
                log.write(json.dumps(row) + '\n')
                log.flush()
                if contact_log:
                    headers, contacts = get_physx_simulation_interface().get_contact_report()
                    anchors = []
                    for h in headers:
                        data = contacts[h.contact_data_offset:h.contact_data_offset + h.num_contact_data]
                        contact_log.write(json.dumps(dict(t=t, collider0=str(PhysicsSchemaTools.intToSdfPath(h.collider0)), collider1=str(PhysicsSchemaTools.intToSdfPath(h.collider1)), separation=[float(c.separation) for c in data], materials=[[str(PhysicsSchemaTools.intToSdfPath(c.material0)), str(PhysicsSchemaTools.intToSdfPath(c.material1))] for c in data], friction_impulse=[], impulse=[list(c.impulse) for c in data])) + '\n')
            if bridge and frame % PUBLISH_STRIDE == 0:
                bridge.publish(t, o, controller.applied_command, frame)
                if native_sensors:native_sensors.update(t,robot,names)
            if bridge and bridge.external_mode != captured_mode:
                captured_mode = bridge.external_mode
                if captured_mode in ('DOCKING', 'ARM_HOLD', 'WAIT_DEPARTURE', 'FAULT', 'COMPLETE'):
                    from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file
                    capture_count += 1
                    capture_viewport_to_file(get_active_viewport(), str(a.run_dir / f'phase_{capture_count}_{captured_mode}_{t:.2f}.png'))
            if frame in (240, 1800):
                from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file
                capture_viewport_to_file(get_active_viewport(), str(a.run_dir / f'frame_{frame}.png'))
            frame += 1
            if a.startup_smoke_steps and frame>=a.startup_smoke_steps:
                report=dict(scope='zero-command startup only;no navigation/docking/grasp validation',steps=frame,physics_dt_s=PHYSICS_DT,sim_time_s=t,dof_count=len(names),wheel_indices=task.wi.tolist(),finite_joints=bool(np.all(np.isfinite(robot.get_joint_positions()))),runtime=controller.runtime_adapter.last if MECANUM else None,sensor_setup_created=(a.run_dir/'native_sensor_setup.json').exists())
                (a.run_dir/'mecanum_startup_smoke.json').write_text(json.dumps(report,indent=2));break
            time.sleep(max(0, PHYSICS_DT - (time.monotonic() - tick)))
    except BaseException as error:
        runtime_failed=True
        failures=[]
        for body,control,io in [(robot,controller,bridge if bridge else local_bridge)]+[(p.robot,p.controller,p.bridge) for p in peers]:
            adapter=control.runtime_adapter
            if adapter is not None and world.is_playing() and body.handles_initialized:
                try:body.apply_action(adapter.fault_action(error,io))
                except Exception as stop_error:failures.append(str(stop_error))
        (a.run_dir/'runtime_abort.json').write_text(json.dumps(dict(reason=str(error),scope='abort without runtime retry or fixture release',stop_errors=failures)))
        raise
    finally:
        try:
            if not MECANUM:
                robot.apply_action(controller.forward((0.,0.),valid=False))
                for peer in peers:peer.robot.apply_action(peer.controller.forward([0.,0.],False))
            for stop_frame in range(round(2/PHYSICS_DT) if not runtime_failed and world.is_playing() and (not MECANUM or controller.runtime_adapter is not None) else 0):
                if MECANUM:
                    controller.enforce_work_pose(bridge if bridge else local_bridge)
                    for peer in peers:peer.controller.enforce_work_pose(peer.bridge)
                    now=float(world.current_time)
                    robot.apply_action(controller.forward((0.,0.,0.),valid=False,now=now,bridge=bridge if bridge else local_bridge))
                    for peer in peers:peer.robot.apply_action(peer.controller.forward((0.,0.,0.),valid=False,now=now,bridge=peer.bridge))
                    controller.enforce_work_pose(bridge if bridge else local_bridge)
                    for peer in peers:peer.controller.enforce_work_pose(peer.bridge)
                world.step(render=False)
                if MECANUM:
                    controller.enforce_work_pose(bridge if bridge else local_bridge)
                    for peer in peers:peer.controller.enforce_work_pose(peer.bridge)
                if stop_frame % PUBLISH_STRIDE == 0:
                    world.render()
                if bridge and stop_frame % PUBLISH_STRIDE == 0:
                    o=world.get_observations()['fabmover'];t=float(world.current_time)
                    bridge.publish(t,o,controller.applied_command,frame+stop_frame)
                    if native_sensors:native_sensors.update(t,robot,names)
                    for peer in peers:peer.publish(t,frame+stop_frame)
                if stop_frame % 12 == 0:
                    o = world.get_observations()['fabmover']
                    log.write(json.dumps(dict(t=float(world.current_time), phase='shutdown_zero', position=o['position'].tolist(), velocity=o['linear_velocity'].tolist(), angular=o['angular_velocity'].tolist(), requested=[0.0, 0.0, 0.0] if MECANUM else [0.0, 0.0], shaped=controller.applied_command)) + '\n')
        except BaseException as error:
            for body,control,io in [(robot,controller,bridge if bridge else local_bridge)]+[(p.robot,p.controller,p.bridge) for p in peers]:
                adapter=control.runtime_adapter
                if adapter is not None and world.is_playing() and body.handles_initialized:
                    try:body.apply_action(adapter.fault_action(error,io))
                    except Exception:pass
            (a.run_dir/'shutdown_abort.json').write_text(json.dumps(dict(reason=str(error),scope='abort without runtime retry or fixture release')))
            raise
        finally:
            if envelope_logger:envelope_logger.close()
            fixture_events.close()
            log.close()
            command_log.close()
            if contact_log:
                contact_log.close()
            if native_sensors:native_sensors.close()
            for peer in peers:peer.close()
            if bridge:
                bridge.close()
                rclpy.shutdown()
            world.stop()
            app.close()
if __name__ == '__main__':
    run()
