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
ASSET = TEAM / 'amr_arm'
cfg = json.loads((ASSET / 'config/robot.json').read_text())
control_profile=json.loads(a.control_profile.read_text()) if a.control_profile else {}
cfg['base']['command_smoothing'].update(control_profile.get('command_smoothing',{}))
cfg['base']['cmd_vel_limits_proposal'].update(control_profile.get('cmd_vel_limits',{}))
pass
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from motion_limiter import MotionLimiter
from isaacsim import SimulationApp
app = SimulationApp({'headless': not a.gui, 'width': 1280, 'height': 900})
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
        stage.GetRootLayer().subLayerPaths = [str(TEAM / 'fab_scene/fab_practice_fabmover.usda')]
        stage.SetEditTarget(stage.GetRootLayer())
        if a.physics_candidate:
            from cylinder_contact_candidate import apply
            apply(stage)
        if a.contacts:
            for prim in stage.Traverse():
                if str(prim.GetPath()).startswith('/World/FABMOVER_01/') and prim.HasAPI(UsdPhysics.RigidBodyAPI):
                    PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.0)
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
        self.robot = scene.add(SingleArticulation('/World/FABMOVER_01', name='fabmover'))
        self._task_objects[self.robot.name] = self.robot

    def post_reset(self):
        pass

    def get_observations(self):
        pos, q = self.robot.get_world_pose()
        vel = self.robot.get_linear_velocity()
        yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
        return {'fabmover': dict(position=pos, orientation=q, linear_velocity=vel, body_v=float(math.cos(yaw) * vel[0] + math.sin(yaw) * vel[1]), angular_velocity=self.robot.get_angular_velocity(), wheel_velocity=self.robot.get_joint_velocities()[self.wi], source_world_position=pos)}

class PracticeController(BaseController):

    def __init__(self, indices):
        super().__init__('asset_wheel_controller')
        self.indices = indices
        self.reset()

    def reset(self):
        self.limiter = MotionLimiter(cfg['base'])
        self.applied_command = [0.0, 0.0]
        limits = cfg['base']['cmd_vel_limits_proposal']

    def forward(self, request, valid=True, measured_w=0.0, measured_v=0.0, mode=None):
        request = list(request)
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
    stage = PracticeTask.prepare_stage()
    world = World(stage_units_in_meters=1.0, physics_dt=1 / 120 / 1, rendering_dt=1 / 60, physics_prim_path='/World/PhysicsScene')
    task = PracticeTask()
    world.add_task(task)
    world.reset()
    robot = task.robot
    names = list(robot.dof_names)
    task.wi = np.array([names.index(n) for n in cfg['base']['drive_joint_names']])
    controller = PracticeController(task.wi)
    set_camera_view(eye=[4.0, 5.0, 5.0], target=[0.0, 0.0, 0.6])
    metadata = dict(asset=str(ASSET / 'robot.usda'), scene=str(TEAM / 'fab_scene/fab_practice_sector.usd'), wrapper=str(TEAM / 'fab_scene/fab_practice_fabmover.usda'), dof_names=names, wheel_indices=task.wi.tolist(), position_source='simulator_ground_truth', commanded_dofs=cfg['base']['drive_joint_names'], arm_gripper='authored USD drive targets unchanged', wheel_damping_sim_profile=500 if a.physics_candidate else None, runtime_wheel_damping=robot._articulation_view._physics_view.get_dof_dampings()[0][task.wi].tolist(), actual_asset_trial=True, sensors_localization_validated=False)
    metadata['body_velocity_feedback'] = False
    metadata['control_profile']=control_profile
    metadata['physics_candidate'] = a.physics_candidate
    metadata['test_overrides'] = {k: v for k, v in vars(a).items() if k.startswith('diagnostic_')}
    metadata['tires'] = {}
    for side in ['left', 'right']:
        prim = stage.GetPrimAtPath(f"/World/FABMOVER_01/links/{side}_wheel/collision/{'diagnostic_tire' if a.physics_candidate else 'tire'}")
        api = PhysxSchema.PhysxCollisionAPI(prim)
        metadata['tires'][side] = dict(path=str(prim.GetPath()), active=prim.IsActive(), shape=prim.GetTypeName(), contact_offset=api.GetContactOffsetAttr().Get(), rest_offset=api.GetRestOffsetAttr().Get())
    pc = world.get_physics_context()
    metadata['physics'] = dict(solver=str(pc.get_solver_type()), gpu_dynamics=bool(pc.is_gpu_dynamics_enabled()), position_iterations=int(robot.get_solver_position_iteration_count()), velocity_iterations=int(robot.get_solver_velocity_iteration_count()), runtime_max_force=robot._articulation_view._physics_view.get_dof_max_forces()[0][task.wi].tolist())
    (a.run_dir / 'metadata.json').write_text(json.dumps(metadata, indent=2))
    bridge = None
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
        wall_budget=profile.get('wall_watchdog_s',260)+20
        from std_msgs.msg import String
        bridge.external_mode = 'STARTING'

        def state_received(message):
            bridge.external_mode = json.loads(message.data)['state']
        bridge.node.create_subscription(String, 'state', state_received, 10)
    log = (a.run_dir / 'asset_physics.jsonl').open('w')
    command_log=(a.run_dir/'commands.jsonl').open('w')
    contact_log = (a.run_dir / 'contacts.jsonl').open('w') if a.contacts else None
    if a.contacts:
        from omni.physx import get_physx_simulation_interface
    reset_needed = False
    captured_mode = None
    capture_count = 0
    frame = 0
    start = time.monotonic()
    try:
        while app.is_running() and time.monotonic() - start < wall_budget:
            if step_hook and step_hook(world, task, controller, bridge) is False:
                break
            tick = time.monotonic()
            for _ in range(1):
                world.step(render=False)
            if frame % 2 == 0:
                world.render()
            if bridge:
                rclpy.spin_once(bridge.node, timeout_sec=0.0)
                if bridge.finished:
                    break
            if world.is_stopped() and (not reset_needed):
                reset_needed = True
                controller.reset()
                if bridge:
                    bridge.invalidate('stop')
            if not world.is_playing():
                time.sleep(0.005)
                continue
            if reset_needed:
                world.reset()
                controller.reset()
                if bridge:
                    bridge.invalidate('reset')
                frame = 0
                reset_needed = False
                continue
            o = world.get_observations()['fabmover']
            t = float(world.current_time)
            if bridge:
                valid = not bridge.reset_inhibit and 0 <= time.monotonic() - bridge.latest[2] <= 0.3
                valid = valid and bridge.external_mode in ('NAVIGATING', 'DOCKING', 'UNDOCKING', 'CANCELING')
                phase, requested = ('external', bridge.latest[:2])
            else:
                phase, requested = ('stationary', (0.0, 0.0)) if a.stationary_only else probe_request(t)
                valid = True
                if t >= a.duration:
                    break
            action = controller.forward(requested, valid, o['angular_velocity'][2], o['body_v'], bridge.external_mode if bridge else None)
            robot.apply_action(action)
            command_log.write(json.dumps(dict(t=t,valid=valid,requested=list(requested),shaped=controller.applied_command,mode=bridge.external_mode if bridge else phase))+'\n')
            if a.follow_camera and frame%120==0:
                pos=o['position'];q=o['orientation']
                yaw=math.atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]**2+q[3]**2))
                set_camera_view(eye=pos+np.array([3*math.cos(yaw),-3.,4.]),target=pos+np.array([0.,0.,.6]))
            if frame % 12 == 0:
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
            if bridge and frame % 2 == 0:
                bridge.publish(t, o, controller.applied_command, frame)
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
            time.sleep(max(0, 1 / 120 - (time.monotonic() - tick)))
    finally:
        robot.apply_action(controller.forward((0.0, 0.0), valid=False))
        for stop_frame in range(240):
            world.step(render=False)
            if stop_frame % 2 == 0:
                world.render()
            if stop_frame % 12 == 0:
                o = world.get_observations()['fabmover']
                log.write(json.dumps(dict(t=float(world.current_time), phase='shutdown_zero', position=o['position'].tolist(), velocity=o['linear_velocity'].tolist(), angular=o['angular_velocity'].tolist(), requested=[0.0, 0.0], shaped=[0.0, 0.0])) + '\n')
        log.close()
        command_log.close()
        if contact_log:
            contact_log.close()
        if bridge:
            bridge.close()
            rclpy.shutdown()
        world.stop()
        app.close()
if __name__ == '__main__':
    run()
