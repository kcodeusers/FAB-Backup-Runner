"""Per-robot I/O adapter called by the existing Isaac main loop.
No route decisions, transport executor, fleet policy or arm commands live here.
"""
import json,math,time
import numpy as np
from navigation_bridge import AmrBridge
from native_lidar import NativeLidar
from std_msgs.msg import String
import rclpy

class PeerRobotIO:
    def __init__(self,task,spec,stage,asset,out,controller_type,drive_names):
        self.cfg=json.loads((out.parent/'profile/config/smoke.json').read_text());self.robot=task.peer_robots[spec['robot_id']];self.task=task
        self.names=list(self.robot.dof_names);self.wi=np.array([self.names.index(x) for x in drive_names]);self.controller=controller_type(self.wi)
        if self.cfg.get('drive_model')=='mecanum_4wd':self.controller.bind_runtime(self.robot,stage,spec['robot_prim'],self.cfg,task.contacts[spec['robot_id']])
        assert not self.cfg['publish_clock'],'Only the primary Bridge owns /clock'
        self.bridge=AmrBridge(self.cfg,out);self.bridge.external_mode='STARTING'
        self.bridge.node.create_subscription(String,'state',self.state,10)
        self.native=NativeLidar(stage,spec['robot_prim'],self.bridge,asset,out,self.cfg['lidar']) if self.cfg['lidar']['enabled'] else None
        self.stage=stage;self.path=spec['robot_prim'];self.contact=task.contacts.get(spec['robot_id'])
        self.f=(out/'asset_physics.jsonl').open('w');self.c=(out/'commands.jsonl').open('w')
        (out/'metadata.json').write_text(json.dumps(dict(robot_id=spec['robot_id'],robot_prim=spec['robot_prim'],asset=str(asset/'robot.usda'),position_source='simulator_ground_truth',clock_owner='primary AmrBridge only',wheel_indices=self.wi.tolist(),dof_names=self.names,commanded_dofs=drive_names,arm_gripper='authored USD drive targets unchanged',drive_max_force=self.robot._articulation_view._physics_view.get_dof_max_forces()[0][self.wi].tolist()),indent=2))
    def state(self,m):self.bridge.receive_state(m)
    def observe_inputs(self):
        rclpy.spin_once(self.bridge.node,timeout_sec=0.)
        o=self.task.read_robot(self.robot,self.wi)
        valid=not self.bridge.reset_inhibit and not self.bridge.finished and 0<=time.monotonic()-self.bridge.latest[-1]<=.3
        valid=valid and self.bridge.external_mode in ('NAVIGATING','DOCKING','UNDOCKING','CANCELING') and self.cfg.get('test_role')!='stationary'
        requested=self.bridge.latest[:-1]
        return o,valid,requested
    def record(self,t,frame,o,valid,requested):
        self.c.write(json.dumps(dict(t=t,valid=valid,requested=requested,shaped=self.controller.applied_command,mode=self.bridge.external_mode,parking=self.controller.parking.snapshot() if self.controller.parking else None))+'\n')
        if frame%self.cfg.get('physics_log_stride',12)==0:
            q=o['orientation'];yaw=math.atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]**2+q[3]**2))
            self.f.write(json.dumps(dict(t=t,phase='external',position=o['position'].tolist(),orientation=q.tolist(),yaw=yaw,velocity=o['linear_velocity'].tolist(),angular=o['angular_velocity'].tolist(),requested=requested,shaped=self.controller.applied_command,joint_positions=self.robot.get_joint_positions().tolist(),joint_velocities=self.robot.get_joint_velocities().tolist(),applied_velocity_targets=self.robot.get_applied_action().joint_velocities.tolist(),measured_wheel_efforts=self.robot.get_measured_joint_efforts()[self.wi].tolist()))+'\n');self.f.flush()
        stride=max(1,round((1/60)/self.cfg.get('asset_runtime',{}).get('physics_dt_s',1/120)))
        if frame%stride==0:self.publish(t,frame,o)
    def publish(self,t,frame,o=None):
        if o is None:o=self.task.read_robot(self.robot,self.wi)
        self.bridge.publish(t,o,self.controller.applied_command,frame)
        if self.native:self.native.update(t,self.robot,self.names)
    def reset(self,event):
        self.controller.reset();self.bridge.invalidate(event)
        if event=='reset' and self.cfg.get('drive_model')=='mecanum_4wd':self.controller.bind_runtime(self.robot,self.stage,self.path,self.cfg,self.contact)
        if self.native:self.native.reset()
    def close(self):
        if self.native:self.native.close()
        self.f.close();self.c.close();self.bridge.close()
