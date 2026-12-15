"""Regression boundaries: no-sample audits, Action diagnostics, cancel barrier, input validation."""
from concurrent.futures import Future
from collections import deque
from nav_msgs.msg import Odometry
import copy
import asyncio
import importlib.util
import json
from pathlib import Path
import sys
import subprocess
import tempfile
from types import SimpleNamespace as NS
import unittest

NAV = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(NAV/'scripts'), str(NAV/'tests'), str(NAV/'tests/nav_profile')]
from stations import load_profile, describe
from verify_empty_trial import verify
from executor import Executor
from device_job_server import DeviceJobServer
from dock_obstacle_guard import Grid, polygon_hits_box, DockObstacleGuard


def ready(value=None, error=None):
    future=Future()
    if error: future.set_exception(error)
    else: future.set_result(value)
    return future


class ActionBoundaries(unittest.TestCase):
    def node(self):
        class Harness:
            accepted=Executor.accepted
            arrived=Executor.arrived
            feedback=Executor.feedback
            canceled_response=Executor.canceled_response
            goal_generation=2
            state='NAVIGATING'
            goal_handle=None
            nav_pending=True
            nav_terminal=False
            cancel_info={}
            nav_feedback=None
            def fail(self, reason): self.state='FAULT'; self.failure=reason
            def event(self, name): self.events.append(name)
            def now_s(self): return 12.
            def request_nav_cancel(self): self.cancel_requested=True
        node=Harness();node.cancel_info={};node.events=[]
        return node
    def test_odometry_preserves_signed_forward_speed_and_stop_norm(self):
        node=NS(cfg={'robot_id':'amr_01'},odom_buffer=deque(),fail=lambda reason:self.fail(reason))
        msg=Odometry();msg.header.frame_id='amr_01/odom';msg.child_frame_id='amr_01/base_link'
        msg.pose.pose.orientation.w=1.;msg.twist.twist.linear.x=-.2;msg.twist.twist.linear.y=.03
        Executor.odom(node,msg)
        sample=node.odom_buffer[-1]
        self.assertAlmostEqual(sample[2],(.2**2+.03**2)**.5)
        self.assertEqual(sample[4],-.2)

    def test_success_status_with_nav_error_is_failure(self):
        node=self.node()
        node.arrived(ready(NS(status=4,result=NS(error_code=208,error_msg='blocked path'))),2)
        self.assertEqual(node.state,'FAULT');self.assertIn('208',node.failure)
    def test_approach_success_is_not_docking_success(self):
        node=self.node()
        node.arrived(ready(NS(status=4,result=NS(error_code=0,error_msg=''))),2)
        self.assertEqual(node.state,'DOCKING');self.assertNotIn('amr_arrived_docked',node.events)
    def test_old_goal_result_cannot_finish_current_goal(self):
        node=self.node();node.arrived(ready(NS(status=4,result=NS(error_code=0,error_msg=''))),1)
        self.assertEqual(node.state,'NAVIGATING')
    def test_late_goal_acceptance_is_canceled(self):
        node=self.node();node.state='CANCELING'
        handle=NS(accepted=True,get_result_async=lambda:Future())
        node.accepted(ready(handle),2)
        self.assertTrue(node.cancel_requested);self.assertFalse(node.nav_terminal)
    def test_async_exception_uses_existing_fault(self):
        node=self.node();node.arrived(ready(error=RuntimeError('lost result')),2)
        self.assertEqual(node.state,'FAULT');self.assertIn('lost result',node.failure)
    def test_cancel_ack_is_not_physical_stop(self):
        node=self.node();node.state='CANCELING'
        node.canceled_response(ready(NS(goals_canceling=[1])))
        self.assertEqual(node.state,'CANCELING')
        self.assertTrue(node.cancel_info['acknowledged']);self.assertNotIn('measured_stop_sim_s',node.cancel_info)
    def test_feedback_is_actual_remaining_path_field(self):
        node=self.node();node.feedback(NS(feedback=NS(distance_remaining=8.,estimated_time_remaining=NS(sec=3,nanosec=0))),2)
        self.assertEqual(node.nav_feedback['distance_remaining_m'],8.)


class BackendStopBoundary(unittest.TestCase):
    def test_departure_requires_same_dock_job_and_confirmed_arm_pose(self):
        server = DeviceJobServer.__new__(DeviceJobServer)
        server.executor = NS(state="DOCKED")
        server.docked_job_id = "supply:to_stocker"
        server.stowed_job_id = None
        delivery = NS(job_id="supply:to_tool")

        def report(command, posture):
            server.arm_status(NS(data=json.dumps(dict(id=command, done=True, ok=True,
                                                      travel_posture=posture))))

        report("old:loading:stow", True)
        report("supply:loading:stow", False)
        self.assertFalse(server.departure_confirmed(delivery))
        report("supply:loading:stow", True)
        self.assertTrue(server.departure_confirmed(delivery))
        self.assertFalse(server.departure_confirmed(NS(job_id="different:to_tool")))
        server.docked_job_id = "supply:to_tool"
        pickup = NS(job_id="recovery:to_stocker")
        self.assertFalse(server.departure_confirmed(pickup))
        report("supply:unloading:stow", True)
        self.assertTrue(server.departure_confirmed(pickup))

    def test_same_station_uses_fresh_work_permit_shared_stop_and_preserves_evidence_on_failure(self):
        station = dict(station_id="dock", dock=[0., 0., 0.])
        for label in ("expired_pose", "invalid_shared_stop", "no_work_permit", "cancel", "success"):
            with self.subTest(label=label):
                node = NS(state="DOCKED", cfg=dict(stations=[station], max_pose_age_s=.2,
                    reservation=dict(valid_until_sim_s=20., center_bounds_m=[-1., 1., -1., 1.]),
                    dock=dict(position_m=.02, yaw_rad=.02, linear_mps=.01, angular_rps=.01)),
                    leg=0, now_s=lambda:10., pose=[0.,0.,0.], pose_stamp=1. if label=="expired_pose" else 10.,
                    dock_motion=lambda now:(float("inf"), float("inf")) if label=="invalid_shared_stop" else (0.,0.),
                    runtime_permit=lambda key,now:label!="no_work_permit")
                server=DeviceJobServer.__new__(DeviceJobServer)
                server.executor=node;server.completed=set();server.arm_subscription=object()
                server.bindings={"tool":"dock"};server.stations={"dock":station}
                server.docked_job_id=server.stowed_job_id="old:to_tool";server.busy=True
                handle=NS(request=NS(job_id="new:to_stocker", destination="tool"),is_cancel_requested=label=="cancel",
                          succeed=lambda:None,abort=lambda:None,canceled=lambda:None)
                result=asyncio.run(server.execute(handle))
                self.assertEqual(result.completed,label=="success")
                if label=="success":
                    self.assertEqual(server.docked_job_id,"new:to_stocker");self.assertIsNone(server.stowed_job_id)
                else:
                    self.assertEqual(server.docked_job_id,"old:to_tool");self.assertEqual(server.stowed_job_id,"old:to_tool")

    def test_fault_does_not_claim_stop_from_stale_zero_odometry(self):
        class Handle:
            def publish_feedback(self, message): pass
            def abort(self): self.aborted=True
        node=NS(state='FAULT',pose=[0.,0.,0.],pose_stamp=1.,now_s=lambda:10.,v=0.,w=0.,
            cfg={'max_pose_age_s':.3,'dock':{'linear_mps':.015,'angular_rps':.025}})
        adapter=object.__new__(DeviceJobServer)
        adapter.executor=node;adapter.handle=Handle();adapter.waiter=Future();adapter.busy=True
        handle=adapter.handle
        adapter.tick()
        self.assertFalse(adapter.waiter.done())
        self.assertFalse(hasattr(handle,'aborted'))
        node.pose_stamp=10.
        adapter.tick()
        self.assertTrue(handle.aborted)
        self.assertFalse(adapter.waiter.result().completed)
    def test_pending_cancel_is_applied_before_control_tick(self):
        node=NS(state='DOCKING')
        def cancel(reason): node.state='CANCELING'
        node.cancel_move=cancel
        adapter=object.__new__(DeviceJobServer)
        adapter.executor=node;adapter.handle=NS(is_cancel_requested=True)
        adapter.check_cancel()
        self.assertEqual(node.state,'CANCELING')


class FailureAudit(unittest.TestCase):
    def trial(self, mode):
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp);(root/'run').mkdir();(root/'profile/config').mkdir(parents=True)
            cfg=load_profile(NAV/'tests/config/empty_robot_ports.json')
            cfg.pop('station_definitions')
            (root/'profile/config/smoke.json').write_text(json.dumps(cfg))
            (root/'run/result.json').write_text(json.dumps(dict(status='FAULT',failure='original_failure',events=[])))
            if mode=='one_command':
                (root/'run/commands.jsonl').write_text(json.dumps(dict(t=0,valid=False,shaped=[0,0]))+'\n')
            if mode=='valid_single':
                (root/'run/commands.jsonl').write_text(json.dumps(dict(t=0,valid=True,shaped=[0,0]))+'\n')
            if mode=='truncated_log': (root/'run/state.jsonl').write_text('{\"state\":')
            result=verify(root)
            self.assertFalse(result['passed']);self.assertEqual(result['failure'],'original_failure')
            self.assertIsNone(result['max_sample_displacement_m'])
            if mode in ('one_command','valid_single'): self.assertEqual(result['max_normal_command_acceleration'],[None,None])
            self.assertTrue((root/'verification.json').is_file())
    def test_no_samples(self): self.trial('empty')
    def test_one_invalid_command(self): self.trial('one_command')
    def test_single_valid_command(self): self.trial('valid_single')
    def test_truncated_log_keeps_original_failure(self): self.trial('truncated_log')


class InputsAndGeometry(unittest.TestCase):
    def test_unconfirmed_backend_ports_are_explicit(self):
        cfg=load_profile(NAV/'tests/config/empty_robot_ports.json',NAV/'tests/config/backend_station_bindings.json')
        self.assertEqual(describe(cfg)['unconfirmed_backend_ports'],['s3','tool1'])
    def test_unconfirmed_ports_stop_before_isaac_or_output_creation(self):
        with tempfile.TemporaryDirectory() as temp:
            output=Path(temp)/'must_not_start'
            run=subprocess.run([sys.executable,'-B',str(NAV/'tests/run_navigation_trial.py'),
                '--output',str(output),'--backend-bindings',str(NAV/'tests/config/backend_station_bindings.json')],capture_output=True,text=True)
            self.assertEqual(run.returncode,2)
            self.assertIn('Unconfirmed backend ports',run.stderr)
            self.assertFalse(output.exists())

    def test_nonfinite_pose_and_conflicting_duplicate_rejected(self):
        cfg=json.loads((NAV/'tests/config/empty_robot_ports.json').read_text())
        with tempfile.TemporaryDirectory() as temp:
            path=Path(temp)/'profile.json'
            bad=copy.deepcopy(cfg);bad['stations'][0]['dock'][0]=float('nan');path.write_text(json.dumps(bad))
            with self.assertRaises(ValueError): load_profile(path)
            bad=copy.deepcopy(cfg);bad['stations'][-1]['dock'][0]+=.1;path.write_text(json.dumps(bad))
            with self.assertRaises(ValueError): load_profile(path)
    def test_whole_polygon_cell_edges_and_touches(self):
        polygon=[[-1,-.3],[.6,-.3],[.6,.3],[-1,.3]]
        self.assertTrue(polygon_hits_box(polygon,[-.1,.3],[.1,.4]))
        self.assertFalse(polygon_hits_box(polygon,[-.1,.31],[.1,.4]))
    def test_braking_sweep_uses_limiter_and_detects_obstacle(self):
        cfg=load_profile(NAV/'tests/config/empty_robot_ports.json')
        cfg['dock_obstacle_guard']=dict(additional_latency_s=0.,latency_basis='synthetic contract test only',limiter_period_s=1/120)
        node=NS(cfg=cfg,pose=[0.,0.,0.],v=.04,forward_v=.04,w=0.,create_subscription=lambda *args: None)
        guard=DockObstacleGuard(node)
        msg=NS(header=NS(frame_id='amr_01/odom',stamp=NS(sec=1,nanosec=0)),
            metadata=NS(resolution=.05,size_x=200,size_y=200,origin=NS(position=NS(x=-5.,y=-5.),orientation=NS(x=0.,y=0.,z=0.,w=1.))),data=[0]*40000)
        guard.grid=Grid(msg)
        self.assertFalse(guard.check((.04,0.),1.)['blocked'])
        msg.data[100*200+112]=254
        guard.grid=Grid(msg)
        self.assertTrue(guard.check((.04,0.),1.)['blocked'])

    def test_reverse_coasting_uses_signed_measured_velocity(self):
        cfg=load_profile(NAV/'tests/config/empty_robot_ports.json')
        cfg['dock_obstacle_guard']=dict(additional_latency_s=0.,latency_basis='synthetic reverse coasting test',limiter_period_s=1/120)
        node=NS(cfg=cfg,pose=[0.,0.,0.],v=.2,forward_v=-.2,w=0.,create_subscription=lambda *args: None)
        guard=DockObstacleGuard(node)
        msg=NS(header=NS(frame_id='amr_01/odom',stamp=NS(sec=1,nanosec=0)),
            metadata=NS(resolution=.05,size_x=200,size_y=200,origin=NS(position=NS(x=-5.,y=-5.),orientation=NS(x=0.,y=0.,z=0.,w=1.))),data=[0]*40000)
        msg.data[100*200+73]=254
        guard.grid=Grid(msg)
        self.assertTrue(guard.check((0.,0.),1.)['blocked'])

    def test_spatial_cell_selection_matches_dense_rectangle_intersections(self):
        import random,math
        rng=random.Random(12614);width,height=20,16;res=.1
        costs=[rng.choice([0]*97+[253,254,255])for _ in range(width*height)]
        msg=NS(header=NS(frame_id='amr_01/odom',stamp=NS(sec=1,nanosec=0)),metadata=NS(resolution=res,size_x=width,size_y=height,origin=NS(position=NS(x=0.,y=0.),orientation=NS(x=0.,y=0.,z=0.,w=1.))),data=costs)
        grid=Grid(msg)
        for _ in range(300):
            x,y=rng.uniform(-.1,1.9),rng.uniform(-.1,1.5);w,h=rng.uniform(.02,.3),rng.uniform(.02,.3);margin=rng.choice([0.,.02,.04])
            expected=(x-margin<0 or y-margin<0 or x+w+margin>=width*res or y+h+margin>=height*res)
            if not expected:
                expected=any(costs[j*width+i]in(254,255) and x+w>=i*res-margin and x<=(i+1)*res+margin and y+h>=j*res-margin and y<=(j+1)*res+margin for j in range(height)for i in range(width))
            self.assertEqual(grid.collides([[x,y],[x+w,y],[x+w,y+h],[x,y+h]],margin),expected)
    def test_grid_uses_actual_lethal_unknown_not_inflation(self):
        msg=NS(header=NS(frame_id='amr_01/odom',stamp=NS(sec=1,nanosec=0)),
            metadata=NS(resolution=1.,size_x=4,size_y=4,origin=NS(position=NS(x=0.,y=0.),orientation=NS(x=0.,y=0.,z=0.,w=1.))),data=[0]*16)
        msg.data[5]=253
        grid=Grid(msg);poly=[[1.1,1.1],[1.9,1.1],[1.9,1.9],[1.1,1.9]]
        self.assertFalse(grid.collides(poly))
        for cost in (254,255):
            msg.data[5]=cost;self.assertTrue(Grid(msg).collides(poly))


if __name__=='__main__': unittest.main(verbosity=2)
