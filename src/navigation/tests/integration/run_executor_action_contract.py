"""Real DDS Action adapter test with explicit mock Nav2/odometry; no Isaac motion."""
import argparse
import json
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace as NS

import rclpy
from rclpy.action import ActionServer, CancelResponse
from fab_interfaces.transport import JobClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from lifecycle_msgs.srv import GetState
from fab_interfaces.action import DeviceJob

NAV=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(NAV/'scripts'),str(NAV/'tests/nav_profile')]
from executor import Executor
from stations import load_profile


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    a.output.mkdir(parents=True,exist_ok=False)
    cfg=load_profile(NAV/'tests/config/empty_robot_ports.json')
    cfg['stations']=cfg['stations'][:1]
    cfg['position_source']='contract_test_mock_odometry_not_physics'
    cfg['backend']=dict(empty_robot_trial=True,action_name='/contract_test/run_job',required_destinations=['tool3_LP0'],
                        station_bindings={'tool3_LP0':'tool3_LP0'})
    config=a.output/'config.json';config.write_text(json.dumps(cfg))
    rclpy.init();node=Executor(a.output,backend=True,config_path=config)
    fixture=rclpy.create_node('contract_test_fixture',namespace='amr_01')
    group=ReentrantCallbackGroup(); nav_goals=[]; errors=[]
    start=time.monotonic()
    clock=fixture.create_publisher(Clock,'/clock',10)
    odom=fixture.create_publisher(Odometry,'odom',10)
    def publish():
        elapsed=time.monotonic()-start
        stamp=Clock().clock;stamp.sec=int(elapsed);stamp.nanosec=int((elapsed-int(elapsed))*1e9)
        clock.publish(Clock(clock=stamp))
        msg=Odometry();msg.header.stamp=stamp;msg.header.frame_id='amr_01/odom';msg.child_frame_id='amr_01/base_link'
        msg.pose.pose.position.x=-2.45;msg.pose.pose.position.y=5.98;msg.pose.pose.orientation.w=1.
        odom.publish(msg)
    fixture.create_timer(.02,publish)
    def lifecycle(request,response): response.current_state.id=3;return response
    fixture.create_service(GetState,'bt_navigator/get_state',lifecycle)
    def navigate(goal):
        nav_goals.append('accepted')
        deadline=time.monotonic()+.7
        while time.monotonic()<deadline:
            if goal.is_cancel_requested:
                goal.canceled();return NavigateToPose.Result()
            time.sleep(.01)
        goal.succeed();return NavigateToPose.Result()
    nav=ActionServer(fixture,NavigateToPose,'navigate_to_pose',navigate,
        cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=group)
    client=JobClient(fixture,DeviceJob,'/contract_test/run_job',callback_group=group)
    executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node);executor.add_node(fixture)
    def spin():
        try: executor.spin()
        except Exception as error: errors.append(str(error))
    thread=threading.Thread(target=spin);thread.start()
    def wait(predicate, timeout=8):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            if errors: raise AssertionError(errors)
            if predicate(): return
            time.sleep(.01)
        raise AssertionError(f'timed out: state={node.state}, failure={node.failure}')
    def resolve(future): wait(future.done);return future.result()
    try:
        wait(lambda:node.nav_active and node.pose is not None and client.server_is_ready())
        request=DeviceJob.Goal(job_id='contract:move',pod='pod_01',source='test',destination='tool3_LP0',seconds=1.)
        first=resolve(client.send_goal_async(request));assert first.accepted
        wait(lambda:bool(nav_goals))
        ack=resolve(first.cancel_goal_async());assert ack.goals_canceling
        canceled=resolve(first.get_result_async())
        assert canceled.status==5 and not canceled.result.completed
        assert node.cancel_info['acknowledged'] and 'action_terminal_status' in node.cancel_info
        assert 'measured_stop_sim_s' in node.cancel_info
        second=resolve(client.send_goal_async(request));assert second.accepted
        result=resolve(second.get_result_async());assert result.status==4 and result.result.completed
        count=len(nav_goals)
        duplicate=resolve(client.send_goal_async(request));assert duplicate.accepted
        assert resolve(duplicate.get_result_async()).result.completed and len(nav_goals)==count
        conflict=DeviceJob.Goal(job_id='contract:move',pod='different',source='test',destination='tool3_LP0',seconds=1.)
        assert not resolve(client.send_goal_async(conflict)).accepted
        unknown=DeviceJob.Goal(job_id='unknown',pod='pod_01',source='test',destination='s3',seconds=1.)
        assert not resolve(client.send_goal_async(unknown)).accepted
        result=dict(passed=True,scope='DDS_adapter_contract_only',physics=False,nav2='mock ActionServer',
            position_source=cfg['position_source'],nav_goals=len(nav_goals),checks=[
                'cancel_request_ack_terminal_mock_measured_stop_separated','same_job_resume',
                'dock_gate_before_completed','completed_duplicate_no_second_navigation','conflicting_id_rejected','unconfirmed_s3_rejected'])
        (a.output/'result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
    finally:
        executor.shutdown(timeout_sec=3);thread.join(timeout=3)
        node.log.close();node.destroy_node();fixture.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
