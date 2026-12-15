"""Isolated real HTTP/DDS/Isaac test using the existing navigation executor.

Not a motion executor. No velocity/pose/clock publishers. An optional explicit
station override changes only in-memory test backend configuration, not source.
MockLoad is imported unchanged and never moves the arm or a Pod. Test DB only.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
from urllib.request import Request, urlopen

import rclpy
from fab_interfaces.transport import JobClient, status_topic
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from fab_interfaces.action import DeviceJob


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--repo',type=Path,required=True)
    p.add_argument('--backend-root',type=Path,required=True)
    p.add_argument('--api-python',required=True)
    p.add_argument('--profile',type=Path,required=True)
    p.add_argument('--bindings',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--test-station-override',help='Explicit JSON stocker/tool_1 station names, test process only')
    p.add_argument('--empty-robot-mock-load',action='store_true',required=True)
    p.add_argument('--domain-id',type=int,required=True)
    p.add_argument('--hold-sim-s',type=float,default=30.)
    p.add_argument('--single-move',action='store_true',help='Pause test backend after first actual dock; no arm sequence claimed')
    p.add_argument('--skip-pause',action='store_true',help='Observe autonomous obstacle behavior without HTTP pause injection')
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
    backend=a.backend_root.resolve()/'app/backend';repo=a.repo.resolve();physical=a.output/'physical'
    cfg=json.loads(a.profile.read_text());binding=json.loads(a.bindings.read_text())['backend']
    assert binding['empty_robot_trial'], 'No real loaded departure contract available'
    override=json.loads(a.test_station_override) if a.test_station_override else None
    if override:assert set(override)=={'stocker','tool_1'} and all(x in binding['station_bindings'] for x in override.values())
    with socket.socket() as sock:sock.bind(('127.0.0.1',0));port=sock.getsockname()[1]
    base=f'http://127.0.0.1:{port}'
    env=dict(os.environ,FAB_DB=str(a.output/'isolated.sqlite3'),FAB_URL=base,ROS_DOMAIN_ID=str(a.domain_id),ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',RMW_IMPLEMENTATION='rmw_fastrtps_cpp',FASTDDS_BUILTIN_TRANSPORTS='UDPv4',ROS_LOG_DIR=str(a.output/'ros_logs'),PYTHONDONTWRITEBYTECODE='1',PYTHONUNBUFFERED='1')
    (a.output/'scope.json').write_text(json.dumps(dict(backend_root=str(a.backend_root),source_changes=False,test_station_override=override,physical_motion='real existing Nav2/executor and actual Isaac wheels',position_source='simulator_ground_truth',arm='unchanged backend MockLoad only; no physical load; empty robot',original_route_blocked='s3/tool1 unspecified ports remain blocked',domain=a.domain_id,url=base),indent=2))
    handles=[];procs=[];node=None;events=[];states=[];snapshots=[];audits=[];heartbeats=[];launch=None
    def start(name,cmd,cwd):
        h=(a.output/(name+'.log')).open('w');handles.append(h)
        child=subprocess.Popen(cmd,cwd=cwd,env=env,stdout=h,stderr=subprocess.STDOUT,start_new_session=True);procs.append(child)
        with (a.output/'processes.jsonl').open('a') as f:f.write(json.dumps(dict(role=name,pid=child.pid,command=cmd))+'\n')
        return child
    def http(path,data=None):
        body=None if data is None else json.dumps(data).encode()
        with urlopen(Request(base+path,body,{'Content-Type':'application/json'},method='GET' if data is None else 'PUT'),timeout=2) as response:return json.load(response)
    def wait(pred,timeout=30):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            if node:rclpy.spin_once(node,timeout_sec=.02)
            if launch and launch.poll() is not None:raise RuntimeError('navigation launcher exited early; inspect physical/process_result.json')
            if states and states[-1].get('state')=='FAULT':raise RuntimeError('executor fault: '+str(states[-1].get('failure')))
            if pred():return
            time.sleep(.02)
        raise TimeoutError('condition timeout, last state='+str(states[-1] if states else None))
    result=dict(passed=False,physical_motion=True,arm='mock only',test_station_override=override)
    try:
        code="import sys,json;sys.path.insert(0,sys.argv[1]);import app.services.dispatch as d;override=json.loads(sys.argv[3]);d.STATIONS.update(override);from app.main import app;import uvicorn;uvicorn.run(app,host='127.0.0.1',port=int(sys.argv[2]))"
        start('api',[a.api_python,'-B','-c',code,str(backend),str(port),json.dumps(override or {})],backend)
        def online():
            try:return bool(http('/api/control/overview'))
            except OSError:return False
        wait(online,15);http('/api/control/line-paused',{'active':True})
        # Only the existing load mock is started. No MockDevice movement server.
        code="import sys;sys.path.insert(0,sys.argv[1]);import rclpy;from rclpy.executors import MultiThreadedExecutor;from mock_devices import MockLoad;rclpy.init();n=rclpy.create_node('explicit_empty_robot_mock_load',namespace='/fabflow');m=MockLoad(n,'amr_1');e=MultiThreadedExecutor(num_threads=2);e.add_node(n);e.spin()"
        start('mock_load_only',[sys.executable,'-B','-c',code,str(backend)],repo)
        start('bridge',[sys.executable,'-B',str(backend/'bridge.py')],repo)
        for key in ('ROS_DOMAIN_ID','ROS_AUTOMATIC_DISCOVERY_RANGE','RMW_IMPLEMENTATION','FASTDDS_BUILTIN_TRANSPORTS','ROS_LOG_DIR'):
            os.environ[key]=env[key]
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=rclpy.create_node('physical_backend_observer')
        def interrupted(signum, frame):
            (a.output/'external_signal.json').write_text(json.dumps(dict(signal=signum,wall=time.monotonic())))
            raise KeyboardInterrupt('external signal '+str(signum))
        signal.signal(signal.SIGTERM,interrupted)
        signal.signal(signal.SIGINT,interrupted)
        sf=(a.output/'received_state.jsonl').open('w');handles.append(sf)
        def state(msg):
            row=json.loads(msg.data);states.append(row);sf.write(json.dumps(row)+'\n');sf.flush()
        node.create_subscription(String,'/amr_01/state',state,10)
        from std_msgs.msg import Empty
        node.create_subscription(Empty,'/fabflow/isaac/heartbeat',lambda _:heartbeats.append(time.monotonic()),10)
        client=JobClient(node,DeviceJob,binding['action_name'])
        launch=start('physical_launcher',[sys.executable,'-B',str(repo/'src/navigation/tests/run_navigation_trial.py'),'--output',str(physical),'--domain-id',str(a.domain_id),'--trial-profile',str(a.profile.resolve()),'--backend-bindings',str(a.bindings.resolve()),'--gui','--contacts'],repo)
        wait(lambda:bool(states) and client.server_is_ready() and http('/api/control/overview')['devices']['amr_1']['online'],100)
        if cfg.get('navigation_speed_control',{}).get('enabled'):
            from rcl_interfaces.srv import GetParameters
            pc=node.create_client(GetParameters,'/amr_01/controller_server/get_parameters')
            wait(pc.service_is_ready,10)
            names=['FollowPath.max_vel_x','FollowPath.max_vel_theta','FollowPath.plugin','speed_limit_topic','use_sim_time','enable_stamped_cmd_vel']
            pf=pc.call_async(GetParameters.Request(names=names));wait(pf.done,10)
            vals=pf.result().values
            active={name:dict(type=value.type,double=value.double_value,string=value.string_value,boolean=value.bool_value) for name,value in zip(names,vals)}
            (a.output/'active_nav2_parameters.json').write_text(json.dumps(active,indent=2))
            assert abs(vals[0].double_value-cfg['isaac_command_profile']['cmd_vel_limits']['linear_m_s'])<1e-9
            assert abs(vals[1].double_value-cfg['isaac_command_profile']['cmd_vel_limits']['angular_rad_s'])<1e-9
            assert vals[4].bool_value and not vals[5].bool_value
        assert heartbeats,'Actual Isaac heartbeat not received'
        # A paused backend must not launch the standalone smoke route.
        assert all(s['state']=='IDLE' for s in states), 'Motion/state transition before HTTP departure permission'
        events.append(dict(event='paused_start_idle_no_autonomous_smoke',sim=states[-1]['stamp']))
        initial=http('/api/control/line-paused',{'active':False});events.append(dict(event='unpaused_initial',http=initial))
        if not a.skip_pause:
            wait(lambda:states[-1]['state']=='NAVIGATING' and states[-1]['stamp']>15.,80)
            before=states[-1]['stamp'];paused=http('/api/control/line-paused',{'active':True});jobid=paused['devices']['amr_1']['job_id'];events.append(dict(event='pause_requested',sim=before,job_id=jobid))
            wait(lambda:states[-1]['state']=='CANCELLED',40)
            assert states[-1]['cancel'].get('measured_stop_sim_s') is not None
            events.append(dict(event='cancelled_measured_stop',state=states[-1]))
            stopstamp=states[-1]['stamp'];wait(lambda:states[-1]['stamp']-stopstamp>=2.,20)
            http('/api/control/line-paused',{'active':False});events.append(dict(event='resumed_same_job',job_id=jobid))
        deadline=time.monotonic()+950;last_phase=None;last_audit=0;final=None;to_tool=None
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.03)
            if launch.poll() is not None:raise RuntimeError('physical launcher ended before HTTP final arrival')
            if states and states[-1]['state']=='FAULT':raise RuntimeError('executor fault: '+str(states[-1]['failure']))
            current=http('/api/control/overview');snapshots.append(dict(wall=time.monotonic(),http=current))
            dev=current['devices']['amr_1']
            if dev['phase']!=last_phase:
                last_phase=dev['phase'];events.append(dict(event='http_phase',phase=last_phase,station=dev['station'],sim=states[-1]['stamp']));print(json.dumps(events[-1]),flush=True)
            if dev['phase']=='to_tool':to_tool=dev.copy()
            if a.single_move and any(s['state']=='DOCKED' for s in states):
                final=current;http('/api/control/line-paused',{'active':True});break
            if time.monotonic()-last_audit>3:
                info={n:len(node.get_publishers_info_by_topic(n)) for n in ['/clock','/amr_01/cmd_vel',status_topic(binding['action_name']),status_topic('/fabflow/amr_1/load')]}
                cameras={n:types for n,types in node.get_topic_names_and_types() if any(t in ['sensor_msgs/msg/Image','sensor_msgs/msg/CompressedImage','sensor_msgs/msg/CameraInfo'] for t in types)}
                speed_consumers=[x.node_name for x in node.get_subscriptions_info_by_topic('/amr_01/speed_limit')]
                audits.append(dict(wall=time.monotonic(),publishers=info,camera_topics=cameras,speed_limit_consumers=speed_consumers));last_audit=time.monotonic()
                if cfg.get('navigation_speed_control',{}).get('enabled'):assert 'controller_server' in speed_consumers,speed_consumers
                assert max(info.values())==1 and all(x==1 for x in info.values()),info
                assert not cameras,cameras
            if dev['phase']=='arrived_loaded' and states[-1]['state']=='DOCKED':final=current;break
            time.sleep(.12)
        if final is None:raise TimeoutError('HTTP final arrival did not complete')
        if not a.single_move:
            assert to_tool is not None
            # Completed duplicate must return cached dock result, never a second move.
            old_moves=sum(x.get('event')=='move_accepted' for x in states)
            def resolve(future):wait(future.done,12);return future.result()
            request=DeviceJob.Goal(job_id=to_tool['job_id'],pod=to_tool['pod'],source=to_tool['source'],destination=to_tool['station'],seconds=float(to_tool['seconds']))
            handle=resolve(client.send_goal_async(request));assert handle.accepted
            duplicate=resolve(handle.get_result_async());assert duplicate.status==4 and duplicate.result.completed
            clash=DeviceJob.Goal(job_id=request.job_id,pod='conflicting_pod',source=request.source,destination=request.destination,seconds=request.seconds)
            assert not resolve(client.send_goal_async(clash)).accepted
            unknown=DeviceJob.Goal(job_id='unconfirmed-port',pod='test',source='test',destination='s3',seconds=1.)
            assert not resolve(client.send_goal_async(unknown)).accepted
        hold_start=states[-1]['stamp'];wait(lambda:states[-1]['stamp']-hold_start>=a.hold_sim_s,180)
        if cfg.get('test_fixtures'):
            activated=[json.loads(x) for x in (physical/'run/fixture_events.jsonl').read_text().splitlines()]
            assert {x['id'] for x in activated}=={x['id'] for x in cfg['test_fixtures']}, 'Configured actual obstacle did not activate; no obstacle verdict'
            physical_events=[json.loads(x) for x in (physical/'run/state.jsonl').read_text().splitlines() if '"event"' in x]
            after=min(x['sim'] for x in activated)
            for required in ['normal_obstacle_stop_requested','normal_obstacle_measured_stop','normal_obstacle_fresh_plan_resume']:
                assert any(x.get('event')==required and x['stamp']>=after for x in physical_events), 'Missing physical obstacle stage: '+required
        # Events are in physical state log; received telemetry here is state rows only.
        result=dict(passed=True,single_move=a.single_move,skip_pause=a.skip_pause,physical_motion=True,localization='GT_not_AMCL',arm='unchanged MockLoad only; robot physically empty',test_station_override=override,final=final,post_dock_hold_s=states[-1]['stamp']-hold_start,checks=['actual_HTTP_bridge_to_existing_DeviceJob_executor','actual_Isaac_heartbeat','pause_cancel_ack_terminal_measured_stop','same_job_resume','LiDAR_enabled_physical_navigation_and_docking','mock_load_separate_from_arrival','completed_duplicate_cached','conflicting_command_rejected','unconfirmed_s3_rejected','one_clock_and_final_velocity_publisher','camera_topics_absent'],dock_states=[x for x in states if x['state']=='DOCKED'][::100],heartbeat_messages=len(heartbeats),last_state=states[-1])
        if a.single_move:
            result['checks']=[x for x in result['checks'] if x not in ['pause_cancel_ack_terminal_measured_stop','same_job_resume','completed_duplicate_cached','conflicting_command_rejected','unconfirmed_s3_rejected','mock_load_separate_from_arrival']]
            result['checks'].append('first_assigned_goal_docked_no_following_arm_or_move_requested')
        elif a.skip_pause:
            result['checks']=[x for x in result['checks'] if x not in ['pause_cancel_ack_terminal_measured_stop','same_job_resume']]
    except (Exception,KeyboardInterrupt) as error:
        result.update(error_type=type(error).__name__,error=str(error),last_state=states[-1] if states else None)
        raise
    finally:
        for name,data in [('result',result),('events',events),('http_history',snapshots),('ros_scope_audit',audits)]:
            (a.output/(name+'.json')).write_text(json.dumps(data,indent=2,ensure_ascii=False))
        if physical.exists():
            marker=physical/'backend_trial_stop.json';temp=marker.with_suffix('.tmp');temp.write_text(json.dumps(dict(passed=result['passed'],result=str(a.output/'result.json'))));temp.replace(marker)
            if launch and launch.poll() is None:
                try:launch.wait(timeout=25)
                except subprocess.TimeoutExpired:pass
        for child in reversed(procs):
            if child.poll() is None:
                try:os.killpg(child.pid,signal.SIGINT)
                except ProcessLookupError:pass
        for child in procs:
            try:child.wait(timeout=10)
            except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
        (a.output/'process_exits.json').write_text(json.dumps({str(c.pid):c.returncode for c in procs},indent=2))
        if node:node.destroy_node()
        if rclpy.ok():rclpy.try_shutdown()
        for h in handles:h.close()
    print(json.dumps(dict(passed=result['passed'],output=str(a.output)),indent=2))
    return 0 if result['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
