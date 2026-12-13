"""Live HTTP + DDS DeviceJob/LoadPods contract test; device motion/load are mocks.

Needs repository backend requirements in --api-python and a sourced, built
fab_interfaces overlay. Uses a new DB, free HTTP port and isolated ROS domain.
Never starts Isaac or publishes velocity.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
from urllib.request import Request, urlopen

import rclpy
from fab_interfaces.action import DeviceJob
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import Empty

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT/'app/backend'))
from mock_devices import MockLoad


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--api-python', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0)); port = sock.getsockname()[1]
    base = f'http://127.0.0.1:{port}'
    env = dict(os.environ, FAB_DB=str(args.output/'isolated.sqlite3'), FAB_URL=base)
    events = []; accepting = threading.Event(); canceled = threading.Event()
    handles = []; procs = []; node = None; executor = None; thread = None
    def start(name, cmd, cwd):
        log = (args.output/f'{name}.log').open('w'); handles.append(log)
        proc = subprocess.Popen(cmd, cwd=cwd, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        procs.append(proc)
    def http(path, data=None):
        body = None if data is None else json.dumps(data).encode()
        with urlopen(Request(base+path, body, {'Content-Type':'application/json'}, method='GET' if data is None else 'PUT'), timeout=2) as response:
            return json.load(response)
    def wait(predicate, timeout=12):
        end = time.monotonic()+timeout
        while time.monotonic()<end:
            if predicate(): return
            time.sleep(.05)
        raise AssertionError('condition timed out')
    try:
        start('api', [args.api_python, '-m', 'uvicorn', 'app.main:app', '--host', '127.0.0.1', '--port', str(port)], ROOT/'app/backend')
        def online():
            try: return bool(http('/api/control/overview'))
            except OSError: return False
        wait(online)
        rclpy.init(); node = rclpy.create_node('backend_contract_device', namespace='/fabflow')
        group = ReentrantCallbackGroup()
        def accept(goal):
            events.append(dict(event='goal_requested', job_id=goal.job_id, destination=goal.destination))
            if len(events)==1:
                accepting.set(); time.sleep(1.)  # Deliberate acceptance race.
            return GoalResponse.ACCEPT
        def execute(goal):
            end = time.monotonic()+2.
            while time.monotonic()<end:
                if goal.is_cancel_requested:
                    events.append(dict(event='canceled', job_id=goal.request.job_id))
                    goal.canceled(); canceled.set(); return DeviceJob.Result(completed=False)
                goal.publish_feedback(DeviceJob.Feedback(progress=min(.99, max(0., 1-(end-time.monotonic())/2))))
                time.sleep(.05)
            events.append(dict(event='mock_move_complete', job_id=goal.request.job_id))
            goal.succeed(); return DeviceJob.Result(completed=True)
        server = ActionServer(node, DeviceJob, 'amr_1/run_job', execute, goal_callback=accept,
                              cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)
        load = MockLoad(node, 'amr_1')
        heartbeat = node.create_publisher(Empty, 'isaac/heartbeat', 10)
        node.create_timer(.2, lambda: heartbeat.publish(Empty()))  # Explicit simulated heartbeat.
        executor = MultiThreadedExecutor(num_threads=4); executor.add_node(node)
        thread = threading.Thread(target=executor.spin); thread.start()
        start('bridge', [sys.executable, '-B', str(ROOT/'app/backend/bridge.py')], ROOT)
        wait(accepting.is_set)
        state = http('/api/control/line-paused', {'active': True})
        original = state['devices']['amr_1']['job_id']
        wait(canceled.is_set)
        assert http('/api/control/overview')['devices']['amr_1']['phase']=='to_stocker'
        http('/api/control/line-paused', {'active':False})
        wait(lambda: http('/api/control/overview')['devices']['amr_1']['phase']=='arrived_loaded', 20)
        final = http('/api/control/overview')
        requests = [e for e in events if e['event']=='goal_requested']
        assert [e['destination'] for e in requests]==['s3','s3','tool1'], requests
        assert requests[0]['job_id']==requests[1]['job_id']==original
        assert final['devices']['amr_1']['load_result']['loaded_slots']==['S3']
        assert list(final['pods'].values()).count('on_amr')==1
        assert list(final['pods'].values()).count('tool_1')==0
        result = dict(passed=True, scope='live_HTTP_DDS_contract_only', isaac=False,
                      motion='mock', arm='mock', heartbeat='mock', events=events, final=final,
                      checks=['pause_before_goal_acceptance_canceled','same_stage_resumed','s3_load_tool1_order',
                              'distinct_move_and_load_results','no_unload_or_inventory_claim'])
        (args.output/'result.json').write_text(json.dumps(result, indent=2))
        print(json.dumps(result, ensure_ascii=False, indent=2))
    finally:
        for proc in reversed(procs):
            if proc.poll() is None: os.killpg(proc.pid, signal.SIGINT)
        for proc in procs:
            try: proc.wait(timeout=5)
            except subprocess.TimeoutExpired: os.killpg(proc.pid, signal.SIGKILL); proc.wait()
        if executor: executor.shutdown(timeout_sec=3)
        if thread: thread.join(timeout=3)
        if node: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        for handle in handles: handle.close()


if __name__=='__main__': main()
