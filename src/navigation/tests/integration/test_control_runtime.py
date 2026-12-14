"""Regress actual shell mode delivery and lost lifecycle response startup."""
import contextlib
import importlib.util
import io
import json
import os
import signal
import time
from pathlib import Path
import subprocess
import sys
import tempfile
from concurrent.futures import Future
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

NAV=Path(__file__).resolve().parents[2]

def module(path):
    spec=importlib.util.spec_from_file_location('runtime_under_test',path)
    m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m

class RuntimeContract(unittest.TestCase):
    def test_backend_switch_reaches_the_actual_shell_child(self):
        launcher=module(NAV/'tests/run_navigation_trial.py')
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp);run=root/'run';run.mkdir()
            (root/'executor.py').write_text('import argparse,json\np=argparse.ArgumentParser();p.add_argument("--run-dir");p.add_argument("--backend",action="store_true");a=p.parse_args();print(json.dumps(vars(a)))\n')
            for backend in [False,True]:
                child=subprocess.run(launcher.executor_command(root,run,backend),capture_output=True,text=True,check=True)
                got=json.loads(child.stdout.strip().splitlines()[-1])
                self.assertEqual(got,dict(run_dir=str(run),backend=backend))
    def test_lost_lifecycle_response_is_requeried_without_motion(self):
        m=module(NAV/'tests/wait_for_nav2.py');clock=[100.];clients={}
        class Client:
            def __init__(self,name):self.name=name;self.calls=0;self.removed=[]
            def service_is_ready(self):return True
            def call_async(self,request):
                self.calls+=1;f=Future()
                if 'controller_server' not in self.name or self.calls>1:f.set_result(NS(current_state=NS(id=3,label='active')))
                return f
            def remove_pending_request(self,f):self.removed.append(f)
        class Node:
            def create_client(self,typ,name):clients[name]=Client(name);return clients[name]
            def destroy_node(self):pass
        def spin(*args,**kwargs):clock[0]+=.25
        capture=io.StringIO()
        with patch.object(sys,'argv',['wait_for_nav2.py','amr_01']),patch.object(m.time,'monotonic',lambda:clock[0]),patch.object(m.rclpy,'init'),patch.object(m.rclpy,'create_node',return_value=Node()),patch.object(m.rclpy,'ok',return_value=True),patch.object(m.rclpy,'spin_once',side_effect=spin),patch.object(m.rclpy,'shutdown'),contextlib.redirect_stdout(capture):
            self.assertEqual(m.main(),0)
        c=clients['/amr_01/controller_server/get_state'];self.assertEqual(c.calls,2);self.assertEqual(len(c.removed),1);self.assertTrue(c.removed[0].cancelled())
        proof=json.loads(capture.getvalue());self.assertTrue(proof['ready']);self.assertEqual(proof['response_retries'][c.name],1)

    def test_real_ros_process_sigint_has_no_double_shutdown(self):
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp);env=dict(os.environ,ROS_DOMAIN_ID='132',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',ROS_LOG_DIR=str(root/'ros_logs'))
            child=subprocess.Popen([sys.executable,'-B',str(NAV/'tests/nav_profile/executor.py'),'--run-dir',str(root)],env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,start_new_session=True)
            try:
                end=time.monotonic()+8
                while not (root/'state.jsonl').exists() and time.monotonic()<end and child.poll() is None:time.sleep(.02)
                self.assertIsNone(child.poll());self.assertTrue((root/'state.jsonl').exists());time.sleep(.3)
                os.killpg(child.pid,signal.SIGINT);output=child.communicate(timeout=8)[0]
                self.assertEqual(child.returncode,130,output);self.assertNotIn('Traceback',output);self.assertNotIn('RCLError',output)
            finally:
                if child.poll() is None:os.killpg(child.pid,signal.SIGKILL);child.communicate()
if __name__=='__main__':unittest.main(verbosity=2)
