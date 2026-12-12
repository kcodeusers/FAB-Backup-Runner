"""Separate DDS subscriber proving telemetry delivery, not only publisher calls."""
import argparse
import json
import time
from pathlib import Path
import rclpy
from std_msgs.msg import String

p=argparse.ArgumentParser();p.add_argument('--run-dir',type=Path,required=True);args=p.parse_args()
rclpy.init()
node=rclpy.create_node('amr_smoke_observer')
seen={'messages':0,'states':{},'position_sources':[], 'terminal_state':None}

def receive(msg):
    data=json.loads(msg.data)
    seen['messages']+=1
    state=data['state']
    seen['states'][state]=seen['states'].get(state,0)+1
    if data['position_source'] not in seen['position_sources']:
        seen['position_sources'].append(data['position_source'])
    if state in ('COMPLETE','FAULT'): seen['terminal_state']=state

node.create_subscription(String,'/amr_01/state',receive,10)
start=time.monotonic()
try:
    while seen['terminal_state'] is None and time.monotonic()-start<240:
        rclpy.spin_once(node,timeout_sec=0.2)
finally:
    (args.run_dir/'observed.json').write_text(json.dumps(seen,indent=2)+'\n')
    node.destroy_node();rclpy.shutdown()
