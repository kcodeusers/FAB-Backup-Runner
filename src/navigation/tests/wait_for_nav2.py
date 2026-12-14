"""Read-only trial prerequisite: all named Nav2 servers active before goals.
No lifecycle changes, motion commands, route or fleet decisions are sent.
"""
import argparse,json,time
import rclpy
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--with-wait',action='store_true');parser.add_argument('namespaces',nargs='+');args=parser.parse_args()
    rclpy.init()
    node=rclpy.create_node('amr_trial_nav2_readiness')
    services={f'/{ns}/{name}/get_state':node.create_client(GetState,f'/{ns}/{name}/get_state')
              for ns in args.namespaces for name in ['map_server','planner_server','controller_server','bt_navigator']+(['behavior_server'] if args.with_wait else [])}
    pending={};states={};last={};retries={};deadline=time.monotonic()+25.;ready=False
    try:
        while rclpy.ok() and time.monotonic()<deadline:
            now=time.monotonic()
            for name,client in services.items():
                future=pending.get(name)
                if future is not None and future.done():
                    response=future.result();states[name]=dict(id=response.current_state.id,label=response.current_state.label,observed_wall=now)
                    pending.pop(name)
                elif future is not None and now-last.get(name,now)>2.:
                    # A lost DDS response must not fence this read-only query forever.
                    client.remove_pending_request(future)
                    future.cancel()
                    pending.pop(name)
                    retries[name]=retries.get(name,0)+1
                if name not in pending and client.service_is_ready() and now-last.get(name,0)>.4:
                    pending[name]=client.call_async(GetState.Request());last[name]=now
            if len(states)==len(services) and all(s['id']==State.PRIMARY_STATE_ACTIVE and now-s['observed_wall']<1. for s in states.values()):
                ready=True;break
            rclpy.spin_once(node,timeout_sec=.05)
    finally:
        print(json.dumps(dict(ready=ready,states=states,response_retries=retries,scope='read-only lifecycle state; no commands sent')),flush=True)
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    return 0 if ready else 1


if __name__=='__main__':raise SystemExit(main())
