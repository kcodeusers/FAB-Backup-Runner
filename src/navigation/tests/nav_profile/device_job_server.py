"""Thin DeviceJob adapter for the existing executor, never a velocity publisher.

LoadPods is intentionally owned by the manipulation node. No fleet policies.
The adapter is opt-in and requires explicit, reviewed station/port bindings.
"""
import json
import math
from rclpy.action import CancelResponse, GoalResponse
from fab_interfaces.transport import JobServer, status_topic
from rclpy.task import Future
from fab_interfaces.action import DeviceJob
from std_msgs.msg import String
from safety import dock_ok, fresh, within


class DeviceJobServer:
    def __init__(self, executor):
        self.executor = executor
        cfg = executor.cfg['backend']
        self.bindings = cfg['station_bindings']
        stations = {s['station_id']: s for s in executor.cfg['stations']}
        for name in cfg['required_destinations']:
            if not self.bindings.get(name) or self.bindings[name] not in stations:
                raise ValueError(f'Unconfirmed backend port binding: {name}; no Action server started')
        self.stations = stations
        self.busy = False
        self.handle = None
        self.waiter = None
        self.payloads = {}
        self.completed = set()
        self.docked_job_id = None
        self.stowed_job_id = None
        topic = cfg.get("arm_stow_status_topic")
        self.arm_subscription = executor.create_subscription(String, topic, self.arm_status, 10) if topic else None
        self.server = JobServer(executor, DeviceJob, cfg['action_name'], self.execute,
            goal_callback=self.accept, cancel_callback=self.cancel)
        executor.state = 'IDLE'

    def arm_status(self, message):
        if not self.docked_job_id or self.executor.state != "DOCKED":
            return
        trip, _, phase = self.docked_job_id.rpartition(":")
        expected = {"to_stocker": "loading", "to_tool": "unloading"}.get(phase)
        if not expected:
            return
        try:
            status = json.loads(message.data)
        except ValueError:
            return
        if (isinstance(status, dict) and status.get("id") == f"{trip}:{expected}:stow"
                and status.get("done") is True and status.get("ok") is True
                and status.get("travel_posture") is True):
            self.stowed_job_id = self.docked_job_id

    def departure_confirmed(self, goal):
        if not self.docked_job_id or self.stowed_job_id != self.docked_job_id:
            return False
        trip, _, phase = self.docked_job_id.rpartition(":")
        next_trip, _, next_phase = goal.job_id.rpartition(":")
        # 여러 개 싣기: 실은 뒤 다른 Pod 을 실으러 가거나(to_stocker -> 다른 작업 to_stocker),
        # 내린 뒤 랙에 남은 Pod 을 운반하러 감(to_tool -> 다른 작업 to_tool). 팔이 접힌 것(stow)은 위에서 이미 확인함.
        return ((phase == "to_stocker" and next_trip == trip and next_phase == "to_tool")
                or (phase == "to_stocker" and next_trip != trip and next_phase == "to_stocker")
                or (phase == "to_tool" and next_trip != trip and next_phase in ("to_stocker", "to_tool")))

    def fingerprint(self, goal):
        return (goal.pod, goal.source, goal.destination, goal.seconds)

    def accept(self, goal):
        node = self.executor
        station = self.bindings.get(goal.destination)
        velocity_publishers = node.get_publishers_info_by_topic(f'/{node.cfg["robot_id"]}/cmd_vel')
        action_publishers = node.get_publishers_info_by_topic(status_topic(node.cfg['backend']['action_name']))
        departure_blocked = (node.state=='DOCKED' and goal.job_id not in self.completed
                             and not node.cfg['backend'].get('empty_robot_trial',False)
                             and not self.departure_confirmed(goal))
        if departure_blocked:
            node.get_logger().warning('External arm travel-posture/load/departure contract is unconfirmed; holding dock')
        if (departure_blocked or len(velocity_publishers)>1 or len(action_publishers)>1 or not node.nav_active or not node.nav.server_is_ready() or not node.pose or
            not 0 <= node.now_s()-node.pose_stamp <= node.cfg['max_pose_age_s'] or
            self.busy or node.state not in ('IDLE', 'DOCKED', 'CANCELLED') or
            station not in self.stations or not goal.job_id or not math.isfinite(goal.seconds) or
            goal.seconds <= 0 or (goal.job_id in self.payloads and self.payloads[goal.job_id] != self.fingerprint(goal))):
            return GoalResponse.REJECT
        self.payloads[goal.job_id] = self.fingerprint(goal)
        self.busy = True
        return GoalResponse.ACCEPT

    async def execute(self, handle):
        if handle.request.job_id in self.completed:
            if handle.is_cancel_requested:
                handle.canceled()
                completed=False
            else:
                handle.succeed()
                completed=True
            self.busy = False
            return DeviceJob.Result(completed=completed)
        self.handle = handle
        self.waiter = Future()
        node = self.executor
        node.backend_job = handle.request
        node.backend_target = self.stations[self.bindings[handle.request.destination]]
        # Reuse the original route/egress/dock controller; no competing Nav2 client.
        previous = node.cfg['stations'][min(node.leg, len(node.cfg['stations'])-1)]
        if self.arm_subscription is not None and node.state == "DOCKED" and previous == node.backend_target:
            # 완료품 회수 목표가 현재 도킹 지점이면 이동을 새로 만들지 않고 측정된 정차를 다시 확인합니다.
            now = node.now_s()
            dock_v, dock_w = node.dock_motion(now)
            reservation = node.cfg["reservation"]
            permitted = (node.now_s() <= reservation["valid_until_sim_s"]
                         and within(node.pose, reservation["center_bounds_m"]))
            completed = (not handle.is_cancel_requested and fresh(node.pose_stamp, node.now_s(), node.cfg["max_pose_age_s"])
                         and dock_ok(node.pose, previous["dock"], dock_v, dock_w, permitted, node.cfg["dock"])
                         and node.runtime_permit("arm_work_permit", now))
            if completed:
                self.stowed_job_id = None
                self.docked_job_id = handle.request.job_id
                self.completed.add(self.docked_job_id)
                handle.succeed()
            elif handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
            self.busy = False
            self.handle = self.waiter = None
            return DeviceJob.Result(completed=completed)
        self.stowed_job_id = None
        canceled_from = node.cancel_info.get('from_state') if node.state=='CANCELLED' else None
        resume_docking = canceled_from=='DOCKING' and previous==node.backend_target
        egress = (node.state=='DOCKED' or canceled_from in ('DOCKING','UNDOCKING')) and (previous!=node.backend_target or canceled_from=='UNDOCKING')
        node.cfg['stations'] = [previous, node.backend_target] if egress else [node.backend_target]
        node.leg = 1 if egress else 0
        node.egress_completed_leg = -1
        node.ledger.commands.clear()
        node.hold.since = None
        node.failure = None
        node.nav_feedback = None
        node.cancel_info = {}
        if resume_docking:
            node.state='DOCKING'
            node.dock_line_aligned=False
            node.event('docking_resumed_after_cancel')
        else:
            node.send_goal()
        return await self.waiter

    def cancel(self, handle):
        if self.handle is not None and bytes(handle.goal_id.uuid) == bytes(self.handle.goal_id.uuid):
            self.executor.cancel_move('backend_pause_or_cancel')
        return CancelResponse.ACCEPT

    def check_cancel(self):
        # Run before the executor computes/publishes this tick's velocity.
        if self.handle and self.handle.is_cancel_requested and self.executor.state not in ('CANCELING','CANCELLED','FAULT'):
            self.executor.cancel_move('backend_cancel')

    def tick(self):
        if not self.handle or not self.waiter or self.waiter.done():
            return
        node = self.executor
        # No synthetic percent from straight-line distance. Dock-verified completion is 1.
        self.handle.publish_feedback(DeviceJob.Feedback(progress=1. if node.state=='DOCKED' else 0.))
        if node.state not in ('DOCKED', 'CANCELLED', 'FAULT'):
            return
        if node.state=='FAULT' and (not node.pose or not fresh(node.pose_stamp,node.now_s(),node.cfg['max_pose_age_s']) or abs(node.v)>node.cfg['dock']['linear_mps'] or abs(node.w)>node.cfg['dock']['angular_rps']):
            return  # A fault zero request is not proof of a measured stop.
        completed = node.state=='DOCKED'
        if completed:
            self.docked_job_id = self.handle.request.job_id
            self.completed.add(self.docked_job_id)
            self.handle.succeed()
        elif node.state=='CANCELLED': self.handle.canceled()
        else: self.handle.abort()
        self.waiter.set_result(DeviceJob.Result(completed=completed))
        self.busy = False
        self.handle = None

    def state_fields(self):
        goal = self.executor.backend_job
        return dict(fleet_integration='DeviceJob', arm_integration='external_not_implemented',
                    job_id=goal.job_id if goal else '', command_id=goal.job_id if goal else '',
                    carrier_id=goal.pod if goal else '',arm_reply=None)
