"""Isaac 없이 관제를 시험하는 가짜 AMR. Isaac 실행기(isaac_amr_executor.py)와 같은 motion.Trajectory를 쓴다."""
from __future__ import annotations

from typing import Callable

from .motion import Trajectory
from .protocol import CANCEL, DONE, IDLE, MOVE, MOVING, PICK, PICKING, PLACING, Command, Status


class MockRobot:
    def __init__(self, name: str, pose, emit: Callable[[Status], None], speed=0.8, turn_rate=40.0, arm_time=20.0):
        self.name, self.pose, self.emit = name, tuple(pose), emit
        self.speed, self.turn_rate, self.arm_time = speed, turn_rate, arm_time
        self.cmd: Command | None = None
        self.t0 = 0.0
        self.traj: Trajectory | None = None
        self.rack: dict[str, str] = {}

    def handle(self, cmd: Command, now: float) -> None:
        if cmd.robot != self.name:
            return
        if cmd.type == CANCEL:
            self.cmd, self.traj = None, None
            return
        self.cmd, self.t0 = cmd, now          # 새 명령은 지금 명령을 덮어쓴다 (선점)
        if cmd.type == MOVE:
            p = cmd.pose
            self.traj = Trajectory([tuple(x) for x in cmd.path], self.pose[2], p["yaw"], self.speed, self.turn_rate)

    def step(self, now: float) -> None:
        c = self.cmd
        if c is None:
            self.emit(Status(self.name, IDLE, *self.pose, t=now, rack=dict(self.rack)))
            return
        el = now - self.t0
        if c.type == MOVE:
            self.pose = self.traj.sample(el)
            dur = self.traj.duration
            state = MOVING
        else:
            dur = self.arm_time
            state = PICKING if c.type == PICK else PLACING
        if el >= dur:
            if c.type == PICK:
                self.rack[c.slot] = c.foup
            elif c.type != MOVE:
                self.rack.pop(c.slot, None)
            self.cmd = None
            self.emit(Status(self.name, DONE, *self.pose, t=now, cmd_id=c.cmd_id, progress=1.0, rack=dict(self.rack)))
        else:
            self.emit(Status(self.name, state, *self.pose, t=now, cmd_id=c.cmd_id,
                             progress=el / dur if dur else 1.0, rack=dict(self.rack)))
