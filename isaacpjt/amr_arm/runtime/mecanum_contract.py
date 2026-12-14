"""Pure kinematics, SI rad/s. Order FL,FR,RL,RR; +X forward,+Y left,+Z up.
Canonical geometry is config/robot.json, shared with RobotRuntime.DriveModel.
USD angular drive target attributes use deg/s, unlike ArticulationAction.
"""
from pathlib import Path
import json
import numpy as np
from drive_config import DriveModel
_MODEL=DriveModel(json.loads((Path(__file__).resolve().parents[1]/'config/robot.json').read_text())['base'])
RADIUS=_MODEL.radius
HALF_WHEELBASE=_MODEL.wheelbase/2
HALF_TRACK=_MODEL.track/2
K=HALF_WHEELBASE+HALF_TRACK
J=_MODEL.J.copy()

def wheel_rates(vx,vy,wz):return _MODEL.wheel_rates((vx,vy,wz))
def body_twist(wheels):return _MODEL.body_twist(wheels)
def usd_drive_targets_deg_s(wheel_rad_s):return np.rad2deg(wheel_rad_s)
