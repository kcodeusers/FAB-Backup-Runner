"""Pure kinematics only; no simulator, controller or ROS side effects.
Order FL,FR,RL,RR; +X forward,+Y left,+Z up; wheel +Y axes.
All IO angular velocities SI rad/s. USD angular drive targets require deg/s.
"""
import math
import numpy as np
RADIUS=.1016
HALF_WHEELBASE=.370
HALF_TRACK=.245
K=HALF_WHEELBASE+HALF_TRACK
J=np.array([[1,-1,-K],[1,1,K],[1,1,-K],[1,-1,K]],dtype=float)/RADIUS

def wheel_rates(vx,vy,wz):
    v=np.asarray([vx,vy,wz],dtype=float)
    if not np.all(np.isfinite(v)):raise ValueError('nonfinite velocity')
    return J@v

def body_twist(wheels):
    w=np.asarray(wheels,dtype=float)
    if w.shape!=(4,) or not np.all(np.isfinite(w)):raise ValueError('four finite wheel rates required')
    return np.linalg.pinv(J)@w

def usd_drive_targets_deg_s(wheel_rad_s):
    return np.rad2deg(wheel_rad_s)

if __name__=='__main__':
    for v in [(0.1,0,0),(0,.1,0),(0,0,.1),(.1,.1,.1)]:
        w=wheel_rates(*v);assert np.allclose(body_twist(w),v);print(v,w.tolist())
