"""SI drive/config contract shared by navigation, dispatch and asset runtime.
No simulator or ROS imports. Legacy (vx,wz) callers explicitly mean vy=0.
Historical differential dimensions are never used for a mecanum robot.
"""
import math
import numpy as np


def twist3(command):
    values=tuple(float(v) for v in command)
    if len(values)==2: values=(values[0],0.,values[1])
    if len(values)!=3 or not all(math.isfinite(v) for v in values):
        raise ValueError('finite (vx,vy,wz) or legacy (vx,wz) required')
    return values


class DriveModel:
    def __init__(self,base):
        if base['drive'] not in ('mecanum_4wd','differential','differential_2wd'):raise ValueError('Unsupported drive model')
        self.mecanum=base['drive']=='mecanum_4wd';self.names=tuple(base['drive_joint_names'])
        self.radius=float(base['wheel_radius_m'] if self.mecanum else base['wheel_radius_assumption_m'])
        self.track=float(base['track_m'] if self.mecanum else base['wheel_track_assumption_m'])
        self.wheelbase=float(base['wheelbase_m']) if self.mecanum else 0.
        if not all(math.isfinite(v) and v>0 for v in (self.radius,self.track)) or (self.mecanum and (not math.isfinite(self.wheelbase) or self.wheelbase<=0)):raise ValueError('Invalid wheel geometry')
        if len(self.names)!=(4 if self.mecanum else 2) or len(set(self.names))!=len(self.names):raise ValueError('Drive joint count does not match drive model')
        if self.mecanum and self.names!=('FL_wheel_joint','FR_wheel_joint','RL_wheel_joint','RR_wheel_joint'):
            raise ValueError('Mecanum joint order must be FL,FR,RL,RR')
        k=(self.wheelbase+self.track)/2
        self.J=np.array([[1,-1,-k],[1,1,k],[1,1,-k],[1,-1,k]],float)/self.radius if self.mecanum else np.array([[1,0,-self.track/2],[1,0,self.track/2]],float)/self.radius
        self.inverse=np.linalg.pinv(self.J)
    def wheel_rates(self,command):
        v=twist3(command)
        if not self.mecanum and abs(v[1])>1e-12:raise ValueError('Differential drive cannot accept lateral velocity')
        return self.J@v
    def body_twist(self,rates):
        w=np.asarray(rates,float)
        if w.shape!=(len(self.names),) or not np.all(np.isfinite(w)):raise ValueError('Invalid wheel feedback')
        return self.inverse@w

