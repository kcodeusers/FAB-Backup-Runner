"""Assemble measured native rays by emitter firing-cycle, without resampling time.
No timer generates scans. Native scanComplete is the sole publication trigger.
The first partial startup cycle is discarded. Missing rays remain NaN.
"""
import numpy as np

class CompletedScan:
    def __init__(self,angles_deg,fire_ns,rate_hz,hold_one_cycle=False):
        self.hold_one_cycle=hold_one_cycle
        angles=(-np.asarray(angles_deg,dtype=float)+180.)%360.-180.
        self.angle_min=float(angles.min());self.angle_max=float(angles.max());self.n=len(angles)
        self.angle_step=(self.angle_max-self.angle_min)/(self.n-1)
        self.fire=np.asarray(fire_ns,dtype=np.int64);self.period=1e9/float(rate_hz)
        self.ray_step_s=float((self.fire[-1]-self.fire[0])/(self.n-1)/1e9)
        self.reset()
    def reset(self):
        self.origin=None;self.groups={};self.published=-1;self.warm=False;self.completed={}
    def feed(self,g,sim_complete):
        ids=np.asarray(g.emitterId,dtype=np.int64);offset=np.asarray(g.timeOffSetNs,dtype=np.int64)
        native_stamp=int(g.timestampNs);frames=int(g.frameId)
        angles=np.asarray(g.x,dtype=float);ranges=np.asarray(g.z,dtype=float)
        if not len(ids):return None
        starts=native_stamp+offset-self.fire[ids]
        if self.origin is None:self.origin=int(np.median(starts))
        cycles=np.rint((starts-self.origin)/self.period).astype(int)
        for cycle in np.unique(cycles):
            if int(cycle)<=self.published:continue
            which=cycles==cycle;row=self.groups.setdefault(int(cycle),dict(ranges=np.full(self.n,np.nan),frames=set(),native_start=[]))
            bins=np.rint((angles[which]-self.angle_min)/self.angle_step).astype(int)
            valid=(bins>=0)&(bins<self.n);row['ranges'][bins[valid]]=ranges[which][valid]
            row['frames'].add(frames);row['native_start'].extend(starts[which].tolist())
        if not bool(g.scanComplete):return None
        # Current 20 Hz SICK pattern divides the 60 Hz render clock. If a
        # payload spans cycles, only a cycle preceding the newest is complete.
        newest=int(cycles.max());complete=newest-1 if cycles.min()!=newest else newest
        self.completed.setdefault(complete,float(sim_complete))
        # SDG payloads can arrive out of render-frame order under camera load.
        # Hold one native scan boundary to collect late packets of that SAME
        # firing cycle. Never fill from an earlier cycle or publish by a timer.
        ready=[c for c in self.completed if (c<complete or (not self.hold_one_cycle and c==complete)) and c>self.published]
        if not ready:return None
        complete=min(ready);captured_complete=self.completed.pop(complete)
        row=self.groups.pop(complete,None)
        if row is None or complete<=self.published:return None
        self.published=complete
        if not self.warm:self.warm=True;return None
        native_start=int(np.median(row['native_start']))
        result=dict(ranges=row['ranges'],first_ray_sim=float(captured_complete)-self.period/1e9,scan_time=self.period/1e9,time_increment=self.ray_step_s,native_start_ns=native_start,native_frame_ids=sorted(row['frames']),cycle=complete)
        for key in list(self.groups):
            if key<complete:self.groups.pop(key)
        return result
