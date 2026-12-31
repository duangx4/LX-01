"""Independent encoder + IMU heading estimator, no Supervisor imports."""
from __future__ import annotations
import math
from .core import forward, integrate


class Odometry:
    def __init__(self, params, pose, angles, timestamp):
        self.p=dict(params)
        if len(pose)!=3 or len(angles)!=4 or not all(math.isfinite(v) for v in (*pose,*angles,timestamp)):
            raise ValueError('invalid_initial_odometry')
        self.pose=tuple(pose)
        self.angles=list(angles)
        self.time=timestamp
        self.fault=None
        self.updates=0
        self.max_heading_residual=0.

    def update(self, angles, imu_yaw, timestamp):
        if (len(angles)!=4 or not all(math.isfinite(v) for v in (*angles,imu_yaw,timestamp)) or
                not 0<timestamp-self.time<=.1):
            self.fault='invalid_or_stale_odometry'
            return False
        dt=timestamp-self.time
        increments=[a-b for a,b in zip(angles,self.angles)]
        if max(abs(v) for v in increments)>self.p['max_wheel_rad_s']*dt+1e-5:
            self.fault='encoder_discontinuity'
            return False
        # The Webots rig applies its encoder increment after sensor sampling:
        # IMU observes the preceding accepted pose, then we predict this tick.
        residual=math.atan2(math.sin(imu_yaw-self.pose[2]),math.cos(imu_yaw-self.pose[2]))
        self.max_heading_residual=max(self.max_heading_residual,abs(residual))
        if abs(residual)>.1:
            self.fault='heading_inconsistent'
            return False
        base=(*self.pose[:2],self.pose[2]+residual)
        self.pose=integrate(base,forward(increments,self.p))
        self.angles=list(angles)
        self.time=timestamp
        self.updates+=1
        self.fault=None
        return True
