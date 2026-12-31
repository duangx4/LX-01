"""Image-position/time-only stop-window learner, with bounded prediction.

No Webots, environment phase, rule dwell setting or object truth is available.
A permit predicts repeatable future dwell from completed observed dwells. It
cannot guarantee an unexpectedly shortened stop; the caller also re-observes
before descent and never treats this predictor as physical grasp validation.
"""
from __future__ import annotations
from collections import deque
import math


class MotionWindow:
    def __init__(self, *, reuse_window=False):
        self.reuse_window = reuse_window
        self.known_window = None
        self.durations=[]
        self.reset_observation()

    def start_target(self, *, same_carrier):
        if not same_carrier:
            self.known_window = None
        self.reset_observation()

    def reset_observation(self):
        self.points=deque();self.last_time=None;self.stable_since=None
        self.phase='unknown';self.saw_motion=False

    def observe(self,time_s,point):
        if not math.isfinite(time_s) or (self.last_time is not None and time_s<=self.last_time):
            raise ValueError('nonmonotonic motion observation')
        if self.last_time is not None and time_s-self.last_time>.16:
            self.reset_observation()
        self.last_time=time_s
        if point is None:
            self.points.clear();self.stable_since=None;self.phase='unknown';self.saw_motion=False
            return self.status(time_s)
        if len(point)!=2 or not all(math.isfinite(v) for v in point):raise ValueError('invalid image position')
        self.points.append((time_s,tuple(point)))
        while self.points and time_s-self.points[0][0]>.416:self.points.popleft()
        span=max(math.dist(p,point) for _,p in self.points)
        if self.reuse_window and self.known_window and (time_s >= self.known_window[1] or span >= .002):
            self.known_window = None
        if time_s-self.points[0][0]<.30:return self.status(time_s)
        stable=span<=.0008
        if stable:
            if self.phase!='stable':
                self.stable_since=time_s if self.saw_motion else None
            self.phase='stable'
        elif span>=.002:
            if self.phase=='stable' and self.stable_since is not None:
                duration=time_s-self.stable_since
                if duration>=.4:self.durations.append(duration)
                self.durations=self.durations[-4:]
            self.phase='moving';self.stable_since=None;self.saw_motion=True
        return self.status(time_s)

    def status(self,time_s):
        deadline=None
        if self.phase=='stable' and self.stable_since is not None and len(self.durations)>=2:
            # Detection latency and 0.75s reserve make this shorter than the
            # shortest measured stop. Highly variable dwell is not trusted.
            recent=self.durations[-3:]
            if max(recent)-min(recent)<.75:
                deadline=self.stable_since+min(recent)-.75
        source = {}
        if self.reuse_window and self.phase == 'stable':
            if deadline is not None:
                self.known_window = (self.stable_since, deadline)
            elif (self.known_window and time_s < self.known_window[1] and self.points
                  and time_s-self.points[-1][0] <= .16
                  and self.points[-1][0]-self.points[0][0] >= .30
                  and all(math.dist(p, self.points[-1][1]) <= .0008 for _,p in self.points)):
                origin, deadline = self.known_window
                source = {'shared_dwell_start_s': origin,
                          'target_frame_times_s': [t for t,_ in self.points]}
        return {**source,'phase':self.phase,'stable_since_s':self.stable_since,
                'completed_dwells_s':list(self.durations),'deadline_s':deadline,
                'remaining_s':None if deadline is None else deadline-time_s}

    def permit(self,time_s,required_s=6.):
        status=self.status(time_s)
        return status if status['deadline_s'] is not None and status['remaining_s']>=required_s else None
