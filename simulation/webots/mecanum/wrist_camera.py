"""A time-stamped wrist-camera transport with reproducible image-plane shading."""
from collections import deque

import numpy as np


class WristCamera:
    def __init__(self, settings, width):
        self.delay = settings["latency_steps"]
        self.frames = deque(maxlen=self.delay + 1)
        u = np.arange(width, dtype=np.float32) / width
        transition = (u - settings["shadow_center_fraction"]) / settings["shadow_transition_fraction"]
        floor = settings["shadow_floor"]
        self.gain = (floor + (1 - floor) * np.clip(.5 + transition, 0., 1.))[None, :, None]
        self.requested = self.rejected = 0
        self.max_used_age_s = 0.

    def capture(self, time_s, image, joints):
        self.frames.append((time_s, image, joints))

    def read(self, now, after=None):
        self.requested += 1
        if len(self.frames) > self.delay:
            capture, image, joints = self.frames[0]
            age = now - capture
            if 0. <= age <= .128 + 1e-9 and (after is None or capture >= after):
                self.max_used_age_s = max(self.max_used_age_s, age)
                return capture, (image * self.gain).astype(np.uint8), joints
        self.rejected += 1
        return None

    def report(self):
        return {"requested": self.requested, "not_ready_or_stale": self.rejected,
                "max_used_age_s": self.max_used_age_s}
