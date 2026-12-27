"""Receive-time odometry association and static wall lines; no hardware I/O.

Scan XY already has upstream yaw applied. Only the existing upstream XY
translation is used here to locate that sensor origin in wheel coordinates.
Receive times are host monotonic times, not synchronized sensor timestamps.
"""
from collections import deque
from dataclasses import dataclass
import math
from .geometry import wrap


MAX_ASSOCIATION_GAP_S = .1


class PoseHistory:
    def __init__(self, seconds=5.0):
        self.seconds = seconds
        self.samples = deque(maxlen=256)

    def add(self, pose):
        p = dict(pose)
        p.update({k: float(pose[k]) for k in ('x', 'y', 'yaw', 'received_at')})
        if not all(math.isfinite(p[k]) for k in ('x', 'y', 'yaw', 'received_at')):
            raise ValueError('nonfinite wheel pose')
        if self.samples and p['received_at'] < self.samples[-1]['received_at']:
            raise ValueError('wheel pose time moved backwards')
        if self.samples and p['received_at'] == self.samples[-1]['received_at']:
            if p != self.samples[-1]:
                raise ValueError('wheel pose changed at the same receive time')
            return
        self.samples.append(p)
        while len(self.samples) > 2 and p['received_at']-self.samples[1]['received_at'] > self.seconds:
            self.samples.popleft()

    def at(self, stamp, max_gap):
        """Choose a real received sample, never interpolate or wait for a future one."""
        if not self.samples or not math.isfinite(stamp):
            return None
        p = min(self.samples, key=lambda value: (abs(stamp-value['received_at']), value['received_at']))
        delta = p['received_at']-stamp
        if abs(delta) > min(max_gap, MAX_ASSOCIATION_GAP_S)+1e-9:
            return None
        return dict(p, association='receive_time_exact' if abs(delta) <= 1e-9 else 'receive_time_nearest',
                    association_time_delta_s=delta)


def sensor_position(pose, offset):
    offset = offset or {}
    x, y = ((offset.get('x', 0.0), offset.get('y', 0.0))
            if isinstance(offset, dict) else offset[:2])
    x, y = float(x), float(y)
    if not math.isfinite(x) or not math.isfinite(y):
        raise ValueError('nonfinite upstream sensor translation')
    c, s = math.cos(pose['yaw']), math.sin(pose['yaw'])
    return pose['x']+c*x-s*y, pose['y']+s*x+c*y


@dataclass(frozen=True)
class WallReference:
    left_yaw: float
    left_offset: float
    right_yaw: float
    right_offset: float

    @classmethod
    def from_observation(cls, wall, pose, offset=None):
        x, y = sensor_position(pose, offset)
        left = wrap(pose['yaw']+wall.left_yaw)
        right = wrap(pose['yaw']+wall.right_yaw)
        return cls(left, wall.left_m-math.sin(left)*x+math.cos(left)*y,
                   right, -wall.right_m-math.sin(right)*x+math.cos(right)*y)

    def project(self, pose, offset=None):
        x, y = sensor_position(pose, offset)
        return {'left_m': self.left_offset+math.sin(self.left_yaw)*x-math.cos(self.left_yaw)*y,
                'right_m': -self.right_offset-math.sin(self.right_yaw)*x+math.cos(self.right_yaw)*y,
                'left_yaw': wrap(self.left_yaw-pose['yaw']),
                'right_yaw': wrap(self.right_yaw-pose['yaw'])}

    def blend(self, other, weight, anchor):
        """Blend signed distances at a nearby anchor, independent of odom origin."""
        x, y = anchor
        def one(a, d, b, e):
            theta = wrap(a+weight*wrap(b-a))
            da = d+math.sin(a)*x-math.cos(a)*y
            db = e+math.sin(b)*x-math.cos(b)*y
            return theta, (1-weight)*da+weight*db-math.sin(theta)*x+math.cos(theta)*y
        left, dl = one(self.left_yaw, self.left_offset, other.left_yaw, other.left_offset)
        right, dr = one(self.right_yaw, self.right_offset, other.right_yaw, other.right_offset)
        return WallReference(left, dl, right, dr)
